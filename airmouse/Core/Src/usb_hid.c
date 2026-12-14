/**
  ******************************************************************************
  * @file    usb_hid.c
  * @brief   飞鼠有线模式：USB HID 鼠标（寄存器级，不依赖 HAL PCD 中间件）
  ******************************************************************************
  * 设备侧只做三件事：
  *   1) 应答枚举：设备/配置/字符串/报告描述符 + SET_ADDRESS/SET_CONFIGURATION
  *   2) 应答 HID 类请求：GET_REPORT / GET(SET)_IDLE / GET(SET)_PROTOCOL
  *   3) 每 10ms 往 EP1 IN 塞 4 字节相对位移报告
  *
  * 硬件前提：PA12(D+) 上要有 1.5k 上拉（开发板/自制板通常已有），
  *           SYSCLK 72MHz 时 USB 时钟 = PLL/1.5 = 48MHz（CFGR.USBPRE 复位值即此）。
  *
  * ★ 本文件是从「无线摇杆」receiver/Core/Src/usb_comp.c（XInput 版）裁剪来的，
  *   下面这几个坑那边都踩过，改代码时别把它们改回去：
  *     1. EP_TYPE_INTR 必须是 0x0600（bit10:9 = 0b11）。写成 0x0400 是 ISO，
  *        主机会按等时端点调度，端点挂 VALID 后永远没人取。
  *     2. EPnR 是 rc_w0(CTR) + 写 1 翻转(STAT/DTOG) 的复合寄存器，主循环与
  *        中断交错读改写会吞掉 CTR_TX → busy 卡死。所有 EPnR 操作包 usb_lock。
  *     3. EA 不能从 old 继承（复位值 0），ep_configure 里要显式 OR 进端点号。
  *     4. PMA 步长：F1 每 16 位半字占 4 字节（stride=2），F0/L0/F3 才是 1。
  *        这里跑一次 pma_detect_stride() 自动判，不写死。
  ******************************************************************************
  */

#include "usb_hid.h"
#include <stddef.h>
#include <string.h>

/* -------------------------------------------------------------------------- */
/* PMA（Packet Memory Area）地址表                                            */
/* -------------------------------------------------------------------------- */
#define PMA_BASE        ((volatile uint16_t *)0x40006000u)

#define PMA_BTABLE      0x0000u
#define PMA_EP0_TX      0x0040u   /* 64B: 0x40..0x7F */
#define PMA_EP0_RX      0x0080u   /* 64B: 0x80..0xBF */
#define PMA_EP1_TX      0x00C0u   /* 只用到 4B，留 0x40 余量 */

#define HID_EP          1u

/* -------------------------------------------------------------------------- */
/* 寄存器位                                                                   */
/* -------------------------------------------------------------------------- */
#define EPR_CTR_RX      0x8000u
#define EPR_DTOG_RX     0x4000u
#define EPR_STAT_RX     0x3000u
#define EPR_SETUP       0x0800u
#define EPR_EP_TYPE     0x0600u
#define EPR_KIND        0x0100u
#define EPR_CTR_TX      0x0080u
#define EPR_DTOG_TX     0x0040u
#define EPR_STAT_TX     0x0030u
#define EPR_EA          0x000Fu

#define EPR_STATIC      0x070Fu   /* EA + EP_TYPE + KIND */

#define EP_STAT_DIS     0x0000u
#define EP_STAT_STALL   0x0010u
#define EP_STAT_NAK     0x0020u
#define EP_STAT_VAL     0x0030u
#define EP_RX_SHIFT     8u
#define EP_RX_BITS(s)   ((uint16_t)(((uint16_t)(s) << EP_RX_SHIFT) & EPR_STAT_RX))

#define EP_TYPE_CTRL    0x0200u
#define EP_TYPE_INTR    0x0600u   /* ★ 见文件头第 1 条 */

/* ISTR */
#define ISTR_CTR        0x8000u
#define ISTR_SUSP       0x0800u
#define ISTR_WKUP       0x1000u
#define ISTR_RESET      0x0400u
#define ISTR_EP_ID      0x000Fu
#define ISTR_DIR        0x0010u

/* CNTR */
#define CNTR_FRES       0x0001u
#define CNTR_PDWN       0x0002u
#define CNTR_FSUSP      0x0008u
#define CNTR_RESETM     0x0400u
#define CNTR_SUSPM      0x0800u
#define CNTR_WKUPM      0x1000u
#define CNTR_CTRM       0x8000u

/* -------------------------------------------------------------------------- */
/* 描述符                                                                     */
/* -------------------------------------------------------------------------- */
/* 设备描述符：class/sub/proto 全 0 —— HID 的类信息放在**接口**里，
   设备级写 0 才不会让 Windows 提前按复合设备去猜。
   VID/PID 用 0x0483:0x5760（ST 的 VID，自用/开发板可以；量产要换成自己
   申请或 pid.codes 的 VID，不要用微软的 045E）。 */
static const uint8_t s_dev_desc[18] =
{
  0x12, 0x01,               /* bLength, DEVICE */
  0x10, 0x01,               /* bcdUSB 1.10（HID 设备用 1.10 最稳） */
  0x00, 0x00, 0x00,         /* class / subclass / protocol = 0 */
  0x40,                     /* bMaxPacketSize0 = 64 */
  0x83, 0x04,               /* VID 0x0483 */
  0x60, 0x57,               /* PID 0x5760 */
  0x00, 0x01,               /* bcdDevice 1.00 */
  0x01, 0x02, 0x03,         /* iManufacturer / iProduct / iSerial */
  0x01                      /* bNumConfigurations */
};

/* 报告描述符：Boot Mouse + 滚轮。共 52 字节（0x34）。 */
static const uint8_t s_report_desc[52] =
{
  0x05, 0x01,               /* Usage Page (Generic Desktop) */
  0x09, 0x02,               /* Usage (Mouse) */
  0xA1, 0x01,               /* Collection (Application) */
  0x09, 0x01,               /*   Usage (Pointer) */
  0xA1, 0x00,               /*   Collection (Physical) */
  0x05, 0x09,               /*     Usage Page (Button) */
  0x19, 0x01,               /*     Usage Minimum (1) */
  0x29, 0x05,               /*     Usage Maximum (5) */
  0x15, 0x00,               /*     Logical Minimum (0) */
  0x25, 0x01,               /*     Logical Maximum (1) */
  0x95, 0x05,               /*     Report Count (5) */
  0x75, 0x01,               /*     Report Size (1) */
  0x81, 0x02,               /*     Input (Data,Var,Abs) —— 5 个按键位 */
  0x95, 0x01,               /*     Report Count (1) */
  0x75, 0x03,               /*     Report Size (3) */
  0x81, 0x03,               /*     Input (Const) —— 补 3 位凑满 1 字节 */
  0x05, 0x01,               /*     Usage Page (Generic Desktop) */
  0x09, 0x30,               /*     Usage (X) */
  0x09, 0x31,               /*     Usage (Y) */
  0x09, 0x38,               /*     Usage (Wheel) */
  0x15, 0x81,               /*     Logical Minimum (-127) */
  0x25, 0x7F,               /*     Logical Maximum (127) */
  0x75, 0x08,               /*     Report Size (8) */
  0x95, 0x03,               /*     Report Count (3) */
  0x81, 0x06,               /*     Input (Data,Var,Rel) —— X/Y/Wheel */
  0xC0,                     /*   End Collection */
  0xC0                      /* End Collection */
};

/* 配置描述符：9 + 9 + 9 + 7 = 34 字节（0x22）。
   wTotalLength 由 UsbHid_Init() 按 sizeof 填，改数组不用改这里。 */
static uint8_t s_cfg_desc[34] =
{
  0x09, 0x02, 0x22, 0x00, 0x01, 0x01, 0x00, 0x80, 0x32,
  /* 总长 34B / 1 接口 / 配置值 1 / 总线供电 / 最大 100mA */
  0x09, 0x04, 0x00, 0x00, 0x01, 0x03, 0x01, 0x02, 0x00,
  /* 接口 0：1 个端点，class 3(HID) / sub 1(Boot) / proto 2(Mouse) */
  0x09, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, 0x34, 0x00,
  /* HID 1.11 / 国家码 0 / 1 个报告描述符 / 长度 0x34 = 52B */
  0x07, 0x05, 0x81, 0x03, 0x04, 0x00, 0x01
  /* EP1 IN 中断 4B，轮询间隔 1ms */
};

static const uint8_t s_str_lang[4]  = { 0x04, 0x03, 0x09, 0x04 };
static const uint8_t s_str_manu[10] = { 0x0A, 0x03,
                                        'X',0,'G',0,'D',0,'W',0 };
static const uint8_t s_str_prod[26] = { 0x1A, 0x03,
                                        'X',0,'G',0,'-',0,'F',0,'L',0,'Y',0,
                                        ' ',0,'M',0,'o',0,'u',0,'s',0,'e',0 };
static const uint8_t s_str_ser[24]  = { 0x18, 0x03,
                                        'F',0,'L',0,'Y',0,'2',0,'0',0,'2',0,
                                        '6',0,'0',0,'0',0,'0',0,'1',0 };

/* -------------------------------------------------------------------------- */
/* 状态                                                                       */
/* -------------------------------------------------------------------------- */
static volatile uint8_t s_configured = 0u;
static volatile uint8_t s_busy       = 0u;   /* EP1 IN 上一包还没被取走 */

volatile uint32_t g_usb_sent  = 0u;
volatile uint32_t g_usb_drop  = 0u;
volatile uint32_t g_usb_reset = 0u;
volatile uint32_t g_usb_done  = 0u;
volatile uint8_t  g_usb_setup[8] = {0u};

static const uint8_t *s_ep0_ptr = NULL;
static volatile uint16_t s_ep0_len = 0u;
static volatile uint16_t s_ep0_off = 0u;

static volatile uint8_t s_addr_pending = 0u;
static volatile uint8_t s_pending_addr = 0u;

static uint8_t s_last_report[USB_HID_REPORT_LEN] = {0u};
static uint8_t s_ep0_dummy[8] = {0u};

/* -------------------------------------------------------------------------- */
/* PMA 访问                                                                   */
/* -------------------------------------------------------------------------- */
static uint8_t s_pma_stride = 1u;

static volatile uint16_t *pma_ptr(uint16_t byte_addr)
{
  return (volatile uint16_t *)((uint32_t)PMA_BASE + ((uint32_t)byte_addr * (uint32_t)s_pma_stride));
}

/* 试探步长：往 0x1F0 写 0x1234，若 0x1F2 被覆盖成 0x5678 说明 stride=2 */
static void pma_detect_stride(void)
{
  s_pma_stride = 1u;
  *pma_ptr(0x01F0u) = 0x1234u;
  *pma_ptr(0x01F2u) = 0x5678u;

  if ((*pma_ptr(0x01F0u) == 0x5678u) && (*pma_ptr(0x01F2u) == 0x0000u))
  {
    s_pma_stride = 2u;
  }
  *pma_ptr(0x01F0u) = 0x0000u;
  *pma_ptr(0x01F2u) = 0x0000u;
}

static void pma_write(uint16_t addr, const uint8_t *buf, uint16_t len)
{
  volatile uint16_t *p = pma_ptr(addr);
  uint16_t i;

  for (i = 0u; i < len; i += 2u)
  {
    uint16_t w = (uint16_t)buf[i];

    if ((uint16_t)(i + 1u) < len)
    {
      w |= (uint16_t)((uint16_t)buf[i + 1u] << 8);
    }
    p[(i >> 1) * s_pma_stride] = w;
  }
}

static void pma_read(uint16_t addr, uint8_t *buf, uint16_t len)
{
  volatile uint16_t *p = pma_ptr(addr);
  uint16_t i;

  for (i = 0u; i < len; i += 2u)
  {
    uint16_t w = p[(i >> 1) * s_pma_stride];

    buf[i] = (uint8_t)(w & 0xFFu);
    if ((uint16_t)(i + 1u) < len)
    {
      buf[i + 1u] = (uint8_t)(w >> 8);
    }
  }
}

/* -------------------------------------------------------------------------- */
/* EPnR 读写（全部进临界区，见文件头第 2 条）                                 */
/* -------------------------------------------------------------------------- */
static volatile uint16_t *epr(uint8_t ep)
{
  return (volatile uint16_t *)((uint32_t)&USB->EP0R + ((uint32_t)ep * 4u));
}

static uint32_t usb_lock(void)
{
  uint32_t p = __get_PRIMASK();

  __disable_irq();
  return p;
}

static void usb_unlock(uint32_t p)
{
  __set_PRIMASK(p);
}

static void ep_set_tx_stat(uint8_t ep, uint16_t stat)
{
  volatile uint16_t *r = epr(ep);
  uint32_t pm = usb_lock();
  uint16_t old = *r;
  uint16_t target = (uint16_t)((old & (uint16_t)~EPR_STAT_TX) | (stat & EPR_STAT_TX));
  uint16_t flip = (uint16_t)((old ^ target) & EPR_STAT_TX);

  *r = (uint16_t)((old & EPR_STATIC) | flip);
  usb_unlock(pm);
}

static void ep_set_rx_stat(uint8_t ep, uint16_t stat)
{
  volatile uint16_t *r = epr(ep);
  uint32_t pm = usb_lock();
  uint16_t old = *r;
  uint16_t target = (uint16_t)((old & (uint16_t)~EPR_STAT_RX) | EP_RX_BITS(stat));
  uint16_t flip = (uint16_t)((old ^ target) & EPR_STAT_RX);

  *r = (uint16_t)((old & EPR_STATIC) | flip);
  usb_unlock(pm);
}

static void ep_clear_ctr_tx(uint8_t ep, uint16_t stat)
{
  ep_set_tx_stat(ep, stat);   /* 写 0 会顺手清掉 CTR_TX */
}

static void ep_clear_ctr_rx(uint8_t ep, uint16_t stat)
{
  ep_set_rx_stat(ep, stat);
}

/* Clear endpoint HALT：把 DATA 翻转位复位并把端点重新挂成 NAK/VALID。
   Windows 的 HID 驱动在管道出错时会发 CLEAR_FEATURE(ENDPOINT_HALT)，
   不真的复位 toggle 它就会一直重试，最后复位整个端口。 */
static void ep_clear_halt(uint8_t ep)
{
  volatile uint16_t *r = epr(ep);
  uint32_t pm = usb_lock();
  uint16_t old = *r;
  uint16_t v   = (uint16_t)(old & (uint16_t)EPR_STATIC);

  v |= (uint16_t)(old & (EPR_DTOG_TX | EPR_DTOG_RX));
  v |= (uint16_t)((old ^ EP_STAT_NAK) & EPR_STAT_TX);

  *r = v;
  usb_unlock(pm);
}

static void ep_configure(uint8_t ep, uint16_t type, uint16_t tx_stat, uint16_t rx_stat)
{
  volatile uint16_t *r = epr(ep);
  uint32_t pm = usb_lock();
  uint16_t old  = *r;
  /* EA / EP_TYPE 是直接写入的位，不能从 old 继承（复位值 0 → EP0 天然对、
     EP1 会配成地址 0，于是"枚举正常但 EP1 永远没数据"）。 */
  uint16_t base = (uint16_t)(((uint16_t)ep & EPR_EA) | type);
  uint16_t want = (uint16_t)((tx_stat & EPR_STAT_TX) |
                             (uint16_t)(((uint16_t)rx_stat << EP_RX_SHIFT) & EPR_STAT_RX));
  uint16_t now  = (uint16_t)(old & (EPR_STAT_TX | EPR_STAT_RX));
  uint16_t flip = (uint16_t)((now ^ want) & (EPR_STAT_TX | EPR_STAT_RX));

  *r = (uint16_t)(base | flip);
  usb_unlock(pm);
}

/* -------------------------------------------------------------------------- */
/* EP0 控制传输                                                               */
/* -------------------------------------------------------------------------- */
static void ep0_rx_rearm(void);

static void ep0_send_zlp(void)
{
  *pma_ptr((uint16_t)(PMA_BTABLE + 2u)) = 0u;
  ep_set_tx_stat(0u, EP_STAT_VAL);
}

static void ep0_send_next(void)
{
  uint16_t n;

  if (s_ep0_off < s_ep0_len)
  {
    n = (uint16_t)(s_ep0_len - s_ep0_off);
    if (n > 64u)
    {
      n = 64u;
    }

    pma_write(PMA_EP0_TX, &s_ep0_ptr[s_ep0_off], n);
    *pma_ptr((uint16_t)(PMA_BTABLE + 2u)) = n;
    ep_set_tx_stat(0u, EP_STAT_VAL);

    s_ep0_off = (uint16_t)(s_ep0_off + n);
    return;
  }

  /* 长度正好是 64 的整数倍时要补一个 ZLP，否则主机会等不到传输结束 */
  if ((s_ep0_len > 0u) && ((s_ep0_len % 64u) == 0u) && (s_ep0_off == s_ep0_len))
  {
    s_ep0_off = (uint16_t)(s_ep0_off + 1u);
    ep0_send_zlp();
    return;
  }

  ep_set_tx_stat(0u, EP_STAT_NAK);
  ep0_rx_rearm();
}

static void ep0_send(const uint8_t *buf, uint16_t len)
{
  s_ep0_ptr = buf;
  s_ep0_len = len;
  s_ep0_off = 0u;
  ep0_send_next();
}

static void ep0_stall(void)
{
  ep_set_tx_stat(0u, EP_STAT_STALL);
  ep_set_rx_stat(0u, EP_STAT_STALL);
}

static void ep0_rx_rearm(void)
{
  ep_set_rx_stat(0u, EP_STAT_VAL);
}

/* -------------------------------------------------------------------------- */
/* SETUP 处理                                                                 */
/* -------------------------------------------------------------------------- */
static void ep0_handle_setup(const uint8_t *st)
{
  uint8_t  type;
  uint8_t  req;
  uint16_t wValue;
  uint16_t wIndex;
  uint16_t wLength;
  uint8_t  k;

  for (k = 0u; k < 8u; k++)
  {
    g_usb_setup[k] = st[k];
  }

  s_ep0_ptr = NULL;
  s_ep0_len = 0u;
  s_ep0_off = 0u;

  type    = (uint8_t)(st[0] & 0x60u);
  req     = st[1];
  wValue  = (uint16_t)(st[2] | ((uint16_t)st[3] << 8));
  wIndex  = (uint16_t)(st[4] | ((uint16_t)st[5] << 8));
  wLength = (uint16_t)(st[6] | ((uint16_t)st[7] << 8));

  if (type == 0x00u)                     /* ---- 标准请求 ---- */
  {
    switch (req)
    {
      case 0x06u:                        /* GET_DESCRIPTOR */
      {
        uint8_t dtype = (uint8_t)(wValue >> 8);
        uint8_t idx   = (uint8_t)(wValue & 0xFFu);
        const uint8_t *p = NULL;
        uint16_t len = 0u;

        if (dtype == 0x01u)
        {
          p = s_dev_desc;   len = (uint16_t)sizeof(s_dev_desc);
        }
        else if (dtype == 0x02u)
        {
          p = s_cfg_desc;   len = (uint16_t)sizeof(s_cfg_desc);
        }
        else if (dtype == 0x22u)         /* HID 报告描述符 —— 缺了它只有按键能动 */
        {
          p = s_report_desc; len = (uint16_t)sizeof(s_report_desc);
        }
        else if (dtype == 0x03u)
        {
          if (idx == 0u)      { p = s_str_lang; len = (uint16_t)sizeof(s_str_lang); }
          else if (idx == 1u) { p = s_str_manu; len = (uint16_t)sizeof(s_str_manu); }
          else if (idx == 2u) { p = s_str_prod; len = (uint16_t)sizeof(s_str_prod); }
          else if (idx == 3u) { p = s_str_ser;  len = (uint16_t)sizeof(s_str_ser);  }
          else                { p = s_str_lang; len = (uint16_t)sizeof(s_str_lang); }
        }
        else
        {
          p = NULL;
        }

        if (p != NULL)
        {
          if (len > wLength)
          {
            len = wLength;
          }
          ep0_send(p, len);
        }
        else
        {
          ep0_stall();
        }
        break;
      }

      case 0x05u:                        /* SET_ADDRESS：要等状态阶段完成后再写 DADDR */
        s_pending_addr = (uint8_t)(wValue & 0x007Fu);
        s_addr_pending = 1u;
        ep0_send_zlp();
        break;

      case 0x09u:                        /* SET_CONFIGURATION */
        if ((wValue & 0xFFu) != 0u)
        {
          s_configured = 1u;
          s_busy       = 0u;
          ep_configure(HID_EP, EP_TYPE_INTR, EP_STAT_NAK, EP_STAT_DIS);
        }
        else
        {
          s_configured = 0u;
          s_busy       = 0u;
          ep_configure(HID_EP, EP_TYPE_INTR, EP_STAT_DIS, EP_STAT_DIS);
        }
        ep0_rx_rearm();
        ep0_send_zlp();
        break;

      case 0x0Bu:                        /* SET_INTERFACE */
        ep0_rx_rearm();
        ep0_send_zlp();
        break;

      case 0x00u:                        /* GET_STATUS */
      {
        static const uint8_t zero[2] = { 0u, 0u };
        ep0_send(zero, 2u);
        break;
      }

      case 0x08u:                        /* GET_CONFIGURATION */
      {
        static const uint8_t one = 1u;
        ep0_send(&one, 1u);
        break;
      }

      case 0x0Au:                        /* GET_INTERFACE */
      {
        static const uint8_t ifz = 0u;
        ep0_send(&ifz, 1u);
        break;
      }

      case 0x01u:                        /* CLEAR_FEATURE */
        if (((st[0] & 0x1Fu) == 2u) && (wValue == 0u))
        {
          uint8_t epn = (uint8_t)(wIndex & 0x0Fu);

          ep_clear_halt(epn);
          if (epn == HID_EP)
          {
            s_busy = 0u;
          }
        }
        ep0_rx_rearm();
        ep0_send_zlp();
        break;

      case 0x03u:                        /* SET_FEATURE */
      case 0x07u:                        /* SET_DESCRIPTOR */
        ep0_rx_rearm();
        ep0_send_zlp();
        break;

      default:
        ep0_stall();
        break;
    }
    return;
  }

  if (type == 0x20u)                     /* ---- HID 类请求 ---- */
  {
    if (wIndex == 0u)
    {
      switch (req)
      {
        case 0x01u:                      /* GET_REPORT：把上一帧回报过去 */
          ep0_send(s_last_report, (uint16_t)sizeof(s_last_report));
          break;

        case 0x02u:                      /* GET_IDLE */
        {
          static const uint8_t idle = 0u;
          ep0_send(&idle, 1u);
          break;
        }

        case 0x03u:                      /* GET_PROTOCOL：固定回 1 = Report 协议 */
        {
          static const uint8_t proto = 1u;
          ep0_send(&proto, 1u);
          break;
        }

        case 0x0Au:                      /* SET_IDLE */
        case 0x0Bu:                      /* SET_PROTOCOL */
          ep0_rx_rearm();
          ep0_send_zlp();
          break;

        default:
          ep0_stall();
          break;
      }
      return;
    }

    ep0_stall();
    return;
  }

  ep0_stall();
}

/* -------------------------------------------------------------------------- */
/* 复位                                                                       */
/* -------------------------------------------------------------------------- */
static void usb_reset(void)
{
  s_configured   = 0u;
  s_busy         = 0u;
  s_addr_pending = 0u;

  USB->DADDR  = 0x0080u;                     /* 地址 0 + 使能 */
  USB->CNTR  &= (uint16_t)~CNTR_FSUSP;

  /* EP0：BTABLE +0 ADDR_TX / +2 COUNT_TX / +4 ADDR_RX / +6 COUNT_RX */
  *pma_ptr((uint16_t)(PMA_BTABLE + 0u)) = PMA_EP0_TX;
  *pma_ptr((uint16_t)(PMA_BTABLE + 2u)) = 0u;
  *pma_ptr((uint16_t)(PMA_BTABLE + 4u)) = PMA_EP0_RX;
  *pma_ptr((uint16_t)(PMA_BTABLE + 6u)) = 0x8800u;  /* BL_SIZE=1, 2 块 → 64B */

  /* EP1 IN：+8 ADDR_TX / +10 COUNT_TX；本设备不吃 OUT 包，+12/+14 留 0 */
  *pma_ptr((uint16_t)(PMA_BTABLE + 8u))  = PMA_EP1_TX;
  *pma_ptr((uint16_t)(PMA_BTABLE + 10u)) = 0u;
  *pma_ptr((uint16_t)(PMA_BTABLE + 12u)) = 0u;
  *pma_ptr((uint16_t)(PMA_BTABLE + 14u)) = 0u;

  ep_configure(0u,      EP_TYPE_CTRL, EP_STAT_NAK, EP_STAT_VAL);
  ep_configure(HID_EP,  EP_TYPE_INTR, EP_STAT_NAK, EP_STAT_DIS);
}

/* -------------------------------------------------------------------------- */
/* 中断                                                                       */
/* -------------------------------------------------------------------------- */
void UsbHid_IrqHandler(void)
{
  uint16_t istr = USB->ISTR;

  if ((istr & ISTR_SUSP) != 0u)
  {
    USB->ISTR = (uint16_t)~ISTR_SUSP;
  }
  if ((istr & ISTR_WKUP) != 0u)
  {
    USB->ISTR = (uint16_t)~ISTR_WKUP;
    USB->CNTR &= (uint16_t)~CNTR_FSUSP;
  }

  if ((istr & ISTR_RESET) != 0u)
  {
    USB->ISTR = (uint16_t)~ISTR_RESET;
    g_usb_reset++;
    usb_reset();
    return;
  }

  if ((istr & ISTR_CTR) == 0u)
  {
    return;
  }

  {
    uint8_t ep  = (uint8_t)(istr & ISTR_EP_ID);
    uint8_t dir = ((istr & ISTR_DIR) != 0u) ? 1u : 0u;   /* 1 = OUT，0 = IN */

    USB->ISTR = (uint16_t)~ISTR_CTR;

    if (ep == 0u)
    {
      uint16_t reg = *epr(0u);

      if (dir != 0u)
      {
        if ((reg & EPR_SETUP) != 0u)
        {
          uint8_t st[8];

          pma_read(PMA_EP0_RX, st, 8u);
          ep_clear_ctr_rx(0u, EP_STAT_NAK);
          ep0_handle_setup(st);
        }
        else
        {
          pma_read(PMA_EP0_RX, s_ep0_dummy, 7u);
          ep_clear_ctr_rx(0u, EP_STAT_NAK);
          ep0_send_zlp();
        }
      }
      else
      {
        ep_clear_ctr_tx(0u, EP_STAT_NAK);

        if (s_addr_pending != 0u)
        {
          s_addr_pending = 0u;
          USB->DADDR = (uint16_t)(0x0080u | s_pending_addr);
        }
        ep0_send_next();
      }
    }
    else if ((ep == HID_EP) && (dir == 0u))
    {
      /* 主机把上一包取走了 */
      s_busy = 0u;
      g_usb_done++;
      ep_clear_ctr_tx(HID_EP, EP_STAT_NAK);
    }
    else
    {
      ep_clear_ctr_tx(ep, EP_STAT_NAK);
    }
  }
}

/* -------------------------------------------------------------------------- */
/* 初始化                                                                     */
/* -------------------------------------------------------------------------- */
void UsbHid_Init(void)
{
  GPIO_InitTypeDef gpio = {0};
  volatile uint32_t d;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USB_CLK_ENABLE();

  /* PA11 = USB-D-，PA12 = USB-D+：交给外设，不要配置成普通 GPIO */
  gpio.Pin   = GPIO_PIN_11 | GPIO_PIN_12;
  gpio.Mode  = GPIO_MODE_INPUT;
  gpio.Pull  = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &gpio);

  s_cfg_desc[2] = (uint8_t)(sizeof(s_cfg_desc) & 0xFFu);
  s_cfg_desc[3] = (uint8_t)((sizeof(s_cfg_desc) >> 8) & 0xFFu);

  USB->CNTR = (uint16_t)(CNTR_FRES | CNTR_PDWN);
  for (d = 0u; d < 20000u; d++) { __NOP(); }
  USB->CNTR = CNTR_FRES;
  for (d = 0u; d < 20000u; d++) { __NOP(); }
  USB->CNTR = 0u;
  /* FRES 清掉后要给 PMA 一点时间稳定，再写 BTABLE（太急会读到全 0） */
  for (d = 0u; d < 200000u; d++) { __NOP(); }

  USB->ISTR    = 0u;
  USB->BTABLE  = PMA_BTABLE;

  pma_detect_stride();

  usb_reset();

  USB->CNTR = (uint16_t)(CNTR_CTRM | CNTR_RESETM | CNTR_SUSPM | CNTR_WKUPM);

  NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 6u);
  NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
}

uint8_t UsbHid_IsConfigured(void)
{
  return s_configured;
}

/* -------------------------------------------------------------------------- */
/* 发报告                                                                     */
/* -------------------------------------------------------------------------- */
uint32_t UsbHid_SendMouse(uint8_t btn, int8_t dx, int8_t dy, int8_t wheel)
{
  uint8_t n;

  if (s_configured == 0u)
  {
    g_usb_drop++;
    return 0u;
  }

  /* 上一包还没被主机取走就直接放弃这一帧。
     ★ 绝不能"超时强制重挂"：端点仍是 VALID（可能正在传）时改写 PMA
       会让主机收到坏包，连续出错后复位端口，吞吐直接掉到个位数。 */
  if (s_busy != 0u)
  {
    g_usb_drop++;
    return 0u;
  }

  n = USB_HID_REPORT_LEN;

  /* 标准顺序：先挂 NAK，再写缓冲区，最后置 VALID */
  ep_set_tx_stat(HID_EP, EP_STAT_NAK);

  s_last_report[0] = btn;
  s_last_report[1] = (uint8_t)dx;
  s_last_report[2] = (uint8_t)dy;
  s_last_report[3] = (uint8_t)wheel;

  pma_write(PMA_EP1_TX, s_last_report, n);
  *pma_ptr((uint16_t)(PMA_BTABLE + 10u)) = n;   /* EP1 COUNT_TX */

  s_busy = 1u;
  ep_set_tx_stat(HID_EP, EP_STAT_VAL);
  g_usb_sent++;

  return n;
}
