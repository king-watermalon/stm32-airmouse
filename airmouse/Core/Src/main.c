/**
  ******************************************************************************
  * @file    main.c
  * @brief   飞鼠（Air Mouse）主程序 —— 陀螺控制光标 + 左右键 + 陀螺遥测
  ******************************************************************************
  * 2026-11-29 定案的控制方式（详见 Control_Update()）：
  *   - KEY1=PA9(30脚)/KEY2=PA8(29脚) 就是鼠标左/右键，**纯点击、无手势**
  *   - **LEFT-KEY(PA1) 按住**：停止移动 + 采零偏样本；松开时结算零偏（校准）
  *   - **LEFT+RIGHT(PA1+PA2) 同按满 1s**：重置陀螺仪（重标零偏 + 清位置/滚轮）
  *   - **RIGHT-KEY(PA2) 按住**：滚轮，上下摆动滚页面
  *   - 其余时候：陀螺角速度 → 光标位移（左/右 = gz，上/下 = gx）
  *
  * 2026-11-28 清理（前一轮）：旧的「陀螺→dx/dy」映射、LEFT-KEY 滚轮模式、
  *   RIGHT-KEY 零偏重标定全部删过一次；本轮按新需求重写了控制层，但**手感宏
  *   重新定义**（MOUSE_COUNTS_PER_DEG / MOUSE_DEADZONE_DPS 等），不是旧参数的复活。
  *
  * 现在还在跑的东西：
  *
  *   MPU6050 ──软 I2C 200Hz──> 去零偏 ──> g_gyro_last[3]
  *                                        └─> Control_Update() ──> g_dx/g_dy（待发队列）
  *
  *   5 个按键 ──5ms 扫描/15ms 消抖──> keys 位图
  *
  *   8 字节帧 @100Hz ──2.4G FLY01 / CH76──> dongle
  *        └─ 两种帧**交替**发（各 50Hz）：
  *             遥测帧 0x5A | gx | gy | gz | xor  → dongle 塞 XInput 轴 → 网页波形
  *             按键帧 keys | dx | dy | wheel | seq | xor → dongle 发 HID 鼠标
  *           见 GYRO_TELEMETRY / GYRO_TELEMETRY_SHARE 两个开关。
  *
  * ★ 帧不能停发：dongle 靠"有没有合法帧"判断链路在线（蓝灯、"已连接"），
  *   飞鼠侧的 g_rf_ok 也靠 ACK 判断 dongle 在位。停发会让两边都显示未连接。
  *
  * 插着线时走 usb_hid.c 的有线 HID 鼠标，与 2.4G 互斥（有线优先）。
  ******************************************************************************
  */

#include "main.h"
#include "oled.h"
#include "si24r1.h"
#include "mpu6050.h"
#include "keys.h"
#include "battery.h"
#include "usb_hid.h"

/* -------------------------------------------------------------------------- */
/* 时间基准                                                                   */
/* -------------------------------------------------------------------------- */
#define IMU_TICK_MS      5u     /* 主循环节拍：200Hz，够快，按键也够灵敏 */
#define RF_EVERY_N_TICK  2u     /* 每 2 拍发一帧 = 100Hz */

/* -------------------------------------------------------------------------- */
/* 陀螺遥测（调试开关）                                                       */
/* -------------------------------------------------------------------------- */
/* 1 = 发"陀螺遥测帧"，网页靠 Gamepad API 读波形：
 *       [0]=0x5A 标记  [1:2]=gx  [3:4]=gy  [5:6]=gz  [7]=xor   （int16 小端）
 *     dongle 会把这三轴塞进 XInput 的 X / Y / RX 轴。
 *
 * 0 = 完全不发遥测（只发按键帧，陀螺照常采样但不外发）。
 *
 * ★ 遥测开启时具体怎么和按键帧共存，由下面的 GYRO_TELEMETRY_SLOT 决定。 */
#ifndef GYRO_TELEMETRY
#define GYRO_TELEMETRY   1
#endif

/* -------------------------------------------------------------------------- */
/* 遥测 / 按键共存策略                                                        */
/* -------------------------------------------------------------------------- */
/* 1 = **交替发送**（默认）：遥测帧和按键帧轮流发，各 50Hz。
 *     一次烧录即同时满足"左右键能点" + "姿态能看到"，
 *     这是当前需求（只要左右键 + 网页看姿态）的最佳配置。
 *
 * 0 = 独占：只发遥测帧，按键完全不发（GYRO_TELEMETRY 的老行为）。
 *     只在"只想测陀螺、绝不希望误触鼠标键"时用。 */
#ifndef GYRO_TELEMETRY_SHARE
#define GYRO_TELEMETRY_SHARE 1
#endif

/* 按键帧是否会被发送（决定 Control_Update 里的位移有无出口） */
#if (GYRO_TELEMETRY == 0) || (GYRO_TELEMETRY_SHARE != 0)
#define KEY_FRAMES_ENABLED 1
#else
#define KEY_FRAMES_ENABLED 0
#endif

/* -------------------------------------------------------------------------- */
/* 鼠标移动手感（★ 调这里）                                                   */
/* -------------------------------------------------------------------------- */
/* 映射关系：**角速度 → 光标速度**。因为 ∫角速度 dt = 转角，所以"转多少度、
 * 光标走多远"是线性的，和"按角度决定距离"等价，而且不需要存累计姿态，
 * 松开手光标就停，不会有积分漂移越跑越偏的问题。
 *
 * 轴向（2026-11-28 用户确认）：
 *     往左 → gz 为负    往右 → gz 为正      →  dx = +gz × 增益
 *     往上 → gx 为负    往下 → gx 为正      →  dy = +gx × 增益（HID 的 y 正值朝下）
 * 两个系数都是正的，不做符号翻转 —— 板子的轴向已经和 HID 惯例一致。 */
#define MOUSE_COUNTS_PER_DEG   35.0f  /* 转 1° 光标走多少个计数（★ 第一个要调的参数）
                                       *   1920 宽屏：1920/35 ≈ 55° 从最左到最右。
                                       *   转手腕转不了太多，10~15 这种值会慢到没法用；
                                       *   嫌抖就往下调（20~25），嫌慢就往上调（45~60）。 */
#define MOUSE_DEADZONE_DPS     1.5f   /* 低于这个角速度当静止：滤手抖、防光标自走
                                       *   实测静止噪声约 ±10 LSB = ±0.15°/s，1.5 有 10 倍余量 */
#define MOUSE_MAX_TICK_COUNTS  60.0f  /* 单拍位移上限，防甩手时一帧跳太远 */
#define MOUSE_MAX_PENDING      3000   /* 待发队列上限，防 int16 溢出（发送时还会钳到 ±127） */

/* 滚轮（RIGHT-KEY 按住时生效）：上下摆动 → 页面滚动
 *   WHEEL_STEPS_PER_DEG：转 1° 滚多少格。
 *     0.10 时摆 90° 才 9 格、还要甩得很快才有速度，实际用起来"几乎不动"，
 *     2026-11-29 用户反馈太小 → 提到 **0.50**（摆 90° ≈ 45 格，轻摆也有明显滚动）。
 *     还嫌慢可加到 0.8~1.2；嫌一格一格跳得太狠就退回 0.3。
 *   WHEEL_DEADZONE_DPS：滚轮单独的死区，比光标那个(1.5)更小。
 *     静止噪声实测约 ±0.15~0.5 °/s，1.0 仍有 2~6 倍余量；
 *     用 1.5 会把"轻轻压一下手腕"这种慢速滚动整个吃掉。 */
#define WHEEL_STEPS_PER_DEG    0.50f
#define WHEEL_DEADZONE_DPS     1.0f
#define WHEEL_MAX_TICK         2.0f   /* 单拍最多滚几格，防猛甩时一下跳过整页 */

/* 一拍对应的秒数：主循环 200Hz */
#define MOUSE_TICK_S           ((float)IMU_TICK_MS / 1000.0f)

/* -------------------------------------------------------------------------- */
/* 冻结 / 重标零偏（左右键同时按住）                                          */
/* -------------------------------------------------------------------------- */
/* 语义：
 *   左右键同时按住  → 光标立刻停住，并开始采集陀螺样本
 *   两个键都松开    → 用采集到的样本重标零偏、位置清零，然后恢复移动
 *
 * ★ 为什么松手时才写零偏、不是按住时立刻写：按住期间板子多半还在动，
 *   样本里混着角速度，直接采信会把零偏标歪。这里做两道门槛：
 *   样本数够（至少 200ms）且三轴峰峰值都很小（说明真的停住了），才写回。 */
#define FREEZE_CAL_MIN_SAMPLES 40u    /* 40 拍 × 5ms = 200ms */
#define FREEZE_CAL_MAX_SAMPLES 400u   /* 2s 封顶，按久了不再累加 */
#define FREEZE_CAL_MAX_MEAN    300    /* 残余零偏超过 300 LSB 视为异常，拒绝 */
#define FREEZE_CAL_MAX_SPAN    80     /* 峰峰值超过 80 LSB 视为手在动，拒绝 */

/* LEFT + RIGHT 同按多久触发"重置陀螺仪"（毫秒） */
#define COMBO_RESET_MS         1000u

/* 冻结期间是否把左右键的"按下"也一起屏蔽掉。
 *   0 = 照常上报（默认）：这两个键本来就是鼠标左右键，按住就是按下。
 *   1 = 屏蔽：冻结手势完全不产生点击，适合把"双键"当纯控制手势用。 */
#ifndef FREEZE_SUPPRESS_CLICK
#define FREEZE_SUPPRESS_CLICK 0
#endif

/* -------------------------------------------------------------------------- */
/* 上行帧：[0]keys [1..2]dx [3..4]dy [5]wheel [6]seq [7]xor                   */
/* -------------------------------------------------------------------------- */
#define FRAME_KEYS    0u
#define FRAME_DX_L    1u
#define FRAME_DX_H    2u
#define FRAME_DY_L    3u
#define FRAME_DY_H    4u
#define FRAME_WHEEL   5u
#define FRAME_SEQ     6u
#define FRAME_XOR     7u

/* -------------------------------------------------------------------------- */
/* 帧分流：按键帧 / 遥测帧 交替发                                             */
/* -------------------------------------------------------------------------- */
/* ★ 2026-11-28 改动：原来 GYRO_TELEMETRY=1 是"只发遥测、按键全丢"。
   现在改成**两种帧轮转发**（每 2 拍一次、交替）：
       第 1 次  遥测帧 0x5A | gx | gy | gz | xor   → dongle 塞 XInput 轴 → 网页
       第 2 次  按键帧 keys | dx | dy | wheel | seq | xor → dongle 发 HID 鼠标
   代价是各降一半：陀螺 50Hz、按键 50Hz。按键本身是"电平"语义，50Hz 完全够
   （人按不到 50 次/秒），陀螺 50Hz 画波形也够看。
   好处是一次烧录就能同时满足"左右键可用" + "姿态上网页"，不用反复改宏重编译。

   帧类型靠 [0] 字节区分，dongle 早已实现自动分流：
     0x5A 不可能出现在按键帧的 keys 上 —— keys 只用到 bit0..4（最大 0x1F），
     而 0x5A 的 bit6=1，任何合法按键位图都不会有这一位。 */
#define FRAME_MAGIC_GYRO 0x5Au

/* -------------------------------------------------------------------------- */
/* 诊断变量（SWD 直读，地址见 build/airmouse.map）                            */
/* -------------------------------------------------------------------------- */
volatile int16_t  g_dx = 0;            /* 本帧发出的水平增量（由 Control_Update 决定） */
volatile int16_t  g_dy = 0;            /* 本帧发出的垂直增量 */
volatile int8_t   g_wheel = 0;         /* 本帧发出的滚轮步数 */
volatile uint8_t  g_rf_ok = 0;         /* 1 = 上一帧收到 ACK（dongle 在线） */
volatile uint32_t g_sent = 0;          /* 已发包数 */
volatile uint32_t g_fail = 0;          /* 没收到 ACK 的包数 */
volatile uint8_t  g_seq = 0;
volatile uint8_t  g_link_mode = 0;     /* 0 = 无线，1 = USB 有线 */
volatile uint32_t g_usb_frames = 0;    /* 走 USB 发出的帧数 */

/* 去零偏后的三轴角速度，单位 LSB（65.5 LSB = 1 °/s），200Hz 刷新。
   控制逻辑的输入，也供 SWD/OLED 观察板子姿态。 */
volatile int16_t  g_gyro_last[3] = { 0, 0, 0 };

/* 冻结手势状态（1 = 左右键同时按住，光标已停） */
volatile uint8_t  g_frozen = 0u;
volatile uint32_t g_freeze_cnt = 0u;     /* 成功重标零偏的次数 */
volatile uint16_t g_freeze_n   = 0u;     /* 上一次冻结期间采到的样本数 */
volatile uint8_t  g_reset_flag = 0u;     /* 1 = LEFT+RIGHT 长按已触发陀螺重置 */

/* 1 = 正在滚轮模式（RIGHT-KEY 按住） */
volatile uint8_t  g_scroll = 0u;

/* -------------------------------------------------------------------------- */
/* 内部状态                                                                   */
/* -------------------------------------------------------------------------- */
static uint8_t  s_frame[RF_PAYLOAD_LEN];
static uint32_t s_tick = 0u;
static uint8_t  s_slot = 0u;      /* 交替发送槽位：0 = 遥测帧，1 = 按键帧 */
static uint32_t s_last_oled_ms = 0u;
static uint8_t  s_rf_ready = 0u;
static uint8_t  s_imu_ready = 0u;

/* TP-SW 脉冲后的安静截止时刻：这之前不采电池，否则读数被拉低 */
static uint32_t s_swt_quiet_until = 0u;

/* 冻结 / 校准状态机 */
#define CAL_IDLE    0u
#define CAL_LEFT    1u    /* LEFT-KEY 单独按住：停止移动 + 采样 */
#define CAL_COMBO   2u    /* LEFT+RIGHT 同按：计时到 1s 触发陀螺重置 */

static uint8_t  s_cal_mode = CAL_IDLE;
static uint16_t s_combo_ms = 0u;
static uint16_t s_cal_n    = 0u;
static int32_t  s_cal_sum[3];
static int16_t  s_cal_min[3];
static int16_t  s_cal_max[3];

/* 亚像素累加：本拍位移不足 1 个计数时把小数留到下一拍 */
static float    s_acc_x = 0.0f;
static float    s_acc_y = 0.0f;
static float    s_acc_w = 0.0f;   /* 滚轮同理：不足一格先攒着 */

static void SystemClock_Config(void);
static void SwtKeepAlive(uint32_t now);
static void Control_Update(int16_t gx, int16_t gy, int16_t gz, uint16_t keys);
#if (GYRO_TELEMETRY != 0)
static void Frame_SendGyro(int16_t gx, int16_t gy, int16_t gz);
#endif
#if (KEY_FRAMES_ENABLED != 0)
static void Frame_Send(uint16_t keys, int16_t dx, int16_t dy, int8_t wheel);
static void Rf_SendPending(uint16_t keys);
static uint8_t Hid_Buttons(uint16_t keys);
static int8_t clamp_i8(int32_t v);
static void Mouse_TakeDelta(int16_t *dx, int16_t *dy, int8_t *wheel);
#endif
#if (USB_ENABLE != 0) && (KEY_FRAMES_ENABLED != 0)
static void Usb_SendPending(uint16_t keys);
#endif
static void Status_Draw(void);

/* -------------------------------------------------------------------------- */
/* 小工具                                                                     */
/* -------------------------------------------------------------------------- */
static void wait_until(uint32_t t)
{
  while ((int32_t)(HAL_GetTick() - t) < 0)
  {
    __NOP();
  }
}

static uint8_t u32_to_str(char *buf, uint32_t v)
{
  char tmp[11];
  uint8_t n = 0u;
  uint8_t i;

  if (v == 0u)
  {
    buf[0] = '0';
    buf[1] = '\0';
    return 1u;
  }

  while ((v != 0u) && (n < 10u))
  {
    tmp[n] = (char)('0' + (v % 10u));
    v /= 10u;
    n++;
  }

  for (i = 0u; i < n; i++)
  {
    buf[i] = tmp[n - 1u - i];
  }
  buf[n] = '\0';
  return n;
}

/* 有符号 16 位转字符串（陀螺读数要带负号），返回字符数 */
#if (GYRO_TELEMETRY != 0)
static uint8_t I16ToStr(char *buf, int16_t v)
{
  int32_t a = (int32_t)v;
  uint8_t n = 0u;

  if (a < 0)
  {
    *buf++ = '-';
    n      = 1u;
    a      = -a;                 /* 用 int32 取反，避免 -(-32768) 溢出 */
  }

  return (uint8_t)(n + u32_to_str(buf, (uint32_t)a));
}
#endif

/* 两位十六进制，调试屏上显示位图用 */
#if (GYRO_TELEMETRY == 0) || (GYRO_TELEMETRY_SHARE != 0)
static void Hex2(char *buf, uint8_t v)
{
  static const char k_hex[17] = "0123456789ABCDEF";

  buf[0] = k_hex[(v >> 4) & 0x0Fu];
  buf[1] = k_hex[v & 0x0Fu];
  buf[2] = '\0';
}
#endif

/* HID 的位移字段是 8 位有符号，超范围要截断而不是溢出回绕。
   不发按键帧的配置下这个函数会被整段裁掉，避免 unused 警告。 */
#if (GYRO_TELEMETRY == 0) || (GYRO_TELEMETRY_SHARE != 0)
static int8_t clamp_i8(int32_t v)
{
  if (v >  127) { return  127; }
  if (v < -127) { return -127; }
  return (int8_t)v;
}
#endif

/* -------------------------------------------------------------------------- */
/* 按键映射                                                                   */
/* -------------------------------------------------------------------------- */
#if (KEY_FRAMES_ENABLED != 0)
/* 按键位图 → HID 鼠标按键位。
 *     KEY1  PA9（LQFP48 第 30 脚）bit3 = 鼠标左键
 *     KEY2  PA8（LQFP48 第 29 脚）bit4 = 鼠标右键
 *
 * ★ 其余键（LEFT-KEY bit0 = PA1、RIGHT-KEY bit1 = PA2）不映射，只进 keys 字节。
 *   bit2 原来接 POWER-KEY(PA3)，2026-11-29 起 PA3 改成电池 ADC，键位上留空。
 *
 * ★ FREEZE_SUPPRESS_CLICK=1 时，左右键同时按住的那一帧不上报点击
 *   （把"双键"当纯控制手势用）。默认 0 = 照常上报。 */
static uint8_t Hid_Buttons(uint16_t keys)
{
  uint8_t b = 0u;

#if (FREEZE_SUPPRESS_CLICK != 0)
  if (g_frozen != 0u)
  {
    return 0u;
  }
#endif

  if ((keys & (uint16_t)(1u << KEY_1)) != 0u) { b |= USB_HID_BTN_LEFT;  }
  if ((keys & (uint16_t)(1u << KEY_2)) != 0u) { b |= USB_HID_BTN_RIGHT; }
  return b;
}
#endif /* KEY_FRAMES_ENABLED */

/* -------------------------------------------------------------------------- */
/* 控制逻辑（★ 飞鼠怎么控制，唯一入口）                                      */
/* -------------------------------------------------------------------------- */
/* 现状（2026-11-29 用户定义）：
 *
 *   LEFT-KEY(PA1) 单独按住    → **停止移动**，同时采陀螺零偏样本；
 *                               松开时样本够且够静就重标零偏（这就是"用来校准"）
 *   LEFT + RIGHT 同时按住 1s  → **重置陀螺仪**：重标零偏 + 清空累计量与待发位移。
 *                               到点只触发一次（锁存），松开后才允许下一次
 *   RIGHT-KEY(PA2) 单独按住   → 滚轮：上下摆动 = 页面滚动，光标不动
 *   其余时候                  → 陀螺角速度换成光标位移：
 *                                 往左(gz<0)/往右(gz>0) → dx
 *                                 往上(gx<0)/往下(gx>0) → dy
 *
 * ★ 鼠标左/右键（KEY1=PA9、KEY2=PA8）现在恢复成**纯点击**，不再带手势。
 *   之前那套"两个鼠标键同按 → 冻结"会让"同时按下左右键"这种正常操作用不了，
 *   而且按下瞬间就已经产生了一次双键点击。手势全部搬到 LEFT-KEY/RIGHT-KEY。
 *
 * 设计取舍：LEFT-KEY 与 LEFT+RIGHT 都会重标零偏，区别是
 *   - LEFT-KEY：随时可用，松手结算，适合日常随手纠一次漂移；
 *   - LEFT+RIGHT 长按 1s：多了一道"确认"（要按满 1 秒），并且是硬重置
 *     （清位置 + 清滚轮残量），适合明显跑偏时彻底归零。
 *
 * 入参：
 *   gx / gy / gz  已去零偏的陀螺原始值，单位 LSB（IMU_GYRO_LSB_PER_DPS = 65.5），200Hz
 *   keys          消抖后的按键位图（bit 定义见 keys.h）
 *
 * 出口：
 *   g_dx / g_dy / g_wheel  **待发队列**（不是本拍增量）：主循环发按键帧时取走并清零。
 *                          因为本函数 200Hz 调用、按键帧只有 50Hz，不累加就丢 3/4 位移。
 */

/* ---- 零偏采样：进入冻结状态时开一组，松手 / 到点时结算 ---- */
static void Cal_Begin(void)
{
  uint8_t i;

  s_cal_n = 0u;
  for (i = 0u; i < 3u; i++)
  {
    s_cal_sum[i] = 0;
    s_cal_min[i] =  32767;
    s_cal_max[i] = -32768;
  }
}

static void Cal_Sample(int16_t gx, int16_t gy, int16_t gz)
{
  if (s_cal_n >= FREEZE_CAL_MAX_SAMPLES)
  {
    return;                       /* 2s 封顶，按久了不再累加 */
  }

  s_cal_sum[0] += gx;
  s_cal_sum[1] += gy;
  s_cal_sum[2] += gz;

  if (gx < s_cal_min[0]) { s_cal_min[0] = gx; }
  if (gx > s_cal_max[0]) { s_cal_max[0] = gx; }
  if (gy < s_cal_min[1]) { s_cal_min[1] = gy; }
  if (gy > s_cal_max[1]) { s_cal_max[1] = gy; }
  if (gz < s_cal_min[2]) { s_cal_min[2] = gz; }
  if (gz > s_cal_max[2]) { s_cal_max[2] = gz; }

  s_cal_n++;
}

/* 结算：样本够、且三轴都够"静"才写回零偏。返回 1 = 真的改了零偏 */
static uint8_t Cal_Apply(void)
{
  uint8_t ok = 1u;
  uint8_t i;
  int32_t mean;

  g_freeze_n = s_cal_n;

  if (s_cal_n < FREEZE_CAL_MIN_SAMPLES)
  {
    return 0u;                    /* 按太短（<200ms），样本不够，不动零偏 */
  }

  for (i = 0u; i < 3u; i++)
  {
    mean = s_cal_sum[i] / (int32_t)s_cal_n;

    /* 峰峰值太大 = 期间板子在动，采信会把零偏标歪 */
    if ((int32_t)(s_cal_max[i] - s_cal_min[i]) > FREEZE_CAL_MAX_SPAN)
    {
      ok = 0u;
    }
    if ((mean > FREEZE_CAL_MAX_MEAN) || (mean < -FREEZE_CAL_MAX_MEAN))
    {
      ok = 0u;
    }
  }

  if (ok == 0u)
  {
    return 0u;
  }

  /* 进来的是"已去零偏的残差"，把残差补进零偏就等于把此刻定成零点。
     g_gyro_bias 是 volatile int32_t，主循环下一拍就会用上新值。 */
  for (i = 0u; i < 3u; i++)
  {
    g_gyro_bias[i] += s_cal_sum[i] / (int32_t)s_cal_n;
  }

  g_freeze_cnt++;
  return 1u;
}

/* 位置 / 滚轮残量全清：冻结期间每拍都调，避免恢复后蹦出一段陈旧位移 */
static void Delta_Flush(void)
{
  s_acc_x = 0.0f;
  s_acc_y = 0.0f;
  s_acc_w = 0.0f;
  g_dx    = 0;
  g_dy    = 0;
  g_wheel = 0;
}

static void Control_Update(int16_t gx, int16_t gy, int16_t gz, uint16_t keys)
{
  const uint8_t k_left  = (uint8_t)(((keys & (uint16_t)(1u << KEY_LEFT))  != 0u) ? 1u : 0u);
  const uint8_t k_right = (uint8_t)(((keys & (uint16_t)(1u << KEY_RIGHT)) != 0u) ? 1u : 0u);

  /* ★ g_wheel 不在这里清零 —— 它和 g_dx/g_dy 一样是待发累加器，
     由发送端 Mouse_TakeDelta() 取走后才清。 */

  /* ============ 1. LEFT + RIGHT 同按：满 1 秒重置陀螺仪 ============ */
  if ((k_left != 0u) && (k_right != 0u))
  {
    if (s_cal_mode != CAL_COMBO)
    {
      s_cal_mode   = CAL_COMBO;
      s_combo_ms   = 0u;
      g_reset_flag = 0u;
      Cal_Begin();
    }

    Cal_Sample(gx, gy, gz);
    if (s_combo_ms < 0xF000u)
    {
      s_combo_ms = (uint16_t)(s_combo_ms + IMU_TICK_MS);
    }

    /* 到点只触发一次：之后继续冻结，直到松手才允许下一次 */
    if ((g_reset_flag == 0u) && (s_combo_ms >= COMBO_RESET_MS))
    {
      (void)Cal_Apply();
      Delta_Flush();
      g_reset_flag = 1u;
    }

    g_scroll = 0u;
    g_frozen = 1u;
    Delta_Flush();                /* 长按期间光标绝不动 */
    return;
  }

  if (s_cal_mode == CAL_COMBO)
  {
    s_cal_mode   = CAL_IDLE;      /* 退出组合，允许下次长按再触发 */
    g_reset_flag = 0u;
  }

  /* ============ 2. LEFT-KEY 单独按住：停止移动 + 采样 ============ */
  if (k_left != 0u)
  {
    if (s_cal_mode != CAL_LEFT)
    {
      s_cal_mode = CAL_LEFT;
      Cal_Begin();
    }

    Cal_Sample(gx, gy, gz);

    g_scroll = 0u;
    g_frozen = 1u;
    Delta_Flush();
    return;
  }

  if (s_cal_mode == CAL_LEFT)
  {
    /* 松手：结算零偏 + 位置归零，这一拍先不动，下一拍恢复移动 */
    (void)Cal_Apply();
    s_cal_mode = CAL_IDLE;
    Delta_Flush();
    g_frozen = 0u;
    return;
  }

  /* ---- 从这里开始不再冻结 ---- */
  g_frozen = 0u;

  /* ---- 滚轮模式：RIGHT-KEY（PA2 / bit1）按住 ----
     ★ 是板上那颗独立的 RIGHT-KEY，**不是**鼠标右键（鼠标右键是 KEY2/PA8）。
     按住期间光标冻结，只把"上下摆动"转成滚轮格数：
       往上（gx < 0）→ 页面向上滚 → HID wheel 取正
       往下（gx > 0）→ 页面向下滚 → HID wheel 取负
     所以系数带负号。这一点和光标的 dy（往下取正）是相反的，别照抄。 */
  if ((keys & (uint16_t)(1u << KEY_RIGHT)) != 0u)
  {
    float vt = (float)gx / IMU_GYRO_LSB_PER_DPS;   /* °/s，上负下正 */
    float dw;
    int32_t iw;

    g_scroll = 1u;

    if ((vt < WHEEL_DEADZONE_DPS) && (vt > -WHEEL_DEADZONE_DPS)) { vt = 0.0f; }

    dw = (-vt) * WHEEL_STEPS_PER_DEG * MOUSE_TICK_S;
    if (dw >  WHEEL_MAX_TICK) { dw =  WHEEL_MAX_TICK; }
    if (dw < -WHEEL_MAX_TICK) { dw = -WHEEL_MAX_TICK; }

    s_acc_w += dw;
    iw = (int32_t)s_acc_w;
    s_acc_w -= (float)iw;

    if ((int32_t)g_wheel + iw >  127) { g_wheel =  127; }
    else if ((int32_t)g_wheel + iw < -127) { g_wheel = -127; }
    else { g_wheel = (int8_t)((int32_t)g_wheel + iw); }

    /* 滚动时光标不动：否则上下摆会把光标一起拖走 */
    s_acc_x = 0.0f;
    s_acc_y = 0.0f;
    g_dx    = 0;
    g_dy    = 0;
    return;
  }

  g_scroll = 0u;
  s_acc_w  = 0.0f;              /* 退出滚轮模式，残留的不足一格直接丢弃 */

  /* ---- 正常移动 ----
     水平取 gz（右为正）、垂直取 gx（下为正），两者都直接乘正增益：
     HID 的 dx 右为正、dy 下为正，和板子的轴向天然一致，不需要翻转。 */
#if (KEY_FRAMES_ENABLED != 0)
  {
    float hz  = (float)gz / IMU_GYRO_LSB_PER_DPS;    /* °/s，右为正 */
    float vt  = (float)gx / IMU_GYRO_LSB_PER_DPS;    /* °/s，下为正 */
    float ddx;
    float ddy;
    int32_t ix;
    int32_t iy;

    /* 死区：静止时陀螺噪声会推着光标慢慢爬，这一条是防它用的 */
    if ((hz < MOUSE_DEADZONE_DPS) && (hz > -MOUSE_DEADZONE_DPS)) { hz = 0.0f; }
    if ((vt < MOUSE_DEADZONE_DPS) && (vt > -MOUSE_DEADZONE_DPS)) { vt = 0.0f; }

    ddx = hz * MOUSE_COUNTS_PER_DEG * MOUSE_TICK_S;
    ddy = vt * MOUSE_COUNTS_PER_DEG * MOUSE_TICK_S;

    if (ddx >  MOUSE_MAX_TICK_COUNTS) { ddx =  MOUSE_MAX_TICK_COUNTS; }
    if (ddx < -MOUSE_MAX_TICK_COUNTS) { ddx = -MOUSE_MAX_TICK_COUNTS; }
    if (ddy >  MOUSE_MAX_TICK_COUNTS) { ddy =  MOUSE_MAX_TICK_COUNTS; }
    if (ddy < -MOUSE_MAX_TICK_COUNTS) { ddy = -MOUSE_MAX_TICK_COUNTS; }

    /* 亚像素累加：小数部分留到下一拍，避免低速时被截断成 0 而完全不动 */
    s_acc_x += ddx;
    s_acc_y += ddy;

    ix = (int32_t)s_acc_x;      /* 向零截断，配合下面的减法就是"取整留余" */
    iy = (int32_t)s_acc_y;
    s_acc_x -= (float)ix;
    s_acc_y -= (float)iy;

    /* 累加进待发队列（按键帧 50Hz 才取一次，所以必须跨拍攒） */
    if ((int32_t)g_dx + ix >  MOUSE_MAX_PENDING) { g_dx =  MOUSE_MAX_PENDING; }
    else if ((int32_t)g_dx + ix < -MOUSE_MAX_PENDING) { g_dx = -MOUSE_MAX_PENDING; }
    else { g_dx = (int16_t)((int32_t)g_dx + ix); }

    if ((int32_t)g_dy + iy >  MOUSE_MAX_PENDING) { g_dy =  MOUSE_MAX_PENDING; }
    else if ((int32_t)g_dy + iy < -MOUSE_MAX_PENDING) { g_dy = -MOUSE_MAX_PENDING; }
    else { g_dy = (int16_t)((int32_t)g_dy + iy); }
  }
#endif
}

/* 取走待发位移/滚轮并清零（发送端调用，一帧一次） */
#if (KEY_FRAMES_ENABLED != 0)
static void Mouse_TakeDelta(int16_t *dx, int16_t *dy, int8_t *wheel)
{
  *dx    = g_dx;
  *dy    = g_dy;
  *wheel = g_wheel;

  g_dx    = 0;
  g_dy    = 0;
  g_wheel = 0;
}
#endif

/* -------------------------------------------------------------------------- */
/* 组帧发送（按键帧）                                                         */
/* -------------------------------------------------------------------------- */
#if (GYRO_TELEMETRY == 0) || (GYRO_TELEMETRY_SHARE != 0)
static void Frame_Send(uint16_t keys, int16_t dx, int16_t dy, int8_t wheel)
{
  uint8_t i;
  uint8_t x = 0u;

  s_frame[FRAME_KEYS]  = (uint8_t)keys;
  s_frame[FRAME_DX_L]  = (uint8_t)((uint16_t)dx & 0xFFu);
  s_frame[FRAME_DX_H]  = (uint8_t)(((uint16_t)dx >> 8) & 0xFFu);
  s_frame[FRAME_DY_L]  = (uint8_t)((uint16_t)dy & 0xFFu);
  s_frame[FRAME_DY_H]  = (uint8_t)(((uint16_t)dy >> 8) & 0xFFu);
  s_frame[FRAME_WHEEL] = (uint8_t)wheel;
  s_frame[FRAME_SEQ]   = g_seq;

  for (i = 0u; i < (RF_PAYLOAD_LEN - 1u); i++)
  {
    x ^= s_frame[i];
  }
  s_frame[FRAME_XOR] = x;

  if (s_rf_ready != 0u)
  {
    uint8_t rc = Si24r1_Send(s_frame, RF_PAYLOAD_LEN);

    g_sent++;
    g_rf_ok = (uint8_t)((rc == 0u) ? 1u : 0u);
    if (rc != 0u)
    {
      g_fail++;
    }
  }

  g_seq++;
}

/* 发一帧按键帧，位移取自发待发队列（取走即清零） */
static void Rf_SendPending(uint16_t keys)
{
  int16_t ddx;
  int16_t ddy;
  int8_t  dwh;

  Mouse_TakeDelta(&ddx, &ddy, &dwh);
  Frame_Send(keys, ddx, ddy, dwh);
}
#endif /* KEY_FRAMES_ENABLED */

#if (USB_ENABLE != 0) && (KEY_FRAMES_ENABLED != 0)
/* 有线优先：插着线时走 USB HID，位移/滚轮同样取自发待发队列 */
static void Usb_SendPending(uint16_t keys)
{
  int16_t ddx;
  int16_t ddy;
  int8_t  dwh;

  Mouse_TakeDelta(&ddx, &ddy, &dwh);
  (void)UsbHid_SendMouse(Hid_Buttons(keys), clamp_i8(ddx), clamp_i8(ddy), dwh);
  g_usb_frames++;
}
#endif

/* -------------------------------------------------------------------------- */
/* 陀螺遥测帧发送                                                             */
/* -------------------------------------------------------------------------- */
/* 8 字节：0x5A | gx | gy | gz | xor（三轴都是 int16 小端）。
   占满整个帧，所以这一帧不带按键、不带位移。dongle 见到 0x5A 就把它
   塞进 XInput 的轴字段，网页用 Gamepad API 读回原始 LSB 值。
   和按键帧的关系见 GYRO_TELEMETRY_SHARE。 */
#if (GYRO_TELEMETRY != 0)
static void Frame_SendGyro(int16_t gx, int16_t gy, int16_t gz)
{
  uint8_t i;
  uint8_t x = 0u;

  s_frame[0] = FRAME_MAGIC_GYRO;
  s_frame[1] = (uint8_t)((uint16_t)gx & 0xFFu);
  s_frame[2] = (uint8_t)(((uint16_t)gx >> 8) & 0xFFu);
  s_frame[3] = (uint8_t)((uint16_t)gy & 0xFFu);
  s_frame[4] = (uint8_t)(((uint16_t)gy >> 8) & 0xFFu);
  s_frame[5] = (uint8_t)((uint16_t)gz & 0xFFu);
  s_frame[6] = (uint8_t)(((uint16_t)gz >> 8) & 0xFFu);

  for (i = 0u; i < (RF_PAYLOAD_LEN - 1u); i++)
  {
    x ^= s_frame[i];
  }
  s_frame[RF_PAYLOAD_LEN - 1u] = x;

  if (s_rf_ready != 0u)
  {
    uint8_t rc = Si24r1_Send(s_frame, RF_PAYLOAD_LEN);

    g_sent++;
    g_rf_ok = (uint8_t)((rc == 0u) ? 1u : 0u);
    if (rc != 0u)
    {
      g_fail++;
    }
  }

  g_seq++;
}
#endif /* GYRO_TELEMETRY != 0 */

/* -------------------------------------------------------------------------- */
/* TP4336 保活：每 5s 把 TP-SW(PB12) 拉低 120ms，等效按一次键                */
/* -------------------------------------------------------------------------- */
/* 为什么必须做：TP4336 在输出电流长期低于约 50mA 时会判定"空载"并关断 5V，
 * 窗口约 16s。飞鼠待机时整板可能只有二三十毫安，必然被误判。
 * 周期给它一个"按键"信号即可重置计时。
 *
 * 用开漏输出而不是推挽：只主动拉低，释放时交给板上原有上拉，避免和芯片
 * 内部的按键检测电路对顶。释放后切成高阻输入，彻底不干预该节点。 */
static void SwtKeepAlive(uint32_t now)
{
#if (SWT_KEEPALIVE != 0)
  static uint32_t t_last    = 0u;
  static uint32_t t_release = 0u;
  static uint8_t  busy      = 0u;
  GPIO_InitTypeDef gpio = {0};

  if (busy == 0u)
  {
    if ((now - t_last) >= SWT_PERIOD_MS)
    {
      t_last = now;

      gpio.Pin   = SWT_PIN;
      gpio.Mode  = GPIO_MODE_OUTPUT_OD;
      gpio.Speed = GPIO_SPEED_FREQ_LOW;
      HAL_GPIO_Init(SWT_PORT, &gpio);

      HAL_GPIO_WritePin(SWT_PORT, SWT_PIN, GPIO_PIN_RESET);
      t_release = now + SWT_PULSE_MS;
      busy      = 1u;

      /* 拉低期间整板负载/电压都会动一下，电池 ADC 这时采样必然偏低。
         记一个安静窗口，让 Battery_Update 等到脉冲结束后再采。 */
      s_swt_quiet_until = now + SWT_PULSE_MS + 300u;
    }
  }
  else if ((int32_t)(now - t_release) >= 0)
  {
    gpio.Pin  = SWT_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(SWT_PORT, &gpio);
    busy = 0u;
  }
#else
  (void)now;
#endif
}

/* -------------------------------------------------------------------------- */
/* 电池图标：19x9（17x9 外框 + 2x3 正极凸起），按 pct 填充内部                 */
/* -------------------------------------------------------------------------- */
static void Battery_Icon(uint8_t x, uint8_t y, uint8_t pct, uint8_t valid)
{
  uint8_t fill;

  OLED_FillRect(x, y, 17u, 1u, 1u);                                   /* 上框 */
  OLED_FillRect(x, (uint8_t)(y + 8u), 17u, 1u, 1u);                   /* 下框 */
  OLED_FillRect(x, y, 1u, 9u, 1u);                                    /* 左框 */
  OLED_FillRect((uint8_t)(x + 16u), y, 1u, 9u, 1u);                   /* 右框 */
  OLED_FillRect((uint8_t)(x + 17u), (uint8_t)(y + 3u), 2u, 3u, 1u);   /* 正极 */

  /* 没采到电压就只画空壳，不要编一个假电量出来 */
  if (valid == 0u)
  {
    return;
  }

  /* 内部净宽 13 px（x+2 .. x+14）、净高 5 px（y+2 .. y+6） */
  fill = (uint8_t)((pct * 13u) / 100u);
  if ((pct != 0u) && (fill == 0u))
  {
    fill = 1u;      /* 还有电就至少亮 1 px，别显示成空壳 */
  }
  if (fill > 13u)
  {
    fill = 13u;
  }

  if (fill != 0u)
  {
    OLED_FillRect((uint8_t)(x + 2u), (uint8_t)(y + 2u), fill, 5u, 1u);
  }
}

/* -------------------------------------------------------------------------- */
/* OLED 状态页                                                                */
/* -------------------------------------------------------------------------- */
/* 本屏 128x64，16x16 汉字 + 8x16 数字，一行 16px。2026-11-29 精简后的布局：
 *
 *     y=0    左上：电池图标 + 百分比      右上：连接状态（中文，右对齐）
 *     y=16   陀螺读数 X / Z（IMU 掉线时改显示「陀螺 失败」）
 *     y=32   按键位图 K + 实际发出的鼠标键位 M [+ S/W 状态]
 *     y=48   留空
 *
 * 去掉的东西：标题"飞鼠"（本来就知道）、单独的"无线/有线"行、"陀螺 成功"行
 *   —— 有线/无线已经含在右上角状态里，IMU 只在失败时才占一行。
 *
 * ★ 2026-11-29 起 OLED_FLIP180=1（显示翻转 180°），按逻辑坐标画、由屏幕硬件
 *   命令反显，代码不用动；但黄/蓝分界线跟着转到下方 —— 逻辑 y=48 落在黄区。
 *   正好那行留空，不浪费黄区。
 * ★ 16x16 字库只有 28 个汉字（见 cjkfont16.c），"键"不在里面。所以读数行
 *   全用 ASCII，免得缺字时显示成空心框。 */
static void Status_Draw(void)
{
#if (OLED_ENABLE != 0)
  char    line[12];
  uint8_t n;

  OLED_Clear();

  /* ---- 第 1 行 左：电池图标 + 百分比 ---- */
  Battery_Icon(2u, 4u, g_batt_pct, g_batt_ok);

  if (g_batt_ok != 0u)
  {
    n = u32_to_str(line, g_batt_pct);
    line[n]      = '%';
    line[n + 1u] = '\0';
  }
  else
  {
    line[0] = '-';
    line[1] = '-';
    line[2] = '\0';
  }
  OLED_ShowStr8x16(25u, 0u, line, 0u);

  /* ---- 第 1 行 右：连接状态（中文，右对齐到 128） ----
     3 字占 48px -> x=80；2 字占 32px -> x=96 */
  if (g_link_mode != 0u)
  {
    (void)OLED_ShowCJK16(96u, 0u, "有线", 0u);          /* 插着 USB 线 */
  }
  else if (s_rf_ready == 0u)
  {
    (void)OLED_ShowCJK16(96u, 0u, "失败", 0u);          /* 2.4G 模块没起来 */
  }
  else if (g_rf_ok != 0u)
  {
    (void)OLED_ShowCJK16(80u, 0u, "已连接", 0u);
  }
  else
  {
    (void)OLED_ShowCJK16(80u, 0u, "未连接", 0u);
  }

  /* ---- 第 2 行：陀螺读数 ---- */
#if (GYRO_TELEMETRY != 0)
  {
    uint8_t x;

    if (s_imu_ready == 0u)
    {
      /* IMU 没起来：明确报错，比显示三个 0 强（0 会被当成"静止"） */
      (void)OLED_ShowCJK16(0u, 16u, "陀螺", 0u);
      (void)OLED_ShowCJK16(40u, 16u, "失败", 0u);
    }
    else
    {
      OLED_ShowStr8x16(0u, 16u, "X", 0u);
      n = I16ToStr(line, g_gyro_last[0]);
      OLED_ShowStr8x16(8u, 16u, line, 0u);

      x = (uint8_t)(8u + (8u * n) + 6u);
      OLED_ShowStr8x16(x, 16u, "Z", 0u);
      (void)I16ToStr(line, g_gyro_last[2]);
      OLED_ShowStr8x16((uint8_t)(x + 8u), 16u, line, 0u);
    }
  }
#endif

  /* ---- 第 3 行：按键位图 + 鼠标键位 ----
     K = 扫描到的原始位图（bit0..4），M = Hid_Buttons() 换算出的 HID 键位
     （bit0=左键 bit1=右键）。按哪个键左边对应 bit 就亮，右边没跟着变说明
     该键还没映射到 HID。末尾 S = 冻结中（左右键同按）、W = 滚轮模式。 */
#if (KEY_FRAMES_ENABLED != 0)
  {
    uint8_t kx = 48u;

    OLED_ShowStr8x16(0u, 32u, "K", 0u);
    Hex2(line, (uint8_t)g_keys_stable);
    OLED_ShowStr8x16(8u, 32u, line, 0u);

    OLED_ShowStr8x16(kx, 32u, "M", 0u);
    Hex2(line, Hid_Buttons((uint16_t)g_keys_stable));
    OLED_ShowStr8x16((uint8_t)(kx + 8u), 32u, line, 0u);

    if (g_reset_flag != 0u)
    {
      OLED_ShowStr8x16((uint8_t)(kx + 26u), 32u, "R", 0u);   /* R = 已重置陀螺 */
    }
    else if (g_frozen != 0u)
    {
      OLED_ShowStr8x16((uint8_t)(kx + 26u), 32u, "S", 0u);   /* S = 停止移动/校准中 */
    }
    else if (g_scroll != 0u)
    {
      OLED_ShowStr8x16((uint8_t)(kx + 26u), 32u, "W", 0u);   /* W = 滚轮模式 */
    }
  }
#endif

  OLED_RefreshDirty();
#endif
}

/* -------------------------------------------------------------------------- */
/* 主函数                                                                     */
/* -------------------------------------------------------------------------- */
int main(void)
{
  uint32_t t_next;
  uint32_t t_batt = 0u;
  uint32_t now;
  uint16_t keys = 0u;

  HAL_Init();
  SystemClock_Config();

  Keys_Init();

  /* ---- USB 有线模式 ----
     ★ 无条件初始化：没插线时主机永远不来枚举，s_configured 保持 0，
       发送端自动退回 2.4G。这样不需要 VBUS 检测引脚。 */
#if (USB_ENABLE != 0)
  UsbHid_Init();
#endif

  /* ---- 电源检测：ADC1_IN3 / PA3（13 脚，两颗 10k 分压） ---- */
#if (BATTERY_ENABLE != 0)
  Battery_Init();
#endif

  /* ---- IMU：失败也要继续跑，至少按键还能用（方便排查是哪个模块坏了） ---- */
#if (IMU_ENABLE != 0)
  s_imu_ready = (uint8_t)((Mpu6050_Init() == 0u) ? 1u : 0u);
#endif

  /* ---- 2.4G ---- */
  if (Si24r1_Init() == 0u)
  {
    (void)Si24r1_TxInit();

    /* ★ 光"SPI 外设初始化成功"不算数 —— 那只说明配置寄存器写进去了。
       必须真的把 CONFIG 读回来（IsPresent）才算模块在位，
       否则模块没焊/没供电时屏上只会一直显示"未连接"，查不出根因。
       读回 g_rf_diag[0] 与 g_rf_diag[10]（CSN 低时 MISO 悬空）现场看。 */
    s_rf_ready = Si24r1_IsPresent();
  }

  /* ---- OLED ---- */
#if (OLED_ENABLE != 0)
  (void)OLED_Init();
#endif

  s_frame[FRAME_KEYS]  = 0u;
  s_frame[FRAME_DX_L]  = 0u;
  s_frame[FRAME_DX_H]  = 0u;
  s_frame[FRAME_DY_L]  = 0u;
  s_frame[FRAME_DY_H]  = 0u;
  s_frame[FRAME_WHEEL] = 0u;
  s_frame[FRAME_SEQ]   = 0u;
  s_frame[FRAME_XOR]   = 0u;

  s_last_oled_ms = HAL_GetTick();

#if (BATTERY_ENABLE != 0)
  Battery_Update();          /* 上电先读一次，首屏就能看到电量 */
#endif

  Status_Draw();

  t_next = HAL_GetTick();

  for (;;)
  {
    t_next += IMU_TICK_MS;
    wait_until(t_next);

    now = HAL_GetTick();

    /* ---- 0. TP4336 保活：必须先做，否则十几秒后整板断电 ---- */
    SwtKeepAlive(now);

    /* ---- 1. 按键（每 5ms 一次，DEBOUNCE_N=3 → 约 15ms 消抖） ---- */
    keys = Keys_Scan();
    (void)Keys_TakePress();      /* 按下沿目前没人用，读掉清零即可 */

    /* ---- 2. 读陀螺并去零偏：只作诊断输入，不产生位移 ----
       先清零再填：读失败时 g_gyro_last 保持 0，不会把上一拍的残值喂给控制层。 */
    g_gyro_last[0] = 0;
    g_gyro_last[1] = 0;
    g_gyro_last[2] = 0;

#if (IMU_ENABLE != 0)
    if (s_imu_ready != 0u)
    {
      int16_t gx = 0, gy = 0, gz = 0;

      if (Mpu6050_ReadGyro(&gx, &gy, &gz) == 0u)
      {
        g_gyro_last[0] = (int16_t)((int32_t)gx - g_gyro_bias[0]);
        g_gyro_last[1] = (int16_t)((int32_t)gy - g_gyro_bias[1]);
        g_gyro_last[2] = (int16_t)((int32_t)gz - g_gyro_bias[2]);
      }
    }
#endif

    /* ---- 3. 控制逻辑（空壳）：输入三轴角速度 + 按键，输出 g_dx/g_dy/g_wheel ---- */
    Control_Update(g_gyro_last[0], g_gyro_last[1], g_gyro_last[2], keys);

    /* ---- 4. 每 2 拍发一帧（100Hz 槽位） ---- */
    s_tick++;
    if (s_tick >= RF_EVERY_N_TICK)
    {
      s_tick = 0u;

#if (GYRO_TELEMETRY != 0) && (GYRO_TELEMETRY_SHARE != 0)
      /* ---- 交替发送：槽位奇偶决定这一帧发什么 ----
         偶数槽 = 遥测帧（陀螺上网页），奇数槽 = 按键帧（左右键生效）。
         各占 50Hz。按键是电平语义，50Hz 足够；陀螺画波形也够。
         ★ 必须交替而不是"按键变化时才发"：dongle 靠"750ms 内有合法帧"
           判链路在线，只发遥测会让按键只有在按下那一刻才到、松开的沿
           可能丢（松开也是一个信息）。
         ★ 有线优先仍然成立：插着 USB 线时只发按键帧（HID 鼠标），
           不发遥测 —— HID 鼠标报告是位移语义，装不下角速度。 */
      s_slot ^= 1u;

#if (USB_ENABLE != 0)
      if (UsbHid_IsConfigured() != 0u)
      {
        g_link_mode = 1u;
        Usb_SendPending(keys);
      }
      else
      {
        g_link_mode = 0u;
        if (s_slot == 0u)
        {
          Frame_SendGyro(g_gyro_last[0], g_gyro_last[1], g_gyro_last[2]);
        }
        else
        {
          Rf_SendPending(keys);
        }
      }
#else
      g_link_mode = 0u;
      if (s_slot == 0u)
      {
        Frame_SendGyro(g_gyro_last[0], g_gyro_last[1], g_gyro_last[2]);
      }
      else
      {
        Rf_SendPending(keys);
      }
#endif

#elif (GYRO_TELEMETRY != 0)
      /* ---- 独占遥测：只发陀螺帧，按键完全不发 ---- */
      g_link_mode = 0u;
      Frame_SendGyro(g_gyro_last[0], g_gyro_last[1], g_gyro_last[2]);

#else
      /* ---- 纯按键模式：完全不发遥测 ---- */
#if (USB_ENABLE != 0)
      if (UsbHid_IsConfigured() != 0u)
      {
        /* 有线优先：插着线就走 USB，不发 2.4G（否则 dongle 会同时驱动，双份输入） */
        g_link_mode = 1u;
        Usb_SendPending(keys);
      }
      else
      {
        g_link_mode = 0u;
        Rf_SendPending(keys);
      }
#else
      g_link_mode = 0u;
      Rf_SendPending(keys);
#endif
#endif /* GYRO_TELEMETRY / SHARE */
    }

    /* ---- 5. 电量：500ms 更新一次缓存；TP-SW 脉冲刚结束的窗口里不采 ---- */
#if (BATTERY_ENABLE != 0)
    if (((now - t_batt) >= 500u) && ((int32_t)(now - s_swt_quiet_until) >= 0))
    {
      t_batt = now;
      Battery_Update();
    }
#endif

    /* ---- 6. OLED：500ms 刷一次；按键状态变化时立刻刷 ----
       没有位移之后不需要再按"静止多久"决定刷新；按键变化才是最值得及时
       反映的事件（能直接看到位图和鼠标键位同步变化）。 */
#if (OLED_ENABLE != 0)
    {
      static uint16_t s_ui_keys = 0xFFFFu;

      if (((now - s_last_oled_ms) >= 500u) || (keys != s_ui_keys))
      {
        s_last_oled_ms = now;
        s_ui_keys      = keys;
        Status_Draw();
      }
    }
#endif

    /* 万一被 OLED 刷新之类的长操作拖过头，重新对齐节拍而不是狂补 */
    if ((int32_t)(HAL_GetTick() - t_next) > (int32_t)IMU_TICK_MS)
    {
      t_next = HAL_GetTick();
    }
  }
}

/* -------------------------------------------------------------------------- */
/* 72MHz：HSE 8MHz × 9，AHB /1，APB1 /2(36MHz)，APB2 /1(72MHz)                */
/* -------------------------------------------------------------------------- */
static void SystemClock_Config(void)
{
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};

  osc.OscillatorType      = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState            = RCC_HSE_ON;
  osc.HSEPredivValue      = RCC_HSE_PREDIV_DIV1;
  osc.PLL.PLLState        = RCC_PLL_ON;
  osc.PLL.PLLSource       = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLMUL          = RCC_PLL_MUL9;

  if (HAL_RCC_OscConfig(&osc) != HAL_OK)
  {
    Error_Handler();
  }

  clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                       RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV2;
  clk.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

void Error_Handler(void)
{
  __disable_irq();
  for (;;)
  {
  }
}
