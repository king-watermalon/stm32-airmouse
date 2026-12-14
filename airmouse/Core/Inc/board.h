/**
  ******************************************************************************
  * @file    board.h
  * @brief   飞鼠（Air Mouse）硬件定义 —— STM32F103C8T6 + SI24R1 + MPU6050 + OLED
  ******************************************************************************
  * 引脚来源：docs/原理图.png（用户 2026-11-14 提供），逐脚核对表见
  *           docs/原理图引脚表.md
  *
  * 和「无线摇杆」工程的关系：
  *   - 2.4G（SPI1 + CE/IRQ）引脚**完全相同**，si24r1.c 直接复用；
  *   - OLED 从 PB10/PB11 挪到 **PB6/PB7**；
  *   - PB10/PB11 改成 IMU 的软 I2C；
  *   - 没有摇杆 ADC、没有 WS2812、没有 USB（本板只发 2.4G，USB 由 dongle 出）；
  *   - 按键从 13 个减到 **6 个**。
  ******************************************************************************
  */

#ifndef __BOARD_H
#define __BOARD_H

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* 板级基本参数                                                               */
/* -------------------------------------------------------------------------- */
#define BOARD_NAME            "FLY-MOUSE-V1"
#define BOARD_HSE_HZ          8000000u
#define BOARD_SYSCLK_HZ       72000000u

/* -------------------------------------------------------------------------- */
/* 功能开关                                                                   */
/* -------------------------------------------------------------------------- */

/* 本板 USB 走**有线鼠标模式**：PA11/PA12 已引到 USB 座，插线即标准 HID 鼠标。
   ★ 与 2.4G **互斥**：main.c 每帧先问 UsbHid_IsConfigured()，插着线走 USB，
     没插线才发 2.4G。这样不需要 VBUS 检测引脚，也不用判断"线有没有电"。
   ★ 硬件前提：PA12(D+) 上要有 1.5k 上拉到 3.3V。多数开发板自带 R10，
     自制板要自己确认；没有的话插电脑会完全不枚举（设备管理器一片安静）。 */
#define USB_ENABLE            1

/* 0.96" OLED（SSD1306/SH1106，4 针软 I2C），接 PB6/PB7 */
#define OLED_ENABLE           1

/* MPU6050 六轴（软 I2C），接 PB10/PB11 */
#define IMU_ENABLE            1

/* 调试串口：**没有**。PA9 被 KEY1 占用，PA10 虽空但凑不成一对。
   诊断只能靠 SWD 读固定 RAM（同「无线摇杆」工程的做法）。 */
#define DBG_ENABLE            0

/* -------------------------------------------------------------------------- */
/* 电源管理：TP4336 轻载自动关断保护                                          */
/* -------------------------------------------------------------------------- */
/* TP4336 在输出电流低于约 50mA 且持续 16s 时会关断 5V 输出（省电保护）。
 * 本板 PB12（网络名 TP-SW）接到该芯片的开关输入脚，开漏拉低等效"按一次键"，
 * 可以重置它的关机计时。
 *
 * ★ 所以 PB12 **不再参与按键扫描**（KEY_NUM 由 6 改为 5），改由 SwtKeepAlive()
 *   独占。漏掉这一条，板子上电十几秒就会自己断电。
 * ★ 极性按"拉低 = 按下"处理（与 controller 的 SWT 一致）。若实测反了，
 *   把 SwtKeepAlive() 里的 RESET/SET 互换即可。 */
#define SWT_KEEPALIVE         1
#define SWT_PORT              GPIOB
#define SWT_PIN               GPIO_PIN_12
#define SWT_PULSE_MS          120u     /* 拉低 120ms：短按要"像一次按键"，太短不认 */
#define SWT_PERIOD_MS         5000u    /* 5s 一次；TP4336 窗口 16s，留足余量 */

#define LOAD_KEEPALIVE        0
#define LED_ENABLE            0
#define POWER_LED_ENABLE      0

/* -------------------------------------------------------------------------- */
/* 电源电压检测（PA3 / ADC1_IN3，两个 10k 分压 = 1:2）                        */
/* -------------------------------------------------------------------------- */
/* 2026-11-29 用户确认：电源采集改到 **13 脚 = PA3 = ADC1_IN3**，
 * 用两颗 10k 电阻串联分压，中点进 ADC：
 *
 *      VBAT ──[10k]──┬──[10k]── GND
 *                    └── PA3（ADC1_IN3）
 *
 *   分压比 = (10k+10k)/10k = **2**，即 PA3 电压 = VBAT / 2：
 *       4.20V 满电 -> 2.10V -> 码值约 2606
 *       3.30V 亏电 -> 1.65V -> 码值约 2048
 *
 * ★ PA3 原来是 POWER-KEY（bit2）。改成 ADC 之后**不能再按按键扫描**，
 *   否则内部上拉会和分压电阻并成网络，读数整体偏高、电量全错。
 *   keys.c 里 bit2 已置为未使用（NULL），KEY_NUM 保持 5 以维持
 *   bit3=左键、bit4=右键 的位序不变。
 * ★ PA3 必须配成**模拟输入**（battery.c 已处理），不能开上拉/下拉。
 * ★ 旧注释里说的"自动识别 3:1 / 10:1 分压"在代码里从来没有实现过，
 *   一直是定值 VBAT_DIV_NUM，现已按实际硬件固定为 2。 */
#define BATTERY_ENABLE        1
#define VBAT_PORT             GPIOA
#define VBAT_PIN              GPIO_PIN_3    /* PA3  ADC1_IN3（13 脚） */
#define VBAT_ADC_CH           ADC_CHANNEL_3
#define VBAT_ADC_FULL_SCALE   4095u
#define VBAT_ADC_VREF_MV      3300u
#define VBAT_DIV_NUM          2u            /* 两颗 10k：VBAT = PA3 × 2 */
#define VBAT_MIN_MV           3300u         /* 3.3V 记 0% */
#define VBAT_MAX_MV           4200u         /* 4.2V 记 100% */

/* -------------------------------------------------------------------------- */
/* 按键：6 个，上拉输入 + 按下接地                                           */
/* -------------------------------------------------------------------------- */
/* bit 顺序 = 上行帧 keys 位图的顺序，也是 keys.c 里 s_key[] 的顺序：
 *
 *   bit0  LEFT-KEY   PA1  （**停止移动/校准键**：按住光标停并采样，松开结算零偏）
 *   bit1  RIGHT-KEY  PA2  （**滚轮键**：按住上下摆 = 滚动；与 LEFT 同按 1s = 重置陀螺）
 *   bit2  ——         PA3  （★ 已改作电池 ADC 输入，不再扫键；位序保留成空洞）
 *   bit3  KEY1       PA9  （**鼠标左键**，LQFP48 第 30 脚，⚠️ 占 USART1_TX，
 *                          所以不能开调试串口）
 *   bit4  KEY2       PA8  （**鼠标右键**，LQFP48 第 29 脚）
 *
 *   bit5  —— 保留空位（原 TP-SW / PB12 已改作 TP4336 保活输出，见上文）
 *
 * ★ 改引脚要同时改这里和 keys.c 的 s_key[] 表。
 * ★ 上行帧 keys 字节的 bit5 恒为 0，dongle 侧按 6 位解析也不用改。
 *
 * ★ 注意命名陷阱：KEY1/KEY2 是**鼠标左/右键**（PA9/PA8，30/29 脚）；
 *   LEFT-KEY/RIGHT-KEY 是板子上另外两个键（PA1/PA2），名字里的"左右"跟
 *   鼠标左右键没关系。2026-11-28 用户按脚位确认过：左键 = 30 脚 = PA9，
 *   右键 = 29 脚 = PA8。
 *
 * ★ KEY_NUM 保持 5 而不是 4：s_key[] 是**按位序排的数组**，删掉 bit2 会让
 *   KEY1/KEY2 从 bit3/bit4 滑到 bit2/bit3，dongle 的 0x08/0x10 判断就全错。
 *   所以 bit2 留成 NULL 占位，扫描时跳过。 */
#define KEY_NUM               5u
#define KEY_ACTIVE_LOW        1

/* PB3/PB4/PA15 本板全部悬空，但保持关 JTAG 留 SWD 的习惯做法，
   免得以后往这三个脚上加键时又踩"读不到电平"的坑。 */
#define BOARD_REMAP_SWJ       1

/* -------------------------------------------------------------------------- */
/* 2.4G：SI24R1（nRF24L01 兼容）—— SPI1                                      */
/* -------------------------------------------------------------------------- */
#define RF_SPI_PORT           GPIOA
#define RF_CSN_PORT           GPIOA
#define RF_CSN_PIN            GPIO_PIN_4    /* PA4  SPI1-NSS */
#define RF_SCK_PIN            GPIO_PIN_5    /* PA5  固定 */
#define RF_MISO_PIN           GPIO_PIN_6    /* PA6  固定 */
#define RF_MOSI_PIN           GPIO_PIN_7    /* PA7  固定 */
#define RF_CE_PORT            GPIOB
#define RF_CE_PIN             GPIO_PIN_0    /* PB0  SI-CE */
#define RF_IRQ_PORT           GPIOB
#define RF_IRQ_PIN            GPIO_PIN_1    /* PB1  SI-IRQ */

/* 本板 IRQ 真的连了（旧「无线摇杆」板的 PB1 是摇杆 ADC，所以那边是 0）。
   ★ 置 1 后 si24r1.c 会把 PB1 配成输入上拉；PB0/PB1 在本板都不是 ADC 脚，
     开 1 只是多一条可查的线，不影响别的通道。 */
#define RF_HAS_IRQ            1

/* -------------------------------------------------------------------------- */
/* OLED：软 I2C，PB6 = SCL，PB7 = SDA                                        */
/* -------------------------------------------------------------------------- */
#define OLED_SCL_PORT         GPIOB
#define OLED_SCL_PIN          GPIO_PIN_6    /* PB6  OLED_SCL */
#define OLED_SDA_PORT         GPIOB
#define OLED_SDA_PIN          GPIO_PIN_7    /* PB7  OLED_SDA */
#define OLED_I2C_ADDR7        0x3Cu
#define OLED_I2C_HALF_US      3u            /* 实测 3us 可用、2us 会出假 ACK */
#define OLED_COL_OFFSET       2u            /* SH1106 是 132 列驱动，差 2 列 */
#define OLED_BEACON           0u

/* 显示方向（只影响 SSD1306/SH1106 的两条硬件命令，绘制代码不用改）：
 *   1 = 0xA1 + 0xC8（180° 旋转）   0 = 0xA0 + 0xC0（原始方向）
 * ★ 双色屏的分界线在物理 y=16，180° 旋转后变成逻辑 y=48，
 *   正好落在 16px 行的边界上 —— 所以两种方向下"每行 16px"都不会被切成两色。
 *   2026-11-14：用户换了装配布局，屏装反了 → 由 1 改为 0。
 *   2026-11-29：用户要求把显示反过来 → 由 0 改回 **1**。
 *   ⚠️ 副作用：黄/蓝分界线会跟着转到屏幕下方。即第 1 行（电池图标+标题）
 *     落在蓝色区、第 4 行（读数）落在黄色区。文字都是点亮像素，两种区
 *     都能看清，只是颜色不同。若想保持"标题在黄区"，改 OLED_COL/行序即可。 */
#define OLED_FLIP180          1

/* -------------------------------------------------------------------------- */
/* MPU6050：软 I2C，PB10 = SCL，PB11 = SDA（正是 I2C2 的引脚，但仍走软 I2C）  */
/* -------------------------------------------------------------------------- */
/* 为什么不用硬件 I2C2：
 *   1. 板上没有外部上拉也要能跑（软 I2C 可退回内部上拉降速），
 *   2. 与 OLED 共用同一套 soft_i2c 驱动，出错处理/超时逻辑只维护一份，
 *   3. F1 的 I2C 外设以"卡死难恢复"出名，飞鼠这种 100Hz 实时循环不想踩。
 */
#define IMU_SCL_PORT          GPIOB
#define IMU_SCL_PIN           GPIO_PIN_10   /* PB10 MPU-SCL */
#define IMU_SDA_PORT          GPIOB
#define IMU_SDA_PIN           GPIO_PIN_11   /* PB11 MPU-SDA */
#define IMU_I2C_ADDR7         0x68u         /* AD0 接地 = 0x68 */
#define IMU_I2C_HALF_US       5u            /* MPU 最大 400kHz，5us 留余量 */

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_H */
