/**
  ******************************************************************************
  * @file    usb_hid.h
  * @brief   飞鼠有线模式：USB HID 鼠标（寄存器级实现，Windows/Linux/macOS 免驱）
  ******************************************************************************
  * 为什么要有这一份：
  *   飞鼠本来只发 2.4G，由 dongle 转 HID。但 dongle 还没做出来，板子上又
  *   刚好把 PA11/PA12（USB-D-/USB-D+）引到了 USB 座 —— 插根线就能当普通
  *   USB 鼠标用，调试手感期间比等 dongle 现实得多。
  *
  * 设备结构：
  *   HID Boot Mouse：class 3 / subclass 1 / protocol 2
  *   EP1 IN 中断端点，4 字节输入报告：[按键位][dx][dy][wheel]
  *   dx/dy/wheel 都是有符号 8 位，**相对位移**（标准鼠标，不是绝对坐标）
  *
  * ★ 与 2.4G 的关系：两条通道**互斥**。main.c 每帧先问 UsbHid_IsConfigured()，
  *   插着线就走 USB，没插线才发 2.4G。这样不需要 VBUS 检测引脚。
  ******************************************************************************
  */

#ifndef __USB_HID_H
#define __USB_HID_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 输入报告长度：1 字节按键位 + X + Y + 滚轮 */
#define USB_HID_REPORT_LEN   4u

/* 按键位（报告第 0 字节） */
#define USB_HID_BTN_LEFT     0x01u
#define USB_HID_BTN_RIGHT    0x02u
#define USB_HID_BTN_MIDDLE   0x04u

/** 初始化 USB 外设并使能中断（无 USB 插入时也安全，只是永远不配置） */
void    UsbHid_Init(void);

/** 1 = 主机已完成 SET_CONFIGURATION，可以发报告了 */
uint8_t UsbHid_IsConfigured(void);

/**
  * @brief 发一帧鼠标报告
  * @param btn   按键位（USB_HID_BTN_xxx 的组合）
  * @param dx    水平位移 -127..+127（正 = 右）
  * @param dy    垂直位移 -127..+127（正 = 下，符合 HID 约定）
  * @param wheel 滚轮 -127..+127（正 = 上滑）
  * @retval 实际发出的字节数；0 = 未配置或上一包还没被主机取走
  */
uint32_t UsbHid_SendMouse(uint8_t btn, int8_t dx, int8_t dy, int8_t wheel);

/** USB 低优先级中断，由 stm32f1xx_it.c 的 USB_LP_CAN1_RX0_IRQHandler 调用 */
void    UsbHid_IrqHandler(void);

/* ---- SWD 诊断（地址见 build/airmouse.map） ---- */
extern volatile uint32_t g_usb_sent;      /* 成功交给端点的报告数 */
extern volatile uint32_t g_usb_drop;      /* 端点忙/未配置丢掉的帧数 */
extern volatile uint32_t g_usb_reset;     /* 收到的 USB 复位次数，插拔会涨 */
extern volatile uint32_t g_usb_done;      /* 主机真正取走（CTR_TX）的次数 */
extern volatile uint8_t  g_usb_setup[8];  /* 最近一次 SETUP 包，排查枚举用 */

#ifdef __cplusplus
}
#endif

#endif /* __USB_HID_H */
