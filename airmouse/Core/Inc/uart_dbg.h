/**
  ******************************************************************************
  * @file    uart_dbg.h
  * @brief   调试串口占位（飞鼠板**没有**可用 UART）
  ******************************************************************************
  * 为什么保留这个头文件：si24r1.c 里带了一堆自检打印，直接删会破坏那份已经在
  * 实板上验证过的驱动。这里用宏把它彻底编掉，行为等于"没有串口"：
  *
  *   DBG_ENABLE = 0  → Dbg_Printf(...) 展开成空语句，不产生任何代码
  *
  * 引脚说明：PA9 = KEY1、PA10 悬空，凑不成一对 UART，所以本板永远不该开
  * DBG_ENABLE。真要调试请用 SWD 读固定 RAM 变量（见 mpu6050.h / keys.h 里的
  * g_ 前缀诊断变量）。
  ******************************************************************************
  */

#ifndef __UART_DBG_H
#define __UART_DBG_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#if (DBG_ENABLE != 0)
#error "飞鼠板没有可用 UART（PA9 已被 KEY1 占用），不要开 DBG_ENABLE"
#endif

#define Dbg_Init()          do { } while (0)
#define Dbg_Printf(...)     do { } while (0)

#ifdef __cplusplus
}
#endif

#endif /* __UART_DBG_H */
