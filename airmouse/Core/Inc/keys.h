/**
  ******************************************************************************
  * @file    keys.h
  * @brief   飞鼠 6 键扫描（上拉输入，按下接地，带消抖）
  ******************************************************************************
  */

#ifndef __KEYS_H
#define __KEYS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 键位编号 = 上行帧 keys 位图的 bit 序号，与 board.h 的注释一致 */
#define KEY_LEFT      0u   /* PA1  LEFT-KEY = 停止移动/校准键（松开时结算零偏） */
#define KEY_RIGHT     1u   /* PA2  RIGHT-KEY = 滚轮键；与 LEFT 同按 1s = 重置陀螺仪 */
#define KEY_POWER     2u   /* PA3  已改作电池 ADC（13 脚），位序保留但不扫键 */
#define KEY_1         3u   /* PA9  KEY1 = 鼠标左键（30 脚） */
#define KEY_2         4u   /* PA8  KEY2 = 鼠标右键（29 脚） */
/* bit5 保留空位：PB12 网络名 TP-SW，已改作 TP4336 保活输出，不再扫描 */

/* 引脚初始化：全部配成上拉输入 */
void Keys_Init(void);

/**
  * @brief 采样一次并做消抖，返回**稳定**的按下位图（bit n = 1 表示按下）
  * @note  必须在主循环里以固定节拍（建议 5~10ms）调用；采样间隔决定消抖时间。
  */
uint16_t Keys_Scan(void);

/**
  * @brief 取出自上帧以来"新按下"的沿（按下瞬间为 1，按住不重复）
  * @note  必须在 Keys_Scan() 之后调用，内部在一次读取后清零。
  */
uint16_t Keys_TakePress(void);

/* 最近一次扫描的稳定位图（SWD 可直接读） */
extern volatile uint16_t g_keys_stable;

#ifdef __cplusplus
}
#endif

#endif /* __KEYS_H */
