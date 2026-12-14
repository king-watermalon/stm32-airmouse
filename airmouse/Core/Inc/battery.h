/**
  ******************************************************************************
  * @file    battery.h
  * @brief   电源电压检测（PA3 / ADC1_IN3，两个 10k 分压 = 1:2）
  ******************************************************************************
  * 硬件（2026-11-29 用户确认，13 脚）：
  *     VBAT ──[10k]──┬──[10k]── GND
  *                   └── PA3（ADC1_IN3）
  *
  *   PA3 电压 = VBAT / 2：
  *       4.20V 满电 -> 2.10V -> 码值约 2606
  *       3.30V 亏电 -> 1.65V -> 码值约 2048
  *
  * ★ PA3 原为 POWER-KEY，改作 ADC 后已从按键扫描里移除（keys.c 里 bit2 占位）。
  *   若仍按按键方式开内部上拉，会和分压电阻串成网络，读数整体偏高，电量全错。
  * ★ PA3 必须配成**模拟输入**（battery.c 已处理）。
  ******************************************************************************
  */

#ifndef __BATTERY_H
#define __BATTERY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* 配置 PA3 为模拟输入并初始化 ADC1（本工程只有这一处用 ADC） */
void Battery_Init(void);

/* 读一次 ADC 原始码值 0..4095 */
uint16_t Battery_ReadRaw(void);

/* 读一次电池电压（mV），未滤波 */
uint16_t Battery_ReadMv(void);

/* 8 次平均后的电池电压（mV） */
uint16_t Battery_ReadMvAvg(void);

/* mV -> 0..100 百分比，按 VBAT_MIN_MV..VBAT_MAX_MV 线性映射 */
uint8_t Battery_MvToPercent(uint16_t mv);

/* 采样 + 换算一步到位 */
uint8_t Battery_Percent(void);

/* 周期刷新缓存（主循环 500ms 调一次），结果写进 g_batt_* */
void Battery_Update(void);

/* 采样电路是否存在：raw 落在合理区间才算有效（用于区分"没接"和"真亏电"） */
uint8_t Battery_IsValid(uint16_t raw);

/* 缓存值，OLED 直接取，避免每帧都开 ADC（SWD 也能读） */
extern volatile uint16_t g_batt_mv;
extern volatile uint8_t  g_batt_pct;
extern volatile uint16_t g_batt_raw;
extern volatile uint8_t  g_batt_ok;

/* ADC 自检（仅调试看）：内部基准 Vrefint 码值与反推的 VDDA(mV)。
   正常 g_batt_vref ≈ 1489、g_batt_vdda ≈ 3300。 */
extern volatile uint16_t g_batt_vref;
extern volatile uint16_t g_batt_vdda;

#ifdef __cplusplus
}
#endif

#endif /* __BATTERY_H */
