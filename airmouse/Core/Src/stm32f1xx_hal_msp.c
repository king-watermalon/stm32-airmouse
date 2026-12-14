/**
  ******************************************************************************
  * @file    stm32f1xx_hal_msp.c
  * @brief   HAL 底层初始化（飞鼠板只用到 SWJ 重映射）
  ******************************************************************************
  * 本板没有 UART（PA9 被 KEY1 占用），所以原来那份 HAL_UART_MspInit 已删除。
  ******************************************************************************
  */

#include "main.h"

void HAL_MspInit(void)
{
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_RCC_PWR_CLK_ENABLE();

#if (BOARD_REMAP_SWJ != 0)
  /* 关 JTAG、留 SWD（SWJ_CFG = 010）：
     释放 PA15/PB3/PB4，同时保住 PA13/PA14 的下载能力。
     本板这三脚虽然悬空，但保持与「无线摇杆」工程一致，避免以后加键踩坑。 */
  __HAL_AFIO_REMAP_SWJ_NOJTAG();
#endif
}
