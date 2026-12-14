/**
  ******************************************************************************
  * @file    stm32f1xx_it.c
  * @brief   中断服务程序（SysTick + USB 有线模式）
  ******************************************************************************
  */

#include "main.h"

#if (USB_ENABLE != 0)
#include "usb_hid.h"
#endif

/* Cortex-M3 异常：出错就停在这里，方便调试器看调用栈 */
void NMI_Handler(void)
{
  while (1)
  {
  }
}

void HardFault_Handler(void)
{
  while (1)
  {
  }
}

void MemManage_Handler(void)
{
  while (1)
  {
  }
}

void BusFault_Handler(void)
{
  while (1)
  {
  }
}

void UsageFault_Handler(void)
{
  while (1)
  {
  }
}

void DebugMon_Handler(void)
{
}

/**
  * @brief HAL 的 1ms 时基
  */
void SysTick_Handler(void)
{
  HAL_IncTick();
}

/**
  * @brief USB 低优先级中断（F1 的 USB 和 CAN1_RX0 共用一个向量）
  * @note  优先级在 UsbHid_Init() 里设成 6（比 SysTick 高，保证枚举阶段
  *        每个 SETUP 都能及时应答；正文字段都很短，不会影响主循环节拍）。
  */
#if (USB_ENABLE != 0)
void USB_LP_CAN1_RX0_IRQHandler(void)
{
  UsbHid_IrqHandler();
}
#endif
