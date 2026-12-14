/**
  ******************************************************************************
  * @file    keys.c
  * @brief   飞鼠 6 键扫描
  ******************************************************************************
  * 电路假设（原理图只有网络名，没有画按键本体）：
  *   每键一端接 GPIO、一端接 GND，GPIO 用**内部上拉**，按下读到 0。
  *   → 如果实测方向相反（读到的按下是 1），把 board.h 的 KEY_ACTIVE_LOW 改 0。
  *
  * 消抖：连续 DEBOUNCE_N 次采样一致才认；主循环 5ms 一次 → 稳约 15~20ms。
  ******************************************************************************
  */

#include "main.h"
#include "keys.h"

#define DEBOUNCE_N   3u   /* 连续几次一致才算稳定 */

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t      pin;
} key_pin_t;

/* ★ 顺序必须和 board.h 的 bit 定义、keys.h 的 KEY_xxx 一致
   ★ PB12 不在这里：它是 TP4336 的保活输出，由 main.c 的 SwtKeepAlive() 独占，
     配成上拉输入会让 TP4336 一直认为"按键按住"，反而可能触发异常关机。
   ★ bit2 是 NULL 占位：PA3 在 2026-11-29 改成了电池 ADC 输入（两个 10k 分压），
     不能再按按键扫 —— 开内部上拉会和分压电阻并成网络，把电压读数整体拉高。
     ★ 不能直接把这一项删掉：s_key[] 是**按位序排的数组**，删掉 bit2 会让
       KEY1/KEY2 从 bit3/bit4 滑到 bit2/bit3，dongle 的 0x08/0x10 判断就全错，
       鼠标左右键会变成"只认得出一个键"。所以留空占位，扫描时跳过。 */
static const key_pin_t s_key[KEY_NUM] =
{
  { GPIOA, GPIO_PIN_1  },   /* bit0 LEFT-KEY  */
  { GPIOA, GPIO_PIN_2  },   /* bit1 RIGHT-KEY */
  { NULL,  0u          },   /* bit2 —— PA3 改作电池 ADC，不扫键 */
  { GPIOA, GPIO_PIN_9  },   /* bit3 KEY1 = 鼠标左键（30 脚） */
  { GPIOA, GPIO_PIN_8  },   /* bit4 KEY2 = 鼠标右键（29 脚） */
};

static uint8_t  s_cnt[KEY_NUM];      /* 连续一致计数 */
static uint8_t  s_level[KEY_NUM];    /* 稳定的"是否按下" 0/1 */
static uint16_t s_press_edge;        /* 新按下的沿 */

volatile uint16_t g_keys_stable = 0u;

void Keys_Init(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint8_t i;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  gpio.Mode  = GPIO_MODE_INPUT;
  gpio.Pull  = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;

  for (i = 0u; i < KEY_NUM; i++)
  {
    if (s_key[i].port == NULL)
    {
      continue;                    /* 位序占位项（如 PA3 已改作 ADC） */
    }

    gpio.Pin = s_key[i].pin;
    HAL_GPIO_Init(s_key[i].port, &gpio);

    s_cnt[i]   = 0u;
    s_level[i] = 0u;
  }

  s_press_edge   = 0u;
  g_keys_stable  = 0u;
}

uint16_t Keys_Scan(void)
{
  uint16_t stable = 0u;
  uint8_t  i;

  for (i = 0u; i < KEY_NUM; i++)
  {
    uint8_t raw;

    if (s_key[i].port == NULL)
    {
      s_level[i] = 0u;             /* 占位项恒为未按下 */
      continue;
    }

    raw = (HAL_GPIO_ReadPin(s_key[i].port, s_key[i].pin) == GPIO_PIN_SET) ? 1u : 0u;

#if (KEY_ACTIVE_LOW != 0)
    raw = (uint8_t)(raw ^ 1u);   /* 低电平 = 按下 */
#endif

    if (raw == s_level[i])
    {
      s_cnt[i] = 0u;             /* 和稳定值相同，重新计数 */
    }
    else
    {
      s_cnt[i]++;
      if (s_cnt[i] >= DEBOUNCE_N)
      {
        s_cnt[i]   = 0u;
        s_level[i] = raw;

        if (raw != 0u)
        {
          s_press_edge |= (uint16_t)(1u << i);
        }
      }
    }

    if (s_level[i] != 0u)
    {
      stable |= (uint16_t)(1u << i);
    }
  }

  g_keys_stable = stable;
  return stable;
}

uint16_t Keys_TakePress(void)
{
  uint16_t p = s_press_edge;

  s_press_edge = 0u;
  return p;
}
