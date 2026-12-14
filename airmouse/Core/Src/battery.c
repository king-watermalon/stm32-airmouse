/**
  ******************************************************************************
  * @file    battery.c
  * @brief   电源电压检测实现（ADC1_IN3 / PA3，两颗 10k 分压 = 1:2）
  ******************************************************************************
  * 本工程只有这一处用 ADC，所以 ADC1 由这里独占初始化，不需要和别的模块
  * 共享句柄（旧的「无线摇杆」工程是和摇杆共用，这里简化掉）。
  *
  * ★ 2026-11-29：采样引脚由 PA0 改为 **PA3（13 脚，ADC1_IN3）**，
  *   分压由"未知"改为明确的两颗 10k（ratio = 2）。注意 PA3 原来是 POWER-KEY，
  *   现在已在 keys.c 里置空，不再当按键扫描 —— 否则内部上拉会和分压网络
  *   并联，把读数整体拉高。
  ******************************************************************************
  */

#include "battery.h"

volatile uint16_t g_batt_mv  = 0u;
volatile uint8_t  g_batt_pct = 0u;
volatile uint16_t g_batt_raw = 0u;
volatile uint8_t  g_batt_ok  = 0u;

/* ★ ADC 自检：采内部基准 Vrefint（通道 17）。
   它是一颗与 VDDA 无关的 ~1.20V 带隙基准，所以
        VDDA ≈ 1200mV * 4095 / g_batt_vref
   g_batt_vref 落在 1400~1600 说明 ADC 参考电压就是 3.3V（正常）；
   明显偏离就是 VDDA 没接好/偏低，此时所有外部通道读数都不可信，
   跟 PA3 焊得好不好没关系。这两项只在 SWD 调试时看，不上屏。 */
volatile uint16_t g_batt_vref  = 0u;
volatile uint16_t g_batt_vdda  = 0u;   /* 由 g_batt_vref 换算的 VDDA(mV) */

static ADC_HandleTypeDef s_adc;

/* -------------------------------------------------------------------------- */
/* 初始化                                                                     */
/* -------------------------------------------------------------------------- */
void Battery_Init(void)
{
  GPIO_InitTypeDef      gpio = {0};
  RCC_PeriphCLKInitTypeDef pclk = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_ADC1_CLK_ENABLE();

  /* ★ F1 的 ADC 时钟不在 ADC_InitTypeDef 里（那是 F0/F3/L4 的写法），
     而是在 RCC 的 CFGR.ADCPRE 位，必须走 HAL_RCCEx_PeriphCLKConfig()。
     本工程 ADC 由本文件独占，SystemClock_Config() 里没有配过这一项，
     RCC_CFGR 复位值 ADCPRE=00 → PCLK2/2 = 36MHz，而 ST 规定 ADCCLK
     上限 14MHz。超频后内部采样开关/比较器的建立时间被压缩，采样电容
     充不满，读数会系统性偏低（实测 1.1V 只读到 0.36V，
     恰好约 1/3），表现就是"电量永远判无效、屏上全是 --"。
     72MHz / 6 = 12MHz，留足余量。 */
  pclk.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  pclk.AdcClockSelection    = RCC_ADCPCLK2_DIV6;

  if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK)
  {
    g_batt_ok = 0u;
    return;
  }

  /* 模拟输入：既不能上拉也不能下拉，否则和分压电阻串成网络 */
  gpio.Pin  = VBAT_PIN;
  gpio.Mode = GPIO_MODE_ANALOG;
  HAL_GPIO_Init(VBAT_PORT, &gpio);

  s_adc.Instance                   = ADC1;
  s_adc.Init.ScanConvMode          = ADC_SCAN_DISABLE;
  s_adc.Init.ContinuousConvMode    = DISABLE;
  s_adc.Init.DiscontinuousConvMode = DISABLE;
  s_adc.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
  s_adc.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
  s_adc.Init.NbrOfConversion       = 1u;

  if (HAL_ADC_Init(&s_adc) != HAL_OK)
  {
    g_batt_ok = 0u;
    return;
  }

  /* 上电自校准，不做的话零点会偏几十个码值 */
  (void)HAL_ADCEx_Calibration_Start(&s_adc);
}

/* -------------------------------------------------------------------------- */
/* 单次采样                                                                   */
/* -------------------------------------------------------------------------- */
/* 采指定通道一次（内部通道如 Vrefint 也走这里；HAL_ADC_ConfigChannel
   在 ADC1 上会自动置 CR2.TSVREFE，不需要手动开） */
static uint16_t batt_read_ch(uint32_t ch_id)
{
  ADC_ChannelConfTypeDef ch = {0};
  uint16_t raw = 0u;

  ch.Channel      = ch_id;
  ch.Rank         = ADC_REGULAR_RANK_1;
  /* 两颗 10k 分压，等效源阻抗 10k‖10k = 5k。手册给的公式是
     t_s ≥ (R_source + R_adc) × C_adc × ln(2^12)，5k 下 55.5 周期已经够，
     但这里仍用 239.5 周期（12MHz 下约 20us），给走线电容留余量。 */
  ch.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;

  if (HAL_ADC_ConfigChannel(&s_adc, &ch) != HAL_OK)
  {
    return 0u;
  }

  if (HAL_ADC_Start(&s_adc) != HAL_OK)
  {
    return 0u;
  }

  if (HAL_ADC_PollForConversion(&s_adc, 5u) == HAL_OK)
  {
    raw = (uint16_t)HAL_ADC_GetValue(&s_adc);
  }

  (void)HAL_ADC_Stop(&s_adc);
  return raw;
}

uint16_t Battery_ReadRaw(void)
{
  return batt_read_ch(VBAT_ADC_CH);
}

uint16_t Battery_ReadMv(void)
{
  uint32_t raw = (uint32_t)Battery_ReadRaw();

  /* 先算分压点电压，再乘分压比，避免中间量溢出 */
  return (uint16_t)((raw * VBAT_ADC_VREF_MV * VBAT_DIV_NUM) / VBAT_ADC_FULL_SCALE);
}

uint16_t Battery_ReadMvAvg(void)
{
  uint32_t sum = 0u;
  uint8_t  i;

  for (i = 0u; i < 8u; i++)
  {
    sum += Battery_ReadMv();
  }

  return (uint16_t)(sum / 8u);
}

/* -------------------------------------------------------------------------- */
/* 换算                                                                       */
/* -------------------------------------------------------------------------- */
uint8_t Battery_IsValid(uint16_t raw)
{
  /* 两颗 10k 分压（ratio = 2）时，PA3 电压 = VBAT/2：
   *     4.20V 满电 -> 2.10V -> 码值 2606
   *     3.30V 亏电 -> 1.65V -> 码值 2048
   *     3.00V 保护 -> 1.50V -> 码值 1861
   * 放宽到 1500~2900（对应 VBAT 2.42~4.67V）容纳电阻误差与充电时的抬升。
   * 超出这个范围基本就是"没接分压"：
   *   - 两颗电阻都没焊 → PA3 浮空，读数接近 0 或乱跳（< 1500）
   *   - 只有上电阻   → PA3 = VBAT 直连，读数顶到满量程（> 2900）
   * 两种情况都会让 OLED 显示 "--" 而不是编一个假电量出来。 */
  return (uint8_t)((raw > 1500u) && (raw < 2900u));
}

uint8_t Battery_MvToPercent(uint16_t mv)
{
  if (mv <= VBAT_MIN_MV)
  {
    return 0u;
  }
  if (mv >= VBAT_MAX_MV)
  {
    return 100u;
  }

  return (uint8_t)(((uint32_t)(mv - VBAT_MIN_MV) * 100u) / (VBAT_MAX_MV - VBAT_MIN_MV));
}

uint8_t Battery_Percent(void)
{
  return Battery_MvToPercent(Battery_ReadMvAvg());
}

/* -------------------------------------------------------------------------- */
/* 周期刷新（主循环调用，500ms 一次足够）                                      */
/* -------------------------------------------------------------------------- */
/* ★ 为什么不能直接用 8 次连采的平均（原来的写法）：
 *   1. 8 次转换是背靠背做的，总共几百 us，对"低频"波动毫无抑制力 ——
 *      电池内阻在 2.4G 发射、OLED 刷屏、TP-SW 保活脉冲时都会让电压瞬间跌落，
 *      一次 Update 恰好整个落在跌落窗口里，平均值照样偏低。
 *   2. 每次 Update 都从 0 重新平均，没有跨时间的记忆，于是相邻两次
 *      Update 之间可以差出好几个百分点，屏上就是"忽高忽低"。
 *   3. 首次转换还要给采样电容充电，比后面几次略低，8 次里占 1/8 权重。
 *
 * 对策（三重）：
 *   A. 每次采 16 个、排序后去掉两端各 4 个（去极值平均）—— 剔除偶发跳点；
 *   B. 跨时间的一阶低通（时间常数 ~4 次 = 2s）—— 压掉慢漂；
 *   C. 百分比 2% 滞回 —— 屏上数字不再 23→24→23 来回跳。
 * 另外主循环会在 TP-SW 脉冲后的安静窗口里才调用本函数（见 main.c）。
 */
#define BATT_SAMPLES   16u
#define BATT_TRIM      4u
#define BATT_IIR_SHIFT 2      /* 1/4，越小越平滑但越迟钝 */

static uint16_t s_mv_filt  = 0u;
static uint8_t  s_mv_valid = 0u;
static uint8_t  s_bad_cnt  = 0u;

/* 采 BATT_SAMPLES 个原始码值，排序后去掉两端各 BATT_TRIM 个再平均 */
static uint16_t batt_avg_raw(void)
{
  uint16_t v[BATT_SAMPLES];
  uint32_t sum = 0u;
  uint8_t  i;
  uint8_t  j;

  for (i = 0u; i < BATT_SAMPLES; i++)
  {
    v[i] = Battery_ReadRaw();
  }

  /* 插入排序：16 个元素，72MHz 下开销可忽略，不值得为它引入 qsort */
  for (i = 1u; i < BATT_SAMPLES; i++)
  {
    uint16_t key = v[i];

    j = i;
    while ((j > 0u) && (v[j - 1u] > key))
    {
      v[j] = v[j - 1u];
      j--;
    }
    v[j] = key;
  }

  for (i = (uint8_t)BATT_TRIM; i < (uint8_t)(BATT_SAMPLES - BATT_TRIM); i++)
  {
    sum += v[i];
  }

  return (uint16_t)(sum / (uint32_t)(BATT_SAMPLES - (2u * BATT_TRIM)));
}

void Battery_Update(void)
{
  uint16_t raw;
  uint16_t mv;
  uint8_t  pct;

  /* 丢掉第一次转换：采样电容刚上电，这一发系统性偏低 */
  (void)Battery_ReadRaw();

  /* ---- ADC 参考电压自检（与 PA3 焊接无关，只看 VDDA 是否正常）----
     Vrefint 是片内带隙基准，出厂校准值存在系统存储区 0x1FFFF7BA（单位 mV，
     典型 1200）。它跟 VDDA 无关，所以能反推 VDDA：
         VDDA = vref_mv * 4095 / g_batt_vref
     正常应 ≈ 3300mV（对应 g_batt_vref ≈ 1489）。若 g_batt_vref 明显偏离，
     说明 VDDA 没接/偏低，此时外部通道读数全部不可信。
     ⚠️ 部分国产兼容片该地址是 0xFFFF，所以做了范围校验，超范围退回 1200。 */
  {
    uint16_t vref = batt_read_ch(ADC_CHANNEL_VREFINT);

    g_batt_vref = vref;
    if (vref != 0u)
    {
      uint32_t vref_mv = (uint32_t)(*(volatile uint16_t *)0x1FFFF7BAu);

      if ((vref_mv < 1000u) || (vref_mv > 1400u))
      {
        vref_mv = 1200u;
      }

      g_batt_vdda = (uint16_t)((vref_mv * VBAT_ADC_FULL_SCALE) / (uint32_t)vref);
    }
  }

  raw = batt_avg_raw();

  g_batt_raw = raw;
  g_batt_ok  = Battery_IsValid(raw);

  if (g_batt_ok == 0u)
  {
    /* 读数无效（分压没焊/引脚浮空/ADC 卡住）。★ 不要立刻把屏上数字清 0，
       否则偶发一次无效读数就会让电量闪一下。连续 4 次（约 2s）都无效才认。 */
    if (s_bad_cnt < 4u)
    {
      s_bad_cnt++;
      return;
    }

    g_batt_mv  = 0u;
    g_batt_pct = 0u;
    s_mv_valid = 0u;
    return;
  }

  s_bad_cnt = 0u;

  mv = (uint16_t)(((uint32_t)raw * VBAT_ADC_VREF_MV * VBAT_DIV_NUM) / VBAT_ADC_FULL_SCALE);

  /* 跨时间低通 */
  if (s_mv_valid == 0u)
  {
    s_mv_filt  = mv;
    s_mv_valid = 1u;
  }
  else
  {
    s_mv_filt = (uint16_t)((int32_t)s_mv_filt +
                           (((int32_t)mv - (int32_t)s_mv_filt) / (int32_t)(1u << BATT_IIR_SHIFT)));
  }

  g_batt_mv = s_mv_filt;

  pct = Battery_MvToPercent(s_mv_filt);

  /* 百分比滞回：变化不到 2% 就不改显示值。
     900mV 跨 100% → 1% = 9mV ≈ 4 个 ADC 码，噪声完全能造出 ±1~2% 的跳动。 */
  {
    int16_t d = (int16_t)pct - (int16_t)g_batt_pct;

    if ((g_batt_pct == 0u) || (d >= 2) || (d <= -2))
    {
      g_batt_pct = pct;
    }
  }
}
