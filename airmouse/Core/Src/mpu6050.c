/**
  ******************************************************************************
  * @file    mpu6050.c
  * @brief   MPU6050 驱动实现（软 I2C）
  ******************************************************************************
  */

#include "main.h"
#include "soft_i2c.h"
#include "mpu6050.h"

/* 与 OLED 各自一条总线（引脚不同，互不影响） */
static SoftI2C s_imu;

volatile uint8_t  g_imu_ok   = 0u;
volatile uint8_t  g_imu_who  = 0u;
volatile uint16_t g_imu_err  = 0u;
volatile int32_t  g_gyro_bias[3] = { 0, 0, 0 };

static uint8_t imu_write(uint8_t reg, uint8_t val)
{
  if (SoftI2C_WriteReg(&s_imu, IMU_I2C_ADDR7, reg, val) != SOFT_I2C_OK)
  {
    g_imu_err++;
    return 1u;
  }
  return 0u;
}

uint8_t Mpu6050_WhoAmI(void)
{
  uint8_t v = 0u;

  if (SoftI2C_ReadReg(&s_imu, IMU_I2C_ADDR7, MPU_REG_WHO_AM_I, &v) != SOFT_I2C_OK)
  {
    g_imu_err++;
    return 0u;
  }
  return v;
}

uint8_t Mpu6050_Init(void)
{
  uint8_t who;
  uint8_t i;

  /* PB10/PB11 配开漏。4 针模块没上拉时要靠内部上拉，速率已按 5us 放慢。 */
  SoftI2C_Init(&s_imu,
               IMU_SCL_PORT, IMU_SCL_PIN,
               IMU_SDA_PORT, IMU_SDA_PIN,
               IMU_I2C_HALF_US);

  /* 上电后器件需要时间完成内部复位与振荡器起振。
     实测冷启动 50ms 不够：第一次探测直接 NACK，重新复位后才读得到 0x98。
     这里给 150ms，并且失败再重试 3 次（每次间隔 50ms）。 */
  HAL_Delay(150u);

  who = 0u;
  for (i = 0u; i < 3u; i++)
  {
    who = Mpu6050_WhoAmI();
    if (who != 0u)
    {
      break;
    }
    HAL_Delay(50u);
  }
  g_imu_who = who;

  if (who == 0u)
  {
    g_imu_ok = 0u;
    return 1u;                    /* I2C 完全没应答 */
  }

  /* 兼容片：只接受已知的一批 WHO_AM_I，太宽松会把总线上别的器件当 IMU */
  if ((who != MPU_WHO_6050) && (who != 0x70u) && (who != 0x71u) &&
      (who != 0x72u) && (who != 0x73u) && (who != 0x98u))
  {
    g_imu_ok = 0u;
    return 2u;
  }

  /* 1. 复位（DEVICE_RESET），等 100ms 让内部寄存器回默认 */
  (void)imu_write(MPU_REG_PWR_MGMT_1, 0x80u);
  HAL_Delay(100u);

  /* 2. 唤醒并选 PLL（X 轴陀螺）作为时钟源，比内部 RC 稳得多 */
  (void)imu_write(MPU_REG_PWR_MGMT_1, 0x01u);
  HAL_Delay(10u);

  /* 3. 采样率：内部 1kHz / (1 + SMPLRT_DIV)。9 → 100Hz，正好对齐主循环 */
  (void)imu_write(MPU_REG_SMPLRT_DIV, 0x09u);

  /* 4. DLPF = 3（44Hz 带宽，1kHz 采样）：滤掉手抖的高频抖动，
        延迟约 4.9ms，飞鼠体感上察觉不到 */
  (void)imu_write(MPU_REG_CONFIG, 0x03u);

  /* 5. 陀螺量程 ±500 dps：FS_SEL=1 → 0x08。飞鼠挥动很少超过 300dps，
        ±250 容易削顶，±1000 分辨率又浪费 */
  (void)imu_write(MPU_REG_GYRO_CONFIG, 0x08u);

  /* 6. 加速度量程 ±4g → AFS_SEL=1 → 0x08 */
  (void)imu_write(MPU_REG_ACCEL_CONFIG, 0x08u);

  HAL_Delay(20u);

  /* 7. 零偏标定。飞鼠此时必须静止 */
  for (i = 0u; i < 3u; i++)
  {
    g_gyro_bias[i] = 0;
  }
  Mpu6050_Calibrate(200u);

  g_imu_ok = 1u;
  return 0u;
}

uint8_t Mpu6050_ReadGyro(int16_t *gx, int16_t *gy, int16_t *gz)
{
  uint8_t buf[6];

  /* 0x43 = GYRO_XOUT_H，连续 6 字节 */
  if (SoftI2C_ReadBytes(&s_imu, IMU_I2C_ADDR7, 0x43u, buf, 6u) != SOFT_I2C_OK)
  {
    g_imu_err++;
    return 1u;
  }

  *gx = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
  *gy = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
  *gz = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
  return 0u;
}

uint8_t Mpu6050_Read(Imu6Axis *out)
{
  uint8_t buf[14];

  if (SoftI2C_ReadBytes(&s_imu, IMU_I2C_ADDR7, MPU_REG_ACCEL_XOUT_H, buf, 14u) != SOFT_I2C_OK)
  {
    g_imu_err++;
    return 1u;
  }

  out->ax   = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
  out->ay   = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
  out->az   = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
  out->temp = (int16_t)(((uint16_t)buf[6]  << 8) | buf[7]);
  out->gx   = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
  out->gy   = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
  out->gz   = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);
  return 0u;
}

void Mpu6050_Calibrate(uint16_t samples)
{
  int16_t gx, gy, gz;
  int32_t sx = 0, sy = 0, sz = 0;
  uint16_t i;
  uint16_t n = 0u;

  if (samples == 0u)
  {
    return;
  }

  for (i = 0u; i < samples; i++)
  {
    if (Mpu6050_ReadGyro(&gx, &gy, &gz) == 0u)
    {
      sx += gx;
      sy += gy;
      sz += gz;
      n++;
    }
    HAL_Delay(1u);
  }

  if (n != 0u)
  {
    g_gyro_bias[0] = sx / (int32_t)n;
    g_gyro_bias[1] = sy / (int32_t)n;
    g_gyro_bias[2] = sz / (int32_t)n;
  }
}
