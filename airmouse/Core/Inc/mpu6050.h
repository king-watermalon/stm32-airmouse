/**
  ******************************************************************************
  * @file    mpu6050.h
  * @brief   MPU6050 六轴（三轴陀螺 + 三轴加速度）驱动，走软 I2C
  ******************************************************************************
  * 接线（见 board.h）：PB10 = SCL，PB11 = SDA，AD0 接地 → 7 位地址 0x68。
  *
  * 本驱动只做"读到干净数据"这一件事：
  *   - 上电复位 → 唤醒 → 1kHz 采样 / DLPF 44Hz → 输出 100Hz
  *   - 陀螺量程 ±500 dps（65.5 LSB/dps），加速度 ±4g（8192 LSB/g）
  *   - 静止零偏标定：飞鼠必须在标定期间保持不动（约 0.3s）
  *
  * 姿态解算（融合加速度求 pitch/roll）不在本文件里 —— 飞鼠只需要角速度，
  * 加速度目前只用于"是否静止"的判断和以后的倾斜补偿。
  ******************************************************************************
  */

#ifndef __MPU6050_H
#define __MPU6050_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 寄存器地址（只列本驱动用到的） */
#define MPU_REG_SMPLRT_DIV     0x19u
#define MPU_REG_CONFIG         0x1Au
#define MPU_REG_GYRO_CONFIG    0x1Bu
#define MPU_REG_ACCEL_CONFIG   0x1Cu
#define MPU_REG_ACCEL_XOUT_H   0x3Bu   /* 0x3B..0x48 连续 14 字节 */
#define MPU_REG_PWR_MGMT_1     0x6Bu
#define MPU_REG_WHO_AM_I       0x75u

/* WHO_AM_I 的可接受值：正牌 6050 是 0x68，兼容片常见 0x70/0x71/0x72/0x73/0x98 */
#define MPU_WHO_6050           0x68u

typedef struct
{
  int16_t ax, ay, az;   /* 原始值，±4g 时 8192 LSB/g */
  int16_t gx, gy, gz;   /* 原始值，±500dps 时 65.5 LSB/(deg/s) */
  int16_t temp;         /* 温度，摄氏度 = temp/340 + 36.53 */
} Imu6Axis;

/* 陀螺仪量程对应的换算常数，main.c 用它把原始值转成 deg/s */
#define IMU_GYRO_LSB_PER_DPS   65.5f
#define IMU_ACC_LSB_PER_G      8192.0f

/**
  * @brief 初始化：探测 → 复位 → 配置量程与速率 → 标定零偏
  * @retval 0 = 成功；1 = I2C 无应答；2 = WHO_AM_I 不认识
  * @note  内部会忙等约 400ms（复位 100ms + 标定），只能在 main 初始化阶段调。
  */
uint8_t Mpu6050_Init(void);

/** 读一次 14 字节（加速度 6 + 温度 2 + 陀螺 6） */
uint8_t Mpu6050_Read(Imu6Axis *out);

/** 只读 6 字节陀螺原始值（比整帧快，飞鼠主循环用这个） */
uint8_t Mpu6050_ReadGyro(int16_t *gx, int16_t *gy, int16_t *gz);

/** 读 WHO_AM_I；0 = I2C 没通 */
uint8_t Mpu6050_WhoAmI(void);

/**
  * @brief 静止零偏标定（求平均）
  * @param samples 采样次数，100~500 之间比较合适
  * @note  标定期间不要动板子；结果写进 g_gyro_bias[]。
  */
void Mpu6050_Calibrate(uint16_t samples);

/* ---- SWD 诊断变量（地址见 build/airmouse.map） ---- */
extern volatile uint8_t  g_imu_ok;      /* 1 = 探测通过 */
extern volatile uint8_t  g_imu_who;     /* WHO_AM_I 读回值 */
extern volatile uint16_t g_imu_err;     /* I2C 失败次数，1 秒不涨就是通的 */
extern volatile int32_t  g_gyro_bias[3];/* 零偏：gx/gy/gz 的原始值平均 */

#ifdef __cplusplus
}
#endif

#endif /* __MPU6050_H */
