#ifndef EXT_IMU_H
#define EXT_IMU_H

#include "BMI088driver.h"

/**
 * @brief 外部陀螺仪（HiPNUC CH040）接入 USART1
 *
 * 约定：
 *   - 输出单位与 BMI088 驱动一致：陀螺 rad/s，加速度 m/s^2
 *   - 填入 IMU_Data_t 的 Gyro[] / Accel[] / Temperature
 *   - 下游 EKF 无需任何改动
 */
void EXT_IMU_Init(void);

/* 取最新一帧；成功返回 1，还没收到有效帧返回 0（此时 imu 内容保持不变） */
uint8_t EXT_IMU_Get(IMU_Data_t *imu);

/* 调试用：累计收到的字节/帧数/CRC 错误，以及最近的原始字节 */
void EXT_IMU_GetStats(uint32_t *bytes, uint32_t *frames, uint32_t *crc_err);

#endif
