#ifndef SHOOT_H
#define SHOOT_H

#include <stdint.h>

/**
 * @brief 发射初始化,会被RobotInit()调用
 * 
 */
void ShootInit();

/**
 * @brief 发射任务
 * 
 */
void ShootTask();

/* 1 kHz local-only capture. Called by the motor task; never sends CAN/UART. */
void ShootFastTraceTask(void);

/* Monotonic modulo-65536 count inferred locally from synchronous friction
 * wheel speed dips. It is telemetry only and never gates firing. */
uint16_t ShootEstimatedReleaseCount(void);

#endif // SHOOT_H
