#ifndef SHOOT_H
#define SHOOT_H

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

/* 1 kHz local-only loader capture; no transport or logging in control path. */
void ShootFastTraceTask(void);

#endif // SHOOT_H
