#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H


/**
 * @brief 机器人核心控制任务初始化,会被RobotInit()调用
 * 
 */
void RobotCMDInit();

/**
 * @brief 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率)
 * 
 */
void RobotCMDTask();

/* Latest chassis wheel observation, in the gimbal board's DWT clock. */
#ifdef GIMBAL_BOARD
#include "gimbal_link.h"
#include <stdint.h>
uint32_t RobotCMDChassisWheel(ChassisWheelPacket *wheel, uint32_t *sample_us);
#endif

#endif // !ROBOT_CMD_H
