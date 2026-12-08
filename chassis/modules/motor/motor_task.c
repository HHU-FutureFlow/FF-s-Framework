#include "motor_task.h"
#include "can_comm.h"
#include "gimbal.h"
#include "robot_def.h"
#include "LK9025.h"
#include "HT04.h"
#include "dji_motor.h"
#include "n630.h"
#include "step_motor.h"
#include "servo_motor.h"
#include "power_control.h"

void MotorControlTask()
{
    GimbalTask(); /* Calculate PVA/LQR/ESO immediately before motor CAN output. */
    DJIMotorControl();
    GimbalMotorCommandCommitted();
    GimbalCommunicationTask(); /* Publish the current sample, not a 5 ms old task snapshot. */
    CANCommService(); /* Motor output first; no inter-board waits. */

#if CHASSIS_USE_N630_VESC
    N630MotorControl();
#else
    PowerControl();
#endif

    // LKMotorControl();
}
