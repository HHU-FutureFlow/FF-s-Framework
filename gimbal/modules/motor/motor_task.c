#include "sp_protocol.h"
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
    GimbalTask();
    DJIMotorControl();
    GimbalMotorCommandCommitted();
    GimbalCommunicationTask(); /* Publish the current sample, not a 5 ms old task snapshot. */
    /* 1 kHz latest-only feedback. USB busy never queues an old pose: the next
     * control tick simply retries with the newest timestamped IMU sample. */
    SPProtocolSend();
    CANCommService(); /* Motor output first; no inter-board waits. */

#if defined(CHASSIS_BOARD) || defined(ONE_BOARD)
#if CHASSIS_USE_N630_VESC
    N630MotorControl();
#else
    PowerControl();
#endif
#endif

    // LKMotorControl();
}
