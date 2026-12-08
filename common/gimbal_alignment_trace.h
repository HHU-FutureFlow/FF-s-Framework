#ifndef GIMBAL_ALIGNMENT_TRACE_H
#define GIMBAL_ALIGNMENT_TRACE_H
#include "gimbal_local_control.h"

/* Optional bench evidence, not consumed by either controller. 256 x 100 B,
 * one row per received base pose (~5.12 s), frozen when full; no CAN traffic. */
#define GIMBAL_ALIGNMENT_CAPACITY 256U
typedef struct {
    uint32_t sequence,time_us,epoch_us,first_rx_us,complete_rx_us;
    uint32_t imu_sample_us,pitch_rx_us,flags;
    float base_rotation_vector[3],yaw_rad,pitch_rad;
    float imu_q[4],alignment_before[4],alignment_after[4];
} GimbalAlignmentSample;
_Static_assert(sizeof(GimbalAlignmentSample)==100,"Alignment trace ABI");

static inline void GimbalAlignmentSampleBuild(GimbalAlignmentSample *s,
        uint32_t sequence,uint32_t now,uint32_t epoch,uint32_t first,uint32_t complete,
        uint32_t imu_us,uint32_t pitch_us,uint32_t flags,GimbalPosePacket pose,
        GimbalPoseSample history,GQuat before,GQuat after) {
    *s=(GimbalAlignmentSample){.sequence=sequence,.time_us=now,.epoch_us=epoch,
        .first_rx_us=first,.complete_rx_us=complete,.imu_sample_us=imu_us,
        .pitch_rx_us=pitch_us,.flags=flags,
        .base_rotation_vector={pose.chassis_rotation_vector[0],pose.chassis_rotation_vector[1],pose.chassis_rotation_vector[2]},
        .yaw_rad=GimbalEncoderAngle(pose.yaw_encoder,GIMBAL_YAW_ZERO,GIMBAL_YAW_SIGN,
            GIMBAL_YAW_MOTOR_TO_JOINT_RATIO),
        .pitch_rad=history.pitch,
        .imu_q={history.imu.w,history.imu.x,history.imu.y,history.imu.z},
        .alignment_before={before.w,before.x,before.y,before.z},
        .alignment_after={after.w,after.x,after.y,after.z}};
}
#endif
