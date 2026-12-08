#ifndef GIMBAL_H
#define GIMBAL_H
#include <stdint.h>

/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();

/**
 * @brief 云台任务
 * 
 */
void GimbalTask();
void GimbalCommunicationTask(void);
void GimbalMotorCommandCommitted(void);
int GimbalGetJointPose(float *yaw_rad,float *pitch_rad);

/**
 * @brief 仅用于台架调试的 pitch LQI 主参数更新。
 *
 * 生产 SP 协议不使用此接口；仅供显式台架调试调用。
 */
void PitchLqiSetPrimaryParams(float k_theta,
                              float k_omega,
                              float k_i,
                              float k_alpha,
                              float output_limit,
                              float integral_limit);

void PitchLqiSetFeedforwardParams(float gravity_sin,
                                  float gravity_cos,
                                  float gravity_bias,
                                  float friction_up,
                                  float friction_down,
                                  float direction_blend);

void PitchLqiSetLowSpeedParams(float static_friction_up,
                               float static_friction_down,
                               float stribeck_velocity,
                               float friction_intent_gain,
                               float integral_output_limit,
                               float output_slew);

void PitchLqiSetLoadMap01(float theta0, float up0, float down0,
                          float theta1, float up1, float down1);
void PitchLqiSetLoadMap2(float theta2, float up2, float down2,
                         float count, float reserved0, float reserved1);

/* World yaw CCW and pitch up, matching the current upper-computer reader.
 * q retains the camera-calibrated IMU sensor axes, expressed in the shared W. */
int GimbalGetWorldFeedback(float q[4],float *yaw,float *yaw_vel,float *pitch,float *pitch_vel,
                           uint32_t *sample_time_us);
/* Upload only: 0=no pose, 1=shared-W pose, 2=local INS capture pose.
 * Return value 2 never authorizes control or completes shared-W alignment. */
int GimbalGetUploadFeedback(float q[4],float *yaw,float *yaw_vel,float *pitch,float *pitch_vel,
                            uint32_t *sample_time_us);
/* Current world-PVA tracking error, evaluated from the exact reference the
 * 1 kHz controller consumes and the same-epoch IMU-derived actual direction.
 * Generation identifies the SP frame which produced the reference. */
int GimbalGetWorldAimError(uint32_t *generation,float *yaw_error,float *pitch_error);
#endif // GIMBAL_H
