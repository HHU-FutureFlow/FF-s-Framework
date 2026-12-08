/**
 ******************************************************************************
 * @file    yaw_auto_lqr_eso_controller.h
 * @school  南京理工大学（NJUST）
 * @author  戴子轩
 * @email   daizeming24@gmail.com
 * @date    2026/5/16
 * @brief   Standalone yaw auto-aim LQR-ESO controller matching the math summary.
 *
 * This pair is a documentation companion for yaw-auto-lqreso-math-summary.docx.
 * It keeps only the continuous-time reference tracking, feedforward, LQR,
 * third-order ESO, disturbance compensation, torque limit, and slew limit chain.
 ******************************************************************************
 */

#ifndef YAW_AUTO_LQR_ESO_CONTROLLER_H
#define YAW_AUTO_LQR_ESO_CONTROLLER_H

#include <stdint.h>
#include "actuator_delay.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Offline-testable, finite voltage excitation. All times are board-local. */
float YawIdentificationVoltage(uint32_t elapsed_us, float amplitude_code);

typedef struct
{
    float input_acceleration_rad_s2;
    float b_damping_per_s;
    float k_theta;
    float k_omega;
    float k_i;
    float theta_integral_limit_rad_s;
    float tau_i_limit_drive;
    uint8_t cond_integral_enable;
    float tau_coulomb_drive;
    float tau_coulomb_positive_drive;
    float tau_coulomb_negative_drive;
    float tau_static_positive_drive;
    float tau_static_negative_drive;
    float stribeck_velocity_rad_s;
    float friction_intent_gain;
    float coulomb_smooth_rad_s;
    float eso_bandwidth_rad_s;
    float eso_comp_gain;
    float eso_comp_limit_drive;
    float eso_omega_gate_rad_s;
    float eso_alpha_gate_rad_s2;
    float theta_deadband_rad;
    float torque_soft_limit_drive;
    float torque_min_drive;
    float torque_max_drive;
    float torque_slew_rate_drive_s;
    uint8_t eso_enable;
    uint8_t eso_comp_enable;
    uint8_t torque_slew_enable;
    float actuator_delay_s;
    uint8_t encoder_feedback_mode;
    float rpm_relative_delay_s;
    uint8_t alpha_ff_mode; /* 0 direct, 1 off, 2 first-order low-pass */
    float alpha_ff_time_constant_s;
} YawAutoLqrEsoConfig_t;

typedef struct
{
    float theta_rad;
    float omega_rad_s;
} YawAutoLqrEsoState_t;

typedef struct
{
    float theta_rad;
    float omega_rad_s;
    float alpha_rad_s2;
} YawAutoLqrEsoReference_t;

typedef struct
{
    float theta_rad;
    float omega_rad_s;
    uint8_t feedback_ok;
    uint32_t generation;
    float position_age_s;
    /* Position and velocity are one timestamped physical-state sample.
     * Replay accepted motor commands from that epoch instead of estimating
     * its acceleration by differentiating gyro velocity. */
    uint8_t timed_state_feedback;
    /* Actual base motion accumulated after the timestamped gimbal-IMU sample.
     * It corrects only the short replay interval; every new IMU sample anchors
     * the absolute barrel state again. */
    float external_theta_delta_rad;
    float external_omega_delta_rad_s;
} YawAutoLqrEsoFeedback_t;

typedef struct
{
    float z1;
    float z2;
    float z3;
    float b0;
    float w0;
    float beta1;
    float beta2;
    float beta3;
} YawAutoLqrEsoObserver_t;

typedef struct
{
    YawAutoLqrEsoObserver_t eso;
    float theta_integral_rad_s;
    float tau_cmd_last_drive;
    uint8_t feedback_ready;
    ActuatorHistory input_history;
    uint32_t encoder_generation;
    double encoder_epoch_s;
    uint8_t encoder_mode;
    uint8_t timed_state_mode;
    uint8_t pending_input;
    float previous_drive;
    float alpha_ff_state_rad_s2;
    uint8_t alpha_ff_previous_mode;
    float external_theta_applied_rad;
    float external_omega_applied_rad_s;
} YawAutoLqrEso_t;

typedef struct
{
    float a[2][2];
    float b[2][2];   /* inputs: normalized voltage, disturbance acceleration */
    float c[2];
} YawAutoLqrEsoStateSpace_t;

typedef struct
{
    float theta_ref_rad;
    float omega_ref_rad_s;
    float alpha_ref_rad_s2;
    float e_theta_rad;
    float e_omega_rad_s;
    float tau_ff_alpha_drive;
    float tau_ff_viscous_drive;
    float tau_ff_coulomb_drive;
    float tau_ff_drive;
    float tau_i_drive;
    float tau_lqr_drive;
    float tau_eso_unclamped_drive;
    float tau_eso_raw_drive;
    float tau_eso_active_drive;
    float tau_pre_limit_drive;
    float tau_cmd_before_slew_drive;
    float tau_cmd_drive;
    uint8_t eso_comp_active;
    uint8_t soft_limit_active;
    uint8_t hard_limit_active;
    uint8_t slew_limit_active;
    uint8_t integral_frozen;
    float predicted_theta_rad;
    float predicted_omega_rad_s;
    float feedback_theta_used_rad;
    float feedback_omega_used_rad_s;
    float alpha_ff_used_rad_s2;
} YawAutoLqrEsoOutput_t;

void YawAutoLqrEso_Init(YawAutoLqrEso_t *ctrl);
void YawAutoLqrEso_Reset(YawAutoLqrEso_t *ctrl, float theta_rad, float omega_rad_s);
/* Called after the nonblocking motor enqueue. This is local enqueue status,
 * not an ACK from the motor and not proof of physical execution. */
void YawAutoLqrEso_CommitEnqueue(YawAutoLqrEso_t *ctrl,
    const YawAutoLqrEsoConfig_t *cfg,const YawAutoLqrEsoOutput_t *output,
    uint8_t accepted,float actual_drive);
uint8_t YawAutoLqrEso_GetStateSpace(const YawAutoLqrEsoConfig_t *cfg,
                                    YawAutoLqrEsoStateSpace_t *model);
void YawAutoLqrEso_Calc(YawAutoLqrEso_t *ctrl,
                        const YawAutoLqrEsoConfig_t *cfg,
                        const YawAutoLqrEsoFeedback_t *feedback,
                        const YawAutoLqrEsoReference_t *ref,
                        float dt_s,
                        YawAutoLqrEsoOutput_t *output);

#ifdef __cplusplus
}
#endif

#endif
