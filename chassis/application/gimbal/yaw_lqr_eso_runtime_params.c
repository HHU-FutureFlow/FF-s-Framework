/**
 * @file    yaw_lqr_eso_runtime_params.c
 * @brief   Yaw 轴 LQR+ESO 运行时在线调参: volatile 全局变量定义与 Config 组装
 *
 * 变量定义时直接以 yaw_lqr_eso_params.h 宏默认值初始化(编译期常量), 保证
 * 上电即生效; YawLqrEsoParams_ResetToDefaults() 供初始化/调试器一键复位。
 * YawLqrEsoParams_BuildConfig() 每控制周期从 volatile 变量实时组装 Config,
 * 使 VarScope/EmberProbe 改写任何参数在下一拍生效。
 */
#include <stddef.h> /* NULL */
#include "yaw_lqr_eso_runtime_params.h"
volatile float g_yaw_lqr_param_actuator_delay_s = YAW_ACTUATOR_DELAY_S;
volatile float g_yaw_lqr_param_alpha_ff_mode = YAW_ALPHA_FF_MODE;
volatile float g_yaw_lqr_param_alpha_ff_time_constant_s = YAW_ALPHA_FF_TIME_CONSTANT_S;
volatile float g_yaw_lqr_param_encoder_feedback_mode = YAW_ENCODER_FEEDBACK_MODE;
volatile float g_yaw_lqr_param_rpm_relative_delay_s = YAW_RPM_RELATIVE_DELAY_S;
volatile float g_yaw_lqr_param_motor_feedback_delay_s = YAW_MOTOR_FEEDBACK_DELAY_S;
volatile uint8_t g_yaw_lqr_param_base_motion_comp_enable = YAW_BASE_MOTION_COMP_ENABLE;

/* ==================== volatile 运行时参数变量(初始值=宏默认值) ==================== */
volatile float g_yaw_lqr_param_ts_s                = YAW_CTRL_TS_S;
volatile float g_yaw_lqr_param_input_acceleration_rad_s2             = YAW_INPUT_ACCELERATION_RAD_S2;
volatile float g_yaw_lqr_param_b_damping_per_s           = YAW_DAMPING_PER_S;
volatile float g_yaw_lqr_param_k_theta             = YAW_LQR_K_THETA;
volatile float g_yaw_lqr_param_k_omega             = YAW_LQR_K_OMEGA;
volatile float g_yaw_lqr_param_k_i                 = YAW_LQR_KI;
volatile float g_yaw_lqr_param_integral_limit_rad_s = YAW_LQR_INTEGRAL_LIMIT_RAD_S;
volatile float g_yaw_lqr_param_tau_i_limit_drive      = YAW_LQR_TAU_I_LIMIT_DRIVE;
volatile uint8_t g_yaw_lqr_param_cond_integral_enable = YAW_LQR_COND_INTEGRAL_ENABLE;
volatile float g_yaw_lqr_param_theta_deadband_rad  = YAW_LQR_THETA_DEADBAND_RAD;
volatile float g_yaw_lqr_param_tau_coulomb_drive      = YAW_LQR_TAU_COULOMB_DRIVE;
volatile float g_yaw_lqr_param_tau_coulomb_positive_drive = YAW_LQR_TAU_COULOMB_POS_DRIVE;
volatile float g_yaw_lqr_param_tau_coulomb_negative_drive = YAW_LQR_TAU_COULOMB_NEG_DRIVE;
volatile float g_yaw_lqr_param_tau_static_positive_drive = YAW_LQR_TAU_STATIC_POS_DRIVE;
volatile float g_yaw_lqr_param_tau_static_negative_drive = YAW_LQR_TAU_STATIC_NEG_DRIVE;
volatile float g_yaw_lqr_param_stribeck_velocity_rad_s = YAW_LQR_STRIBECK_VEL_RAD_S;
volatile float g_yaw_lqr_param_friction_intent_gain = YAW_LQR_FRICTION_INTENT_GAIN;
volatile float g_yaw_lqr_param_coulomb_smooth_rad_s = YAW_LQR_COULOMB_SMOOTH_RAD_S;
volatile uint8_t g_yaw_lqr_param_eso_enable        = YAW_ESO_ENABLE;
volatile float   g_yaw_lqr_param_eso_bandwidth_rad_s = YAW_ESO_BANDWIDTH_RAD_S;
volatile uint8_t g_yaw_lqr_param_eso_comp_enable   = YAW_ESO_COMP_ENABLE;
volatile float   g_yaw_lqr_param_eso_comp_gain     = YAW_ESO_COMP_GAIN;
volatile float   g_yaw_lqr_param_eso_comp_limit_drive = YAW_ESO_COMP_LIMIT_DRIVE;
volatile float   g_yaw_lqr_param_eso_omega_gate_rad_s  = YAW_ESO_OMEGA_GATE_RAD_S;
volatile float   g_yaw_lqr_param_eso_alpha_gate_rad_s2 = YAW_ESO_ALPHA_GATE_RAD_S2;
volatile float   g_yaw_lqr_param_torque_soft_limit_drive = YAW_TORQUE_SOFT_LIMIT_DRIVE;
volatile float   g_yaw_lqr_param_torque_min_drive        = YAW_TORQUE_MIN_DRIVE;
volatile float   g_yaw_lqr_param_torque_max_drive        = YAW_TORQUE_MAX_DRIVE;
volatile uint8_t g_yaw_lqr_param_torque_slew_enable   = YAW_TORQUE_SLEW_ENABLE;
volatile float   g_yaw_lqr_param_torque_slew_rate_drive_s = YAW_TORQUE_SLEW_RATE_DRIVE_S;

void YawLqrEsoParams_ResetToDefaults(void)
{
    g_yaw_lqr_param_actuator_delay_s = YAW_ACTUATOR_DELAY_S;
    g_yaw_lqr_param_alpha_ff_mode = YAW_ALPHA_FF_MODE;
    g_yaw_lqr_param_alpha_ff_time_constant_s = YAW_ALPHA_FF_TIME_CONSTANT_S;
    g_yaw_lqr_param_encoder_feedback_mode = YAW_ENCODER_FEEDBACK_MODE;
    g_yaw_lqr_param_rpm_relative_delay_s = YAW_RPM_RELATIVE_DELAY_S;
    g_yaw_lqr_param_motor_feedback_delay_s = YAW_MOTOR_FEEDBACK_DELAY_S;
    g_yaw_lqr_param_base_motion_comp_enable = YAW_BASE_MOTION_COMP_ENABLE;
    g_yaw_lqr_param_ts_s                 = YAW_CTRL_TS_S;
    g_yaw_lqr_param_input_acceleration_rad_s2              = YAW_INPUT_ACCELERATION_RAD_S2;
    g_yaw_lqr_param_b_damping_per_s            = YAW_DAMPING_PER_S;
    g_yaw_lqr_param_k_theta              = YAW_LQR_K_THETA;
    g_yaw_lqr_param_k_omega              = YAW_LQR_K_OMEGA;
    g_yaw_lqr_param_k_i                  = YAW_LQR_KI;
    g_yaw_lqr_param_integral_limit_rad_s = YAW_LQR_INTEGRAL_LIMIT_RAD_S;
    g_yaw_lqr_param_tau_i_limit_drive       = YAW_LQR_TAU_I_LIMIT_DRIVE;
    g_yaw_lqr_param_cond_integral_enable = YAW_LQR_COND_INTEGRAL_ENABLE;
    g_yaw_lqr_param_theta_deadband_rad   = YAW_LQR_THETA_DEADBAND_RAD;
    g_yaw_lqr_param_tau_coulomb_drive       = YAW_LQR_TAU_COULOMB_DRIVE;
    g_yaw_lqr_param_tau_coulomb_positive_drive = YAW_LQR_TAU_COULOMB_POS_DRIVE;
    g_yaw_lqr_param_tau_coulomb_negative_drive = YAW_LQR_TAU_COULOMB_NEG_DRIVE;
    g_yaw_lqr_param_tau_static_positive_drive = YAW_LQR_TAU_STATIC_POS_DRIVE;
    g_yaw_lqr_param_tau_static_negative_drive = YAW_LQR_TAU_STATIC_NEG_DRIVE;
    g_yaw_lqr_param_stribeck_velocity_rad_s = YAW_LQR_STRIBECK_VEL_RAD_S;
    g_yaw_lqr_param_friction_intent_gain = YAW_LQR_FRICTION_INTENT_GAIN;
    g_yaw_lqr_param_coulomb_smooth_rad_s = YAW_LQR_COULOMB_SMOOTH_RAD_S;
    g_yaw_lqr_param_eso_enable           = YAW_ESO_ENABLE;
    g_yaw_lqr_param_eso_bandwidth_rad_s  = YAW_ESO_BANDWIDTH_RAD_S;
    g_yaw_lqr_param_eso_comp_enable      = YAW_ESO_COMP_ENABLE;
    g_yaw_lqr_param_eso_comp_gain        = YAW_ESO_COMP_GAIN;
    g_yaw_lqr_param_eso_comp_limit_drive    = YAW_ESO_COMP_LIMIT_DRIVE;
    g_yaw_lqr_param_eso_omega_gate_rad_s = YAW_ESO_OMEGA_GATE_RAD_S;
    g_yaw_lqr_param_eso_alpha_gate_rad_s2 = YAW_ESO_ALPHA_GATE_RAD_S2;
    g_yaw_lqr_param_torque_soft_limit_drive = YAW_TORQUE_SOFT_LIMIT_DRIVE;
    g_yaw_lqr_param_torque_min_drive        = YAW_TORQUE_MIN_DRIVE;
    g_yaw_lqr_param_torque_max_drive        = YAW_TORQUE_MAX_DRIVE;
    g_yaw_lqr_param_torque_slew_enable   = YAW_TORQUE_SLEW_ENABLE;
    g_yaw_lqr_param_torque_slew_rate_drive_s = YAW_TORQUE_SLEW_RATE_DRIVE_S;
}

void YawLqrEsoParams_BuildConfig(YawAutoLqrEsoConfig_t *cfg)
{
    if (cfg == NULL)
        return;

    cfg->input_acceleration_rad_s2                    = g_yaw_lqr_param_input_acceleration_rad_s2;
    cfg->actuator_delay_s           = g_yaw_lqr_param_actuator_delay_s;
    cfg->alpha_ff_mode=(uint8_t)g_yaw_lqr_param_alpha_ff_mode;
    cfg->alpha_ff_time_constant_s=g_yaw_lqr_param_alpha_ff_time_constant_s;
    cfg->encoder_feedback_mode=g_yaw_lqr_param_eso_enable?
        (g_yaw_lqr_param_encoder_feedback_mode>1.5f?2U:(g_yaw_lqr_param_encoder_feedback_mode>.5f)):0U;
    cfg->rpm_relative_delay_s=g_yaw_lqr_param_rpm_relative_delay_s;
    cfg->b_damping_per_s                  = g_yaw_lqr_param_b_damping_per_s;
    cfg->k_theta                    = g_yaw_lqr_param_k_theta;
    cfg->k_omega                    = g_yaw_lqr_param_k_omega;
    cfg->k_i                        = g_yaw_lqr_param_k_i;
    cfg->theta_integral_limit_rad_s = g_yaw_lqr_param_integral_limit_rad_s;
    cfg->tau_i_limit_drive             = g_yaw_lqr_param_tau_i_limit_drive;
    cfg->cond_integral_enable       = g_yaw_lqr_param_cond_integral_enable;
    cfg->theta_deadband_rad         = g_yaw_lqr_param_theta_deadband_rad;
    cfg->tau_coulomb_drive             = g_yaw_lqr_param_tau_coulomb_drive;
    cfg->tau_coulomb_positive_drive    = g_yaw_lqr_param_tau_coulomb_positive_drive;
    cfg->tau_coulomb_negative_drive    = g_yaw_lqr_param_tau_coulomb_negative_drive;
    cfg->tau_static_positive_drive     = g_yaw_lqr_param_tau_static_positive_drive;
    cfg->tau_static_negative_drive     = g_yaw_lqr_param_tau_static_negative_drive;
    cfg->stribeck_velocity_rad_s    = g_yaw_lqr_param_stribeck_velocity_rad_s;
    cfg->friction_intent_gain       = g_yaw_lqr_param_friction_intent_gain;
    cfg->coulomb_smooth_rad_s       = g_yaw_lqr_param_coulomb_smooth_rad_s;
    cfg->eso_enable                 = g_yaw_lqr_param_eso_enable;
    cfg->eso_bandwidth_rad_s        = g_yaw_lqr_param_eso_bandwidth_rad_s;
    cfg->eso_comp_enable            = g_yaw_lqr_param_eso_comp_enable;
    cfg->eso_comp_gain              = g_yaw_lqr_param_eso_comp_gain;
    cfg->eso_comp_limit_drive          = g_yaw_lqr_param_eso_comp_limit_drive;
    cfg->eso_omega_gate_rad_s       = g_yaw_lqr_param_eso_omega_gate_rad_s;
    cfg->eso_alpha_gate_rad_s2      = g_yaw_lqr_param_eso_alpha_gate_rad_s2;
    cfg->torque_soft_limit_drive       = g_yaw_lqr_param_torque_soft_limit_drive;
    cfg->torque_min_drive              = g_yaw_lqr_param_torque_min_drive;
    cfg->torque_max_drive              = g_yaw_lqr_param_torque_max_drive;
    cfg->torque_slew_enable         = g_yaw_lqr_param_torque_slew_enable;
    cfg->torque_slew_rate_drive_s      = g_yaw_lqr_param_torque_slew_rate_drive_s;
}
