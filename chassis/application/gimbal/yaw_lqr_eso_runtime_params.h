/**
 * @file    yaw_lqr_eso_runtime_params.h
 * @brief   Yaw 轴 LQR+ESO 运行时在线调参接口(volatile 全局变量覆盖层)
 *
 * 设计目标: 保留 yaw_lqr_eso_params.h 宏为"编译期默认值", 新增一组 volatile
 * 全局变量承载运行时参数。上电/复位时变量被初始化为宏默认值, 之后每个控制
 * 周期由 YawLqrEsoParams_BuildConfig() 从 volatile 变量实时组装 Config 传给
 * 算法 Calc, 宏不再参与运行期计算。
 *
 * 在线调参方式: VarScope / EmberProbe 按符号名读写下方 volatile 变量即可
 * 免重编译实时生效; 修改 J 或 ESO 带宽后, 算法 Calc 内部基于当前 Config 的
 * input_acceleration_rad_s2 / eso_bandwidth_rad_s 每周期重算模型与观测器系数，
 * 故改写在下一控制拍(1kHz, 1ms)即生效。
 *
 * 复位: 调用 YawLqrEsoParams_ResetToDefaults() 可一键恢复宏默认值。
 */
#ifndef YAW_LQR_ESO_RUNTIME_PARAMS_H
#define YAW_LQR_ESO_RUNTIME_PARAMS_H

#include "yaw_lqr_eso_params.h"
#include "yaw_auto_lqr_eso_controller.h"
extern volatile float g_yaw_lqr_param_actuator_delay_s;
extern volatile float g_yaw_lqr_param_alpha_ff_mode;
extern volatile float g_yaw_lqr_param_alpha_ff_time_constant_s;
extern volatile float g_yaw_lqr_param_encoder_feedback_mode;
extern volatile float g_yaw_lqr_param_motor_feedback_delay_s;
/* 仅补偿云台 IMU 样本之后的短时底盘转动；不维护长期航向。 */
extern volatile uint8_t g_yaw_lqr_param_base_motion_comp_enable;

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== volatile 运行时参数变量(供 VarScope/EmberProbe 读写) ====================
 * 命名: g_yaw_lqr_param_<含义>, 初始值 = yaw_lqr_eso_params.h 同名宏默认值。
 * 单位随注释标注, 与宏注释一致。
 */

/* 控制周期 */
extern volatile float g_yaw_lqr_param_ts_s;                  /* 控制周期(s), 默认 YAW_CTRL_TS_S=0.005 */

/* 动力学模型 */
extern volatile float g_yaw_lqr_param_input_acceleration_rad_s2; /* 单位drive产生的角加速度(rad/s^2/drive) */
extern volatile float g_yaw_lqr_param_b_damping_per_s;             /* 模型速度衰减系数(1/s) */

/* LQR 反馈增益 */
extern volatile float g_yaw_lqr_param_k_theta;               /* 角度误差增益, 默认 8.0 */
extern volatile float g_yaw_lqr_param_k_omega;               /* 角速度误差增益, 默认 2.0 */
extern volatile float g_yaw_lqr_param_k_i;                   /* 角度积分增益, 默认 0.5 */
extern volatile float g_yaw_lqr_param_integral_limit_rad_s;  /* 积分限幅(rad·s), 默认 0.3 */
extern volatile float g_yaw_lqr_param_tau_i_limit_drive;        /* 积分项输出限幅(N·m), 默认 0.1 (anti-windup) */
extern volatile uint8_t g_yaw_lqr_param_cond_integral_enable; /* 条件积分使能(0/1), 默认 1 (饱和冻结积分) */

/* 死区 */
extern volatile float g_yaw_lqr_param_theta_deadband_rad;    /* 角度误差死区(rad), 默认 0.003 */

/* 库仑摩擦前馈 */
extern volatile float g_yaw_lqr_param_tau_coulomb_drive;        /* 库仑摩擦补偿幅值(N·m), 默认 0.05 */
extern volatile float g_yaw_lqr_param_tau_coulomb_positive_drive;
extern volatile float g_yaw_lqr_param_tau_coulomb_negative_drive;
extern volatile float g_yaw_lqr_param_tau_static_positive_drive;
extern volatile float g_yaw_lqr_param_tau_static_negative_drive;
extern volatile float g_yaw_lqr_param_stribeck_velocity_rad_s;
extern volatile float g_yaw_lqr_param_friction_intent_gain;
extern volatile float g_yaw_lqr_param_coulomb_smooth_rad_s;  /* tanh 平滑系数(rad/s), 默认 0.5 */

/* ESO 观测器 */
extern volatile uint8_t g_yaw_lqr_param_eso_enable;          /* ESO 使能(0/1), 默认 1 */
extern volatile float   g_yaw_lqr_param_eso_bandwidth_rad_s; /* 观测器带宽 w0(rad/s), 默认 12.0 */
extern volatile uint8_t g_yaw_lqr_param_eso_comp_enable;     /* 扰动补偿叠加使能(0/1), 默认 1 */
extern volatile float   g_yaw_lqr_param_eso_comp_gain;       /* 扰动补偿增益, 默认 0.0 */
extern volatile float   g_yaw_lqr_param_eso_comp_limit_drive;   /* 扰动补偿限幅(N·m), 默认 0.4 */
extern volatile float   g_yaw_lqr_param_eso_omega_gate_rad_s;    /* 速度门限(rad/s), 默认 0.0 */
extern volatile float   g_yaw_lqr_param_eso_alpha_gate_rad_s2;   /* 加速度门限(rad/s^2), 默认 0.0 */


/* 限幅与斜率 */
extern volatile float   g_yaw_lqr_param_torque_soft_limit_drive;   /* 软限幅(N·m), 默认 0.6 */
extern volatile float   g_yaw_lqr_param_torque_min_drive;          /* 硬限幅下界(N·m), 默认 -1.2 */
extern volatile float   g_yaw_lqr_param_torque_max_drive;          /* 硬限幅上界(N·m), 默认 1.2 */
extern volatile uint8_t g_yaw_lqr_param_torque_slew_enable;     /* 斜率限制使能(0/1), 默认 1 */
extern volatile float   g_yaw_lqr_param_torque_slew_rate_drive_s;  /* 斜率限制(N·m/s), 默认 20.0 */

/**
 * @brief 将全部 volatile 运行时参数复位为 yaw_lqr_eso_params.h 宏默认值。
 * @note  初始化与调试器一键复位用; 控制周期内无需调用。
 */
void YawLqrEsoParams_ResetToDefaults(void);

/**
 * @brief 从当前 volatile 运行时参数组装算法 Config。
 * @param cfg 输出: 填满 YawAutoLqrEsoConfig_t 全部字段(每控制周期调用)。
 */
void YawLqrEsoParams_BuildConfig(YawAutoLqrEsoConfig_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* YAW_LQR_ESO_RUNTIME_PARAMS_H */
