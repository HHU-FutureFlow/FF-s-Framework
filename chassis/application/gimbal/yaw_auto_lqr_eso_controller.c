/**
 ******************************************************************************
 * @file    yaw_auto_lqr_eso_controller.c
 * @school  南京理工大学（NJUST）
 * @author  戴子轩
 * @email   daizeming24@gmail.com
 * @date    2026/5/16
 * @brief   Standalone yaw auto-aim LQR-ESO controller matching the math summary.
 ******************************************************************************
 */

#include "yaw_auto_lqr_eso_controller.h"

#include <math.h>
#include <string.h>
#include "timed_encoder_eso.h"

#define YAW_AUTO_LQR_ESO_MIN_GAIN       (1.0e-6f)
#define YAW_AUTO_LQR_ESO_MIN_DT_S    (1.0e-5f)
#define YAW_AUTO_LQR_ESO_MAX_DT_S    (0.05f)
#define YAW_AUTO_LQR_ESO_DEFAULT_DT_S (0.001f)

float YawIdentificationVoltage(uint32_t elapsed_us, float amplitude_code)
{
    /* Moving-load identification: establish motion in one direction before
     * applying equal positive/negative perturbations around that bias.  This
     * separates static breakaway from command-to-motion phase without ever
     * asking the normal controller to track this diagnostic waveform. */
    const float bias = .5f * amplitude_code;
    const float perturbation = .25f * amplitude_code;
    if (elapsed_us >= 50000U && elapsed_us < 150000U) return bias;
    if (elapsed_us >= 150000U && elapsed_us < 180000U) return bias + perturbation;
    if (elapsed_us >= 180000U && elapsed_us < 280000U) return bias;
    if (elapsed_us >= 280000U && elapsed_us < 310000U) return bias - perturbation;
    if (elapsed_us >= 310000U && elapsed_us < 410000U) return bias;
    return 0.0f;
}

static float YawAutoAbs(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static float YawAutoClamp(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static float YawAutoClampAbs(float value, float limit)
{
    if (limit <= 0.0f) {
        return value;
    }
    return YawAutoClamp(value, -limit, limit);
}

static float YawAutoDeadband(float value, float deadband)
{
    const float abs_value = YawAutoAbs(value);

    if (deadband <= 0.0f) {
        return value;
    }
    if (abs_value <= deadband) {
        return 0.0f;
    }
    return (value > 0.0f) ? (value - deadband) : (value + deadband);
}

static float YawAutoSanitizeDt(float dt_s)
{
    if (dt_s < YAW_AUTO_LQR_ESO_MIN_DT_S || dt_s > YAW_AUTO_LQR_ESO_MAX_DT_S) {
        return YAW_AUTO_LQR_ESO_DEFAULT_DT_S;
    }
    return dt_s;
}

static uint8_t YawAutoGatePass(float value, float limit)
{
    if (limit <= 0.0f) {
        return 1U;
    }
    return (YawAutoAbs(value) <= limit) ? 1U : 0U;
}

static void YawAutoUpdateEsoGains(YawAutoLqrEso_t *ctrl,
                                  const YawAutoLqrEsoConfig_t *cfg)
{
    float w0;

    if (ctrl == NULL || cfg == NULL || cfg->input_acceleration_rad_s2 <= YAW_AUTO_LQR_ESO_MIN_GAIN ||
        cfg->eso_enable == 0U) {
        if (ctrl != NULL) {
            ctrl->eso.b0 = 0.0f;
            ctrl->eso.w0 = 0.0f;
            ctrl->eso.beta1 = 0.0f;
            ctrl->eso.beta2 = 0.0f;
            ctrl->eso.beta3 = 0.0f;
        }
        return;
    }

    w0 = (cfg->eso_bandwidth_rad_s > 0.0f) ? cfg->eso_bandwidth_rad_s : 0.0f;
    ctrl->eso.b0 = cfg->input_acceleration_rad_s2;
    ctrl->eso.w0 = w0;
    ctrl->eso.beta1 = 3.0f * w0;
    ctrl->eso.beta2 = 3.0f * w0 * w0;
    ctrl->eso.beta3 = w0 * w0 * w0;
}

static void YawAutoUpdateEso(YawAutoLqrEso_t *ctrl,
                             const YawAutoLqrEsoConfig_t *cfg,
                             float theta_meas_rad,
                             float u_drive,
                             float dt_s)
{
    float e;
    float z1_dot;
    float z2_dot;
    float z3_dot;
    float damping;

    if (ctrl == NULL || cfg == NULL || cfg->eso_enable == 0U ||
        cfg->input_acceleration_rad_s2 <= YAW_AUTO_LQR_ESO_MIN_GAIN || ctrl->eso.w0 <= 0.0f) {
        return;
    }

    damping = cfg->b_damping_per_s;
    e = theta_meas_rad - ctrl->eso.z1;
    z1_dot = ctrl->eso.z2 + ctrl->eso.beta1 * e;
    z2_dot = -damping * ctrl->eso.z2 + ctrl->eso.b0 * u_drive +
             ctrl->eso.z3 + ctrl->eso.beta2 * e;
    z3_dot = ctrl->eso.beta3 * e;

    ctrl->eso.z1 += dt_s * z1_dot;
    ctrl->eso.z2 += dt_s * z2_dot;
    ctrl->eso.z3 += dt_s * z3_dot;
}

static float YawAutoFrictionComp(const YawAutoLqrEsoConfig_t *cfg,
                                 float omega_ref_rad_s,
                                 float omega_feedback_rad_s,
                                 float e_theta_rad)
{
    float kinetic;
    float static_friction;
    float magnitude;
    float transition;
    float motion_intent;

    if (cfg == NULL || cfg->coulomb_smooth_rad_s <= 1.0e-6f ||
        cfg->tau_coulomb_drive == 0.0f) {
        return 0.0f;
    }
    motion_intent = omega_ref_rad_s - cfg->friction_intent_gain * e_theta_rad;
    kinetic = (motion_intent >= 0.0f) ? cfg->tau_coulomb_positive_drive
                                      : cfg->tau_coulomb_negative_drive;
    static_friction = (motion_intent >= 0.0f) ? cfg->tau_static_positive_drive
                                              : cfg->tau_static_negative_drive;
    if (kinetic <= 0.0f) {
        kinetic = cfg->tau_coulomb_drive;
    }
    if (static_friction < kinetic) {
        static_friction = kinetic;
    }
    transition = 0.0f;
    if (cfg->stribeck_velocity_rad_s > 1.0e-6f) {
        const float ratio = omega_feedback_rad_s / cfg->stribeck_velocity_rad_s;
        transition = expf(-(ratio * ratio));
    }
    magnitude = kinetic + (static_friction - kinetic) * transition;
    return magnitude * tanhf(motion_intent / cfg->coulomb_smooth_rad_s);
}

static float YawAutoCalcEsoComp(const YawAutoLqrEso_t *ctrl,
                                const YawAutoLqrEsoConfig_t *cfg)
{
    float tau_eso;

    if (ctrl == NULL || cfg == NULL || cfg->eso_enable == 0U ||
        ctrl->eso.b0 <= 1.0e-6f || cfg->eso_comp_gain == 0.0f) {
        return 0.0f;
    }

    tau_eso = -cfg->eso_comp_gain * ctrl->eso.z3 / ctrl->eso.b0;
    return tau_eso;
}

void YawAutoLqrEso_Init(YawAutoLqrEso_t *ctrl)
{
    if (ctrl == NULL) {
        return;
    }

    memset(ctrl, 0, sizeof(*ctrl));
}

void YawAutoLqrEso_Reset(YawAutoLqrEso_t *ctrl, float theta_rad, float omega_rad_s)
{
    if (ctrl == NULL) {
        return;
    }

    ctrl->eso.z1 = theta_rad;
    ctrl->eso.z2 = omega_rad_s;
    ctrl->eso.z3 = 0.0f;
    ctrl->theta_integral_rad_s = 0.0f;
    ctrl->tau_cmd_last_drive = 0.0f;
    ctrl->feedback_ready = 0U;
    memset(&ctrl->input_history, 0, sizeof(ctrl->input_history));
    ctrl->encoder_generation=0;
    ctrl->encoder_epoch_s=0;
    ctrl->timed_state_mode=0;
    ctrl->pending_input=0;
    ctrl->alpha_ff_state_rad_s2=0;
    ctrl->alpha_ff_previous_mode=0;
    /* Reset must also discard any cumulative external-motion increment tied
     * to the old absolute feedback anchor.  Otherwise a recovery/reset can
     * subtract a stale base-motion delta on the first valid sample. */
    ctrl->external_theta_applied_rad=0.0f;
    ctrl->external_omega_applied_rad_s=0.0f;
}

uint8_t YawAutoLqrEso_GetStateSpace(const YawAutoLqrEsoConfig_t *cfg,
                                    YawAutoLqrEsoStateSpace_t *model)
{
    float input_gain;

    if (cfg == NULL || model == NULL || cfg->input_acceleration_rad_s2 <= YAW_AUTO_LQR_ESO_MIN_GAIN) {
        return 0U;
    }

    memset(model, 0, sizeof(*model));
    input_gain = cfg->input_acceleration_rad_s2;

    model->a[0][0] = 0.0f;
    model->a[0][1] = 1.0f;
    model->a[1][0] = 0.0f;
    model->a[1][1] = -cfg->b_damping_per_s;

    model->b[0][0] = 0.0f;
    model->b[0][1] = 0.0f;
    model->b[1][0] = input_gain;
    model->b[1][1] = 1.0f; /* disturbance is acceleration, rad/s^2 */

    model->c[0] = 1.0f;
    model->c[1] = 0.0f;
    return 1U;
}

void YawAutoLqrEso_Calc(YawAutoLqrEso_t *ctrl,
                        const YawAutoLqrEsoConfig_t *cfg,
                        const YawAutoLqrEsoFeedback_t *feedback,
                        const YawAutoLqrEsoReference_t *ref,
                        float dt_s,
                        YawAutoLqrEsoOutput_t *output)
{
    YawAutoLqrEsoOutput_t out;
    float e_theta;
    float e_omega;
    float tau_without_bias;
    float tau_cmd;
    float tau_without_i_drive;
    uint8_t integral_frozen;

    memset(&out, 0, sizeof(out));
    if (ctrl == NULL || cfg == NULL || feedback == NULL || ref == NULL) {
        if (output != NULL) {
            *output = out;
        }
        return;
    }
    ctrl->pending_input=0;

    dt_s = YawAutoSanitizeDt(dt_s);
    YawAutoUpdateEsoGains(ctrl, cfg);
    if(ctrl->encoder_mode!=cfg->encoder_feedback_mode ||
       ctrl->timed_state_mode!=feedback->timed_state_feedback) {
        YawAutoLqrEso_Reset(ctrl,feedback->theta_rad,feedback->omega_rad_s);
        ctrl->encoder_mode=cfg->encoder_feedback_mode;
        ctrl->timed_state_mode=feedback->timed_state_feedback;
        ctrl->external_theta_applied_rad=0.0f;
        ctrl->external_omega_applied_rad_s=0.0f;
    }

    if (feedback->feedback_ok == 0U || cfg->input_acceleration_rad_s2 <= 0.0f) {
        YawAutoLqrEso_Reset(ctrl, feedback->theta_rad, feedback->omega_rad_s);
        if (output != NULL) {
            *output = out;
        }
        return;
    }

    if (ctrl->feedback_ready == 0U) {
        ctrl->feedback_ready = 1U;
        ctrl->eso.z1 = feedback->theta_rad;
        ctrl->eso.z2 = feedback->omega_rad_s;
        ctrl->eso.z3 = 0.0f;
        if(feedback->timed_state_feedback) {
            float state[3]={ctrl->eso.z1,ctrl->eso.z2,ctrl->eso.z3};
            const float age=YawAutoClamp(feedback->position_age_s,0.0f,.030f);
            TimedEsoMove(state,&ctrl->input_history,-age,0.0,
                         YawAutoClamp(cfg->actuator_delay_s,0.0f,.030f),
                         cfg->b_damping_per_s);
            state[0]+=feedback->external_theta_delta_rad;
            state[1]+=feedback->external_omega_delta_rad_s;
            ctrl->eso.z1=state[0];ctrl->eso.z2=state[1];ctrl->eso.z3=state[2];
            ctrl->external_theta_applied_rad=feedback->external_theta_delta_rad;
            ctrl->external_omega_applied_rad_s=feedback->external_omega_delta_rad_s;
            ctrl->encoder_generation=feedback->generation;
            ctrl->encoder_epoch_s=-age;
        } else if(cfg->encoder_feedback_mode) {
            ctrl->eso.z1+=feedback->omega_rad_s*feedback->position_age_s;
            ctrl->encoder_generation=feedback->generation;
            ctrl->encoder_epoch_s=-feedback->position_age_s;
        }
        out.theta_ref_rad = ref->theta_rad;
        out.omega_ref_rad_s = ref->omega_rad_s;
        out.alpha_ref_rad_s2 = ref->alpha_rad_s2;
        if (output != NULL) {
            *output = out;
        }
        return;
    }


    ctrl->input_history.time_s += dt_s;
    const float delay_s = YawAutoClamp(cfg->actuator_delay_s, 0.0f, .030f);
    const float delayed_acceleration = ActuatorInputAt(&ctrl->input_history,
        ctrl->input_history.time_s - .5f * dt_s - delay_s);
    float theta = feedback->theta_rad;
    float omega = feedback->omega_rad_s;
    if(feedback->timed_state_feedback) {
        float state[3]={ctrl->eso.z1,ctrl->eso.z2,ctrl->eso.z3};
        /* Remove the base increment already applied on the previous cycle,
         * propagate the motor model, then add the newly measured increment.
         * This prevents accumulating the same base motion more than once. */
        state[0]-=ctrl->external_theta_applied_rad;
        state[1]-=ctrl->external_omega_applied_rad_s;
        const double now=ctrl->input_history.time_s;
        TimedEsoMove(state,&ctrl->input_history,now-dt_s,now,delay_s,
                     cfg->b_damping_per_s);
        if(feedback->generation!=ctrl->encoder_generation) {
            const float age=YawAutoClamp(feedback->position_age_s,0.0f,.030f);
            const double epoch=now-age;
            const float sample_dt=(float)(epoch-ctrl->encoder_epoch_s);
            TimedEsoMove(state,&ctrl->input_history,now,epoch,delay_s,
                         cfg->b_damping_per_s);
            if(sample_dt>0.0f && cfg->eso_enable && cfg->eso_bandwidth_rad_s>0.0f) {
                float gain[3];
                TimedEsoGain(cfg->b_damping_per_s,cfg->eso_bandwidth_rad_s,
                             sample_dt,gain);
                const float innovation=feedback->theta_rad-state[0];
                const float velocity_innovation=feedback->omega_rad_s-state[1];
                float decay,input_gain,position_gain;
                TimedEsoTransition(cfg->b_damping_per_s,sample_dt,
                                   &decay,&input_gain,&position_gain);
                (void)decay;(void)position_gain;
                /* Position innovation keeps the residual-load observer alive;
                 * measured position/gyro velocity remain the physical anchor. */
                state[2]+=gain[2]*innovation;
                /* Direct gyro velocity makes the unmodelled acceleration
                 * observable without differentiating gyro samples.  Apply
                 * one observer-bandwidth fraction of the acceleration that
                 * explains this sample's velocity residual. */
                if(fabsf(input_gain)>1.0e-9f)
                    state[2]+=-expm1f(-cfg->eso_bandwidth_rad_s*sample_dt)*
                              velocity_innovation/input_gain;
            }
            state[0]=feedback->theta_rad;
            state[1]=feedback->omega_rad_s;
            TimedEsoMove(state,&ctrl->input_history,epoch,now,delay_s,
                         cfg->b_damping_per_s);
            ctrl->encoder_generation=feedback->generation;
            ctrl->encoder_epoch_s=epoch;
        }
        state[0]+=feedback->external_theta_delta_rad;
        state[1]+=feedback->external_omega_delta_rad_s;
        ctrl->external_theta_applied_rad=feedback->external_theta_delta_rad;
        ctrl->external_omega_applied_rad_s=feedback->external_omega_delta_rad_s;
        ctrl->eso.z1=theta=state[0];ctrl->eso.z2=omega=state[1];ctrl->eso.z3=state[2];
    } else if(cfg->encoder_feedback_mode) {
        float state[3]={ctrl->eso.z1,ctrl->eso.z2,ctrl->eso.z3};
        const double now=ctrl->input_history.time_s;
        TimedEsoMove(state,&ctrl->input_history,now-dt_s,now,delay_s,cfg->b_damping_per_s);
        if(feedback->generation!=ctrl->encoder_generation) {
            const double epoch=now-feedback->position_age_s;
            const float sample_dt=(float)(epoch-ctrl->encoder_epoch_s);
            if(sample_dt>0 && cfg->eso_bandwidth_rad_s>0) {
                TimedEsoMove(state,&ctrl->input_history,now,epoch,delay_s,cfg->b_damping_per_s);
                float gain[3];TimedEsoGain(cfg->b_damping_per_s,cfg->eso_bandwidth_rad_s,sample_dt,gain);
                const float innovation=feedback->theta_rad-state[0];
                for(unsigned i=0;i<3;i++)state[i]+=gain[i]*innovation;
                TimedEsoMove(state,&ctrl->input_history,epoch,now,delay_s,cfg->b_damping_per_s);
            }
            ctrl->encoder_generation=feedback->generation;
            ctrl->encoder_epoch_s=epoch;
        }
        ctrl->eso.z1=theta=state[0];ctrl->eso.z2=omega=state[1];ctrl->eso.z3=state[2];
        if(cfg->encoder_feedback_mode==2U) {
            float past[3]={state[0],state[1],state[2]};
            TimedEsoMove(past,&ctrl->input_history,now,
                now-feedback->position_age_s-cfg->rpm_relative_delay_s,
                delay_s,cfg->b_damping_per_s);
            /* Use measured RPM plus only the intervening velocity change.
             * Constant model bias cancels; no assumed zero RPM group delay. */
            omega=feedback->omega_rad_s+state[1]-past[1];
        }
        /* Keep the accurate encoder as the position anchor. Only bridge its
         * known RX age; do not replace it with a model-dependent position. */
        theta=feedback->theta_rad+omega*feedback->position_age_s;
    } else {
        YawAutoUpdateEso(ctrl,cfg,feedback->theta_rad,
                         delayed_acceleration/cfg->input_acceleration_rad_s2,dt_s);
    }
    out.feedback_theta_used_rad=theta;out.feedback_omega_used_rad_s=omega;
    const float friction_omega=omega;
    ActuatorPredict(&ctrl->input_history, delay_s, ctrl->eso.z3,
                    cfg->b_damping_per_s, &theta, &omega);
    const YawAutoLqrEsoReference_t *original_ref = ref;
    /* Host PVA already represents the desired physical state at downstream
     * response.  Predict only the measured plant state through the local,
     * already-issued input history.  Never advance the host reference a
     * second time or use deliberate overshoot to fake delay compensation. */
    /* Filter only direct acceleration feedforward, never the PVA reference. */
    if(ctrl->alpha_ff_previous_mode!=cfg->alpha_ff_mode) {
        ctrl->alpha_ff_state_rad_s2=0;
        ctrl->alpha_ff_previous_mode=cfg->alpha_ff_mode;
    }
    if(cfg->alpha_ff_mode==2U) {
        const float weight=cfg->alpha_ff_time_constant_s>0 ?
            dt_s/(cfg->alpha_ff_time_constant_s+dt_s) : 1.0f;
        ctrl->alpha_ff_state_rad_s2+=weight*(ref->alpha_rad_s2-ctrl->alpha_ff_state_rad_s2);
        out.alpha_ff_used_rad_s2=ctrl->alpha_ff_state_rad_s2;
    } else {
        out.alpha_ff_used_rad_s2=cfg->alpha_ff_mode==1U?0.0f:ref->alpha_rad_s2;
    }
    out.predicted_theta_rad = theta;
    out.predicted_omega_rad_s = omega;

    e_theta = YawAutoDeadband(theta - ref->theta_rad,
                              cfg->theta_deadband_rad);
    e_omega = omega - ref->omega_rad_s;
    const float friction_drive=YawAutoFrictionComp(cfg,ref->omega_rad_s,
                                                  friction_omega,e_theta);

    /* anti-windup: 条件积分(饱和时冻结积分累积)。
     * 依据不含积分项的输出基值(前馈 + P/D 反馈)是否已越软限幅, 且误差方向
     * 仍在加深该侧饱和: 是则冻结 theta_integral, 退出饱和后自动恢复积分。 */
    tau_without_i_drive = (out.alpha_ff_used_rad_s2 + cfg->b_damping_per_s * ref->omega_rad_s) / cfg->input_acceleration_rad_s2 +
                       friction_drive -
                       cfg->k_theta * e_theta -
                       cfg->k_omega * e_omega;
    /* Clamp the state to the same bound as the applied integral torque.
     * Clamping only tau_i leaves hidden windup behind the output limiter. */
    float integral_state_limit = cfg->theta_integral_limit_rad_s;
    if (cfg->k_i > 0.0f && cfg->tau_i_limit_drive > 0.0f) {
        const float torque_state_limit = cfg->tau_i_limit_drive / cfg->k_i;
        if (integral_state_limit <= 0.0f || torque_state_limit < integral_state_limit)
            integral_state_limit = torque_state_limit;
    }
    ctrl->theta_integral_rad_s =
        YawAutoClampAbs(ctrl->theta_integral_rad_s, integral_state_limit);
    const float tau_with_i_drive =
        tau_without_i_drive - cfg->k_i * ctrl->theta_integral_rad_s;
    integral_frozen = 0U;
    if (cfg->cond_integral_enable != 0U && cfg->torque_soft_limit_drive > 0.0f) {
        if (tau_with_i_drive >= cfg->torque_soft_limit_drive && e_theta < 0.0f) {
            integral_frozen = 1U;
        } else if (tau_with_i_drive <= -cfg->torque_soft_limit_drive && e_theta > 0.0f) {
            integral_frozen = 1U;
        }
    }
    if (integral_frozen == 0U) {
        ctrl->theta_integral_rad_s += e_theta * dt_s;
    }
    ctrl->theta_integral_rad_s =
        YawAutoClampAbs(ctrl->theta_integral_rad_s,
                        integral_state_limit);

    out.theta_ref_rad = original_ref->theta_rad;
    out.omega_ref_rad_s = original_ref->omega_rad_s;
    out.alpha_ref_rad_s2 = original_ref->alpha_rad_s2;
    out.e_theta_rad = e_theta;
    out.e_omega_rad_s = e_omega;
    out.tau_ff_alpha_drive = out.alpha_ff_used_rad_s2 / cfg->input_acceleration_rad_s2;
    out.tau_ff_viscous_drive = cfg->b_damping_per_s * ref->omega_rad_s / cfg->input_acceleration_rad_s2;
    out.tau_ff_coulomb_drive = friction_drive;
    out.tau_ff_drive = out.tau_ff_alpha_drive +
                    out.tau_ff_viscous_drive +
                    out.tau_ff_coulomb_drive;
    out.tau_i_drive = -cfg->k_i * ctrl->theta_integral_rad_s;
    if (cfg->tau_i_limit_drive > 0.0f) {
        out.tau_i_drive = YawAutoClampAbs(out.tau_i_drive, cfg->tau_i_limit_drive);
    }
    out.integral_frozen = integral_frozen;
    out.tau_lqr_drive = out.tau_ff_drive -
                     cfg->k_theta * e_theta -
                     cfg->k_omega * e_omega +
                     out.tau_i_drive;
    out.tau_eso_unclamped_drive = YawAutoCalcEsoComp(ctrl, cfg);
    out.tau_eso_raw_drive = YawAutoClampAbs(out.tau_eso_unclamped_drive,
                                            cfg->eso_comp_limit_drive);
    if (cfg->eso_comp_enable != 0U &&
        YawAutoGatePass(friction_omega, cfg->eso_omega_gate_rad_s) != 0U &&
        YawAutoGatePass(ref->alpha_rad_s2, cfg->eso_alpha_gate_rad_s2) != 0U) {
        out.eso_comp_active = 1U;
        out.tau_eso_active_drive = out.tau_eso_raw_drive;
    }

    tau_without_bias = out.tau_lqr_drive + out.tau_eso_active_drive;
    out.tau_pre_limit_drive = tau_without_bias;
    tau_cmd = out.tau_pre_limit_drive;

    if (cfg->torque_soft_limit_drive > 0.0f) {
        const float limited_tau = YawAutoClampAbs(tau_cmd,
                                                  cfg->torque_soft_limit_drive);
        if (limited_tau != tau_cmd) {
            out.soft_limit_active = 1U;
        }
        tau_cmd = limited_tau;
    }

    if (cfg->torque_min_drive < cfg->torque_max_drive) {
        const float limited_tau = YawAutoClamp(tau_cmd,
                                               cfg->torque_min_drive,
                                               cfg->torque_max_drive);
        if (limited_tau != tau_cmd) {
            out.hard_limit_active = 1U;
        }
        tau_cmd = limited_tau;
    }

    out.tau_cmd_before_slew_drive = tau_cmd;
    if (cfg->torque_slew_enable != 0U &&
        cfg->torque_slew_rate_drive_s > 0.0f) {
        const float max_delta = cfg->torque_slew_rate_drive_s * dt_s;
        const float limited_tau =
            YawAutoClamp(tau_cmd,
                         ctrl->tau_cmd_last_drive - max_delta,
                         ctrl->tau_cmd_last_drive + max_delta);
        if (limited_tau != tau_cmd) {
            out.slew_limit_active = 1U;
        }
        tau_cmd = limited_tau;
    }

    out.tau_cmd_drive = tau_cmd;
    ctrl->previous_drive=ctrl->tau_cmd_last_drive;
    ctrl->tau_cmd_last_drive = tau_cmd;
    /* ESO estimates the residual load, not the known friction a second time. */
    ActuatorRemember(&ctrl->input_history,
        (tau_cmd - out.tau_ff_coulomb_drive) * cfg->input_acceleration_rad_s2);
    ctrl->pending_input=1;
    if (output != NULL) {
        *output = out;
    }
}

void YawAutoLqrEso_CommitEnqueue(YawAutoLqrEso_t *ctrl,
    const YawAutoLqrEsoConfig_t *cfg,const YawAutoLqrEsoOutput_t *output,
    uint8_t accepted,float actual_drive)
{
    if(!ctrl->pending_input)return;
    ctrl->pending_input=0;
    if(!accepted) {
        /* No new command entered hardware: keep the previous input in force. */
        ActuatorForgetLast(&ctrl->input_history);
        ctrl->tau_cmd_last_drive=ctrl->previous_drive;
        return;
    }
    const unsigned latest=(ctrl->input_history.count-1U)%ACTUATOR_HISTORY;
    ctrl->input_history.acceleration[latest]=
        (actual_drive-output->tau_ff_coulomb_drive)*cfg->input_acceleration_rad_s2;
    ctrl->tau_cmd_last_drive=actual_drive;
}
