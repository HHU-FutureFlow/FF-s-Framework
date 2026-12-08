#include "pitch_lqi_controller.h"

#include <math.h>
#include <string.h>

static float Clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
        return minimum;
    if (value > maximum)
        return maximum;
    return value;
}

static int PitchLoadMapValid(const PitchLqiConfig *config)
{
    const int count = (int)(config->load_map_count + 0.5f);
    if (count < 2 || count > 3)
        return 0;
    if (!isfinite(config->load_map_theta0_rad) ||
        !isfinite(config->load_map_theta1_rad) ||
        config->load_map_theta1_rad <= config->load_map_theta0_rad)
        return 0;
    if (count == 3 && (!isfinite(config->load_map_theta2_rad) ||
                       config->load_map_theta2_rad <= config->load_map_theta1_rad))
        return 0;
    return 1;
}

static float PitchLoadMapInterpolate(float theta, int count,
                                     float t0, float y0,
                                     float t1, float y1,
                                     float t2, float y2)
{
    if (theta <= t0)
        return y0;
    if (count == 2 || theta <= t1) {
        const float ratio = (theta - t0) / (t1 - t0);
        return y0 + ratio * (y1 - y0);
    }
    if (theta >= t2)
        return y2;
    const float ratio = (theta - t1) / (t2 - t1);
    return y1 + ratio * (y2 - y1);
}

void PitchLqiReset(PitchLqiController *controller)
{
    memset(controller, 0, sizeof(*controller));
}

float PitchLqiCalculateFrame(PitchLqiController *controller,
                        const PitchLqiConfig *config,
                        float theta_ref_rad,
                        float omega_ref_rad_s,
                        float alpha_ref_rad_s2,
                        float theta_rad,
                        float omega_rad_s,
                        float dt_s, float gravity_angle_rad)
{
    const float gravity_offset_rad=gravity_angle_rad-theta_rad;
    controller->pending_input=0;
    controller->input_history.time_s += dt_s;
    const float delay_s = Clamp(config->actuator_delay_s, 0.0f, .030f);
    if (!controller->observer_ready) {
        controller->observer_omega_rad_s = omega_rad_s;
        controller->observer_ready = 1U;
    }
    /* Velocity is measured by the local IMU; two-state ESO estimates only
     * residual acceleration, after nominal gravity/friction compensation. */
    const float w0 = config->eso_bandwidth_rad_s;
    const float innovation = omega_rad_s - controller->observer_omega_rad_s;
    const float delayed_input = ActuatorInputAt(&controller->input_history,
        controller->input_history.time_s - .5f * dt_s - delay_s);
    controller->observer_omega_rad_s += dt_s *
        (delayed_input + controller->disturbance_rad_s2 + 2.0f * w0 * innovation);
    controller->disturbance_rad_s2 += dt_s * w0 * w0 * innovation;
    controller->eso_current = config->eso_b0_rad_s2_per_current > 0.0f ?
        Clamp(-config->eso_comp_gain * controller->disturbance_rad_s2 /
              config->eso_b0_rad_s2_per_current,
              -config->eso_limit_current, config->eso_limit_current) : 0.0f;
    float predicted_theta = theta_rad, predicted_omega = omega_rad_s;
    ActuatorPredict(&controller->input_history, delay_s,
                    controller->disturbance_rad_s2, 0.0f,
                    &predicted_theta, &predicted_omega);
    controller->predicted_theta_rad = predicted_theta;
    controller->predicted_omega_rad_s = predicted_omega;
    /* Host PVA already includes downstream response phase.  The state is
     * predicted to motor effect; the PVA segment itself is not advanced. */
    theta_rad = predicted_theta;
    omega_rad_s = predicted_omega;
    const float theta_error = theta_ref_rad - theta_rad;
    const float omega_error = omega_ref_rad_s - omega_rad_s;

    const float direction_hint =
        omega_ref_rad_s + config->friction_intent_gain * theta_error;
    const float blend_scale = config->direction_blend_rad_s > 1.0e-4f
                                  ? config->direction_blend_rad_s
                                  : 1.0e-4f;
    const float blend = tanhf(direction_hint / blend_scale);
    const float up_weight = 0.5f * (1.0f + blend);
    const float down_weight = 1.0f - up_weight;
    /* The up/down parameters are signed motor-current commands.  Direction
     * blending already selects and smoothly interpolates those signed
     * commands; multiplying by blend again would invert the down command a
     * second time. */
    const float kinetic_friction_current =
        up_weight * config->friction_up_current +
        down_weight * config->friction_down_current;
    const float static_friction_current =
        up_weight * config->static_friction_up_current +
        down_weight * config->static_friction_down_current;
    const float stribeck_scale = config->stribeck_velocity_rad_s > 1.0e-4f
                                     ? config->stribeck_velocity_rad_s
                                     : 1.0e-4f;
    const float stribeck_ratio = omega_rad_s / stribeck_scale;
    float friction_current = kinetic_friction_current +
        (static_friction_current - kinetic_friction_current) *
        expf(-(stribeck_ratio * stribeck_ratio));
    float gravity_current =
        config->gravity_sin_current * sinf(theta_rad+gravity_offset_rad) +
        config->gravity_cos_current * cosf(theta_rad+gravity_offset_rad) +
        config->gravity_bias_current;
    if (PitchLoadMapValid(config)) {
        const int count = (int)(config->load_map_count + 0.5f);
        const float map_theta = theta_rad + gravity_offset_rad;
        const float up_current = PitchLoadMapInterpolate(
            map_theta, count,
            config->load_map_theta0_rad, config->load_map_up0_current,
            config->load_map_theta1_rad, config->load_map_up1_current,
            config->load_map_theta2_rad, config->load_map_up2_current);
        const float down_current = PitchLoadMapInterpolate(
            map_theta, count,
            config->load_map_theta0_rad, config->load_map_down0_current,
            config->load_map_theta1_rad, config->load_map_down1_current,
            config->load_map_theta2_rad, config->load_map_down2_current);
        /* Keep the existing observability split: the branch midpoint is the
         * angle load and the half-difference is direction hysteresis. */
        gravity_current = 0.5f * (up_current + down_current);
        friction_current = 0.5f * blend * (up_current - down_current);
    }
    const float base_without_integral =
        gravity_current +
        friction_current +
        config->k_theta_current_per_rad * theta_error +
        config->k_omega_current_per_rad_s * omega_error +
        config->k_alpha_current_per_rad_s2 * alpha_ref_rad_s2 +
        controller->eso_current;

    controller->direction_blend = blend;
    controller->gravity_current = gravity_current;
    controller->friction_current = friction_current;

    controller->integral_frozen = 0U;
    if ((base_without_integral >= config->output_limit_current && theta_error > 0.0f) ||
        (base_without_integral <= -config->output_limit_current && theta_error < 0.0f))
        controller->integral_frozen = 1U;
    float integral_state_limit = config->integral_limit_rad_s;
    /* The stored state must obey the same limit as the integral command.
     * Clamping only the emitted current lets an invisible, much larger state
     * accumulate behind that clamp; after a direction reversal it can then
     * oppose the position loop for seconds. */
    if (config->integral_output_limit_current > 0.0f &&
        fabsf(config->k_i_current_per_rad_s) > 1.0e-6f)
    {
        const float output_state_limit =
            config->integral_output_limit_current /
            fabsf(config->k_i_current_per_rad_s);
        integral_state_limit = fminf(integral_state_limit,
                                     output_state_limit);
    }
    if (controller->integral_frozen == 0U)
        controller->integral_error_rad_s = Clamp(
            controller->integral_error_rad_s + theta_error * dt_s,
            -integral_state_limit,
            integral_state_limit);

    float integral_current =
        config->k_i_current_per_rad_s * controller->integral_error_rad_s;
    if (config->integral_output_limit_current > 0.0f)
        integral_current = Clamp(integral_current,
                                 -config->integral_output_limit_current,
                                 config->integral_output_limit_current);

    controller->feedback_current =
        config->k_theta_current_per_rad * theta_error +
        config->k_omega_current_per_rad_s * omega_error +
        integral_current +
        config->k_alpha_current_per_rad_s2 * alpha_ref_rad_s2;

    const float requested_output =
        controller->gravity_current + controller->friction_current +
        controller->feedback_current + controller->eso_current;
    float limited_output = Clamp(requested_output,
        -config->output_limit_current,
        config->output_limit_current);
    controller->output_limited = limited_output != requested_output;
    controller->slew_limited = 0U;
    if (config->output_slew_current_per_s > 0.0f && dt_s > 0.0f)
    {
        const float delta = config->output_slew_current_per_s * dt_s;
        const float slew_output = Clamp(limited_output,
                                        controller->output_current - delta,
                                        controller->output_current + delta);
        controller->slew_limited = slew_output != limited_output;
        limited_output = slew_output;
    }
    controller->previous_output=controller->output_current;
    controller->output_current = limited_output;
    ActuatorRemember(&controller->input_history,
        config->eso_b0_rad_s2_per_current *
        (limited_output - controller->gravity_current - controller->friction_current));
    controller->pending_input=1;
    return controller->output_current;
}

void PitchLqiCommitEnqueue(PitchLqiController *controller,const PitchLqiConfig *config,
                         unsigned char accepted,float actual_code)
{
    if(!controller->pending_input)return;
    controller->pending_input=0;
    if(!accepted) {
        ActuatorForgetLast(&controller->input_history);
        controller->output_current=controller->previous_output;
        return;
    }
    const unsigned last=(controller->input_history.count-1U)%ACTUATOR_HISTORY;
    controller->input_history.acceleration[last]=config->eso_b0_rad_s2_per_current*
        (actual_code-controller->gravity_current-controller->friction_current);
    controller->output_current=actual_code;
}

float PitchLqiCalculate(PitchLqiController *controller,const PitchLqiConfig *config,
    float p,float v,float a,float measured_p,float measured_v,float dt) {
    return PitchLqiCalculateFrame(controller,config,p,v,a,measured_p,measured_v,dt,measured_p);
}
