/* Generated from external pitch_controller.yaml; legacy current names are command codes. */
#ifndef PITCH_LQI_CONFIG_H
#define PITCH_LQI_CONFIG_H
#define PITCH_LQI_CONFIG_DEFAULTS { \
    .k_theta_current_per_rad = 480000.0f, \
    .k_omega_current_per_rad_s = 10800.0f, \
    .k_i_current_per_rad_s = 960000.0f, \
    .integral_limit_rad_s = 0.2f, \
    .integral_output_limit_current = 6000.0f, \
    .k_alpha_current_per_rad_s2 = 0.0f, \
    .gravity_sin_current = -18439.228515625f, \
    .gravity_cos_current = 4700.26025390625f, \
    .gravity_bias_current = 0.0f, \
    .friction_up_current = 4525.00439453125f, \
    .friction_down_current = -4525.00439453125f, \
    .static_friction_up_current = 4525.00439453125f, \
    .static_friction_down_current = -4525.00439453125f, \
    .stribeck_velocity_rad_s = 0.2f, \
    .friction_intent_gain = 18.0f, \
    .direction_blend_rad_s = 0.1f, \
    .output_limit_current = 16000.0f, \
    .output_slew_current_per_s = 0.0f, \
    .eso_b0_rad_s2_per_current = 0.0f, \
    .eso_bandwidth_rad_s = 0.0f, \
    .eso_comp_gain = 0.0f, \
    .eso_limit_current = 0.0f, \
    .actuator_delay_s = 0.0f, \
    .load_map_count = 3.0f, \
    .load_map_theta0_rad = 0.004396598786115646f, \
    .load_map_up0_current = -7997.4921875f, \
    .load_map_down0_current = -10353.800059807048f, \
    .load_map_theta1_rad = 0.04583153069291606f, \
    .load_map_up1_current = -4456.938140373653f, \
    .load_map_down1_current = -8204.739814231856f, \
    .load_map_theta2_rad = 0.08726646259971647f, \
    .load_map_up2_current = 1550.2421317034125f, \
    .load_map_down2_current = -3223.205673852994f, \
}
#endif
