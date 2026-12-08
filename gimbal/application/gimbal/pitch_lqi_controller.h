#ifndef PITCH_LQI_CONTROLLER_H
#define PITCH_LQI_CONTROLLER_H
#include "actuator_delay.h"

typedef struct
{
    float k_theta_current_per_rad;
    float k_omega_current_per_rad_s;
    float k_i_current_per_rad_s;
    float integral_limit_rad_s;
    float integral_output_limit_current;
    float k_alpha_current_per_rad_s2;

    float gravity_sin_current;
    float gravity_cos_current;
    float gravity_bias_current;
    float friction_up_current;
    float friction_down_current;
    float static_friction_up_current;
    float static_friction_down_current;
    float stribeck_velocity_rad_s;
    float friction_intent_gain;
    float direction_blend_rad_s;

    float output_limit_current;
    float output_slew_current_per_s;
    float eso_b0_rad_s2_per_current;
    float eso_bandwidth_rad_s;
    float eso_comp_gain;
    float eso_limit_current;
    float actuator_delay_s;

    /* Optional three-knot world-pitch load map.  Each knot stores the total
     * steady command reached from the positive/up and negative/down motion
     * directions.  A count below two disables the map and preserves the
     * legacy gravity + friction model.  Individual scalar fields keep the
     * bench-time RAM ABI simple and inspectable. */
    float load_map_count;
    float load_map_theta0_rad;
    float load_map_up0_current;
    float load_map_down0_current;
    float load_map_theta1_rad;
    float load_map_up1_current;
    float load_map_down1_current;
    float load_map_theta2_rad;
    float load_map_up2_current;
    float load_map_down2_current;
} PitchLqiConfig;

typedef struct
{
    float integral_error_rad_s;
    float output_current;
    float gravity_current;
    float friction_current;
    float feedback_current;
    float direction_blend;
    unsigned char integral_frozen;
    unsigned char output_limited;
    unsigned char slew_limited;
    unsigned char observer_ready;
    float observer_omega_rad_s;
    float disturbance_rad_s2;
    float eso_current;
    float predicted_theta_rad;
    float predicted_omega_rad_s;
    ActuatorHistory input_history;
    float previous_output;
    unsigned char pending_input;
} PitchLqiController;

void PitchLqiReset(PitchLqiController *controller);
/* Legacy *_current names are GM6020 command-code units, not amperes. */
void PitchLqiCommitEnqueue(PitchLqiController *,const PitchLqiConfig *,
                         unsigned char accepted,float actual_code);
float PitchLqiCalculateFrame(PitchLqiController *controller,
                        const PitchLqiConfig *config,
                        float theta_ref_rad,
                        float omega_ref_rad_s,
                        float alpha_ref_rad_s2,
                        float theta_rad,
                        float omega_rad_s,
                        float dt_s, float gravity_angle_rad);
float PitchLqiCalculate(PitchLqiController *controller,
                        const PitchLqiConfig *config,
                        float theta_ref_rad,
                        float omega_ref_rad_s,
                        float alpha_ref_rad_s2,
                        float theta_rad,
                        float omega_rad_s,
                        float dt_s);

#endif
