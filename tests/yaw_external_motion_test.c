#include <assert.h>
#include <math.h>
#include <string.h>
#include "yaw_auto_lqr_eso_controller.h"

int main(void) {
    YawAutoLqrEso_t controller;
    YawAutoLqrEso_Init(&controller);
    YawAutoLqrEsoConfig_t config;
    memset(&config,0,sizeof(config));
    config.input_acceleration_rad_s2=50.0f;
    config.torque_soft_limit_drive=1.0f;
    config.torque_min_drive=-1.0f;
    config.torque_max_drive=1.0f;
    YawAutoLqrEsoReference_t reference={0};
    YawAutoLqrEsoFeedback_t feedback={0};
    feedback.feedback_ok=1U;
    feedback.timed_state_feedback=1U;
    feedback.generation=1U;
    feedback.position_age_s=.004f;
    feedback.external_theta_delta_rad=.010f;
    feedback.external_omega_delta_rad_s=.200f;
    YawAutoLqrEsoOutput_t output;
    YawAutoLqrEso_Calc(&controller,&config,&feedback,&reference,.001f,&output);
    assert(fabsf(controller.eso.z1-.010f)<1e-6f);
    assert(fabsf(controller.eso.z2-.200f)<1e-6f);

    /* A repeated sample carries a cumulative base increment.  Only its new
     * portion may be applied; the old 0.010/0.200 must not accumulate again. */
    feedback.external_theta_delta_rad=.012f;
    feedback.external_omega_delta_rad_s=.250f;
    YawAutoLqrEso_Calc(&controller,&config,&feedback,&reference,.001f,&output);
    assert(fabsf(controller.eso.z1-.012f)<1e-6f);
    assert(fabsf(controller.eso.z2-.250f)<1e-6f);

    /* A new absolute gimbal-IMU sample replaces the old anchor.  Its own
     * short base increment is applied once after command-history replay. */
    feedback.generation=2U;
    feedback.theta_rad=1.0f;
    feedback.omega_rad_s=.5f;
    feedback.position_age_s=.002f;
    feedback.external_theta_delta_rad=.003f;
    feedback.external_omega_delta_rad_s=.1f;
    YawAutoLqrEso_Calc(&controller,&config,&feedback,&reference,.001f,&output);
    assert(fabsf(controller.eso.z1-1.004f)<2e-6f);
    assert(fabsf(controller.eso.z2-.600f)<2e-6f);

    controller.external_theta_applied_rad=.4f;
    controller.external_omega_applied_rad_s=3.0f;
    YawAutoLqrEso_Reset(&controller,2.0f,-1.0f);
    assert(controller.external_theta_applied_rad==0.0f);
    assert(controller.external_omega_applied_rad_s==0.0f);
    return 0;
}
