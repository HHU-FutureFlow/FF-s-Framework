#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "yaw_auto_lqr_eso_controller.h"

#define STEPS 3000
#define PI_F 3.14159265358979323846f

typedef struct { float theta,omega,base_theta,base_omega; } Truth;

static float run_case(int compensate,float frequency,unsigned delay_steps) {
    const float dt=.001f,input_acceleration=79.345703125f,damping=3.0f;
    YawAutoLqrEsoConfig_t config;
    memset(&config,0,sizeof(config));
    config.input_acceleration_rad_s2=input_acceleration;
    config.b_damping_per_s=damping;
    config.k_theta=31.507692308f;
    config.k_omega=1.096467692f;
    config.torque_soft_limit_drive=.65536f;
    config.torque_min_drive=-.65536f;
    config.torque_max_drive=.65536f;
    config.actuator_delay_s=.001f;
    config.alpha_ff_mode=1U;
    YawAutoLqrEso_t controller;
    YawAutoLqrEso_Init(&controller);
    YawAutoLqrEsoReference_t reference={0};
    Truth truth[STEPS];
    memset(truth,0,sizeof(truth));
    float joint_theta=0,joint_omega=0,command=0;
    double squared_error=0;unsigned count=0;
    for(unsigned n=0;n<STEPS;n++) {
        const float time=n*dt;
        const float base_theta=.025f*sinf(2.0f*PI_F*frequency*time);
        const float base_omega=.025f*2.0f*PI_F*frequency*cosf(2.0f*PI_F*frequency*time);
        const float acceleration=input_acceleration*command-damping*joint_omega;
        joint_theta+=joint_omega*dt+.5f*acceleration*dt*dt;
        joint_omega+=acceleration*dt;
        truth[n]=(Truth){joint_theta+base_theta,joint_omega+base_omega,
                         base_theta,base_omega};
        const unsigned sample_index=n>delay_steps?n-delay_steps:0U;
        const Truth sample=truth[sample_index];
        YawAutoLqrEsoFeedback_t feedback={0};
        feedback.theta_rad=sample.theta;
        feedback.omega_rad_s=sample.omega;
        feedback.feedback_ok=1U;
        feedback.generation=n+1U;
        feedback.position_age_s=(n-sample_index)*dt;
        feedback.timed_state_feedback=1U;
        if(compensate) {
            feedback.external_theta_delta_rad=base_theta-sample.base_theta;
            feedback.external_omega_delta_rad_s=base_omega-sample.base_omega;
        }
        YawAutoLqrEsoOutput_t output;
        YawAutoLqrEso_Calc(&controller,&config,&feedback,&reference,dt,&output);
        YawAutoLqrEso_CommitEnqueue(&controller,&config,&output,1U,
                                    output.tau_cmd_drive);
        command=output.tau_cmd_drive;
        if(n>300U) { squared_error+=truth[n].theta*truth[n].theta;count++; }
    }
    return sqrtf((float)(squared_error/count));
}

int main(void) {
    const float frequencies[]={1.0f,3.0f,6.0f,10.0f};
    const unsigned delays[]={1U,2U,4U};
    float ratio_sum=0.0f;unsigned cases=0;
    for(unsigned i=0;i<sizeof(frequencies)/sizeof(frequencies[0]);i++)
        for(unsigned j=0;j<sizeof(delays)/sizeof(delays[0]);j++) {
            const float without_compensation=run_case(0,frequencies[i],delays[j]);
            const float with_compensation=run_case(1,frequencies[i],delays[j]);
            printf("base %.0f Hz, age %u ms: without %.8f rad, with %.8f rad\n",
                   frequencies[i],delays[j],without_compensation,with_compensation);
            assert(isfinite(without_compensation) && isfinite(with_compensation));
            assert(with_compensation<=without_compensation*1.001f);
            ratio_sum+=with_compensation/without_compensation;cases++;
        }
    assert(ratio_sum/cases<.95f);
    return 0;
}
