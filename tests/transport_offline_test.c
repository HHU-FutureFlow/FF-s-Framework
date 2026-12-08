/* Compile the actual CANComm implementation against a finite-mailbox host HAL.
 * This is a protocol/kinematics test, not a fitted motor or bus timing model. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "can_comm.h"
#include "gimbal_local_control.h"
#include "timed_rate_history.h"
#include "yaw_lqr_eso_runtime_params.h"
#include "pitch_lqi_controller.h"

int test_scheduler_locks;
static uint32_t clock_us;
static int mailbox_budget;
static unsigned wire_count;
static struct {uint8_t data[8],len;uint32_t time;} wire[128];
uint64_t DWT_GetTimeline_us(void) { return clock_us; }
CANInstance *CANRegister(CAN_Init_Config_s *c) {
    static TestCanRegisters registers;
    static CAN_HandleTypeDef handle={&registers};
    CANInstance *p=calloc(1,sizeof(*p));
    p->can_handle=&handle;
    p->id=c->id;p->tx_id=c->tx_id;p->rx_id=c->rx_id;
    p->can_module_callback=c->can_module_callback;
    return p;
}
void CANSetDLC(CANInstance *p,uint8_t size) {p->tx_len=size;}
uint8_t CANTransmit(CANInstance *p,float timeout) {
    assert(timeout==0.0f); /* Any wait in the 1 kHz pump fails this test. */
    if(!mailbox_budget)return 0;
    mailbox_budget--;
    assert(wire_count<128);
    memcpy(wire[wire_count].data,p->tx_buff,p->tx_len);
    wire[wire_count].len=p->tx_len;
    wire[wire_count++].time=clock_us;
    return 1;
}
#include "../gimbal/modules/can_comm/can_comm.c"

static void deliver(CANCommInstance *rx,unsigned first,unsigned end) {
    for(unsigned i=first;i<end;i++) {
        clock_us=wire[i].time+GIMBAL_FIRST_FRAME_DELAY_US;
        rx->can_ins->rx_len=wire[i].len;
        memcpy(rx->can_ins->rx_buff,wire[i].data,wire[i].len);
        rx->can_ins->can_module_callback(rx->can_ins);
    }
}
static GimbalAimPacket aim_packet(float y,float yv,float ya,float p,float pv,float pa,uint8_t mode) {
    return GimbalAimPacketFromAim((GAim){{y,yv,ya},{p,pv,pa}},mode);
}
static void set_packet_yaw(GimbalAimPacket *packet,float yaw) {
    packet->yaw_position_q=GimbalQuantize(yaw,GIMBAL_POSITION_SCALE);
}
static float packet_yaw(GimbalAimPacket packet) {
    return packet.yaw_position_q/(float)GIMBAL_POSITION_SCALE;
}
static void yaw_observation_test(void) {
    GimbalYawObservation state={0};
    GimbalYawObservationPacket packet={
        GimbalQuantize(1.0f,GIMBAL_POSITION_SCALE),
        GimbalQuantize(2.0f,GIMBAL_VELOCITY_SCALE),900U};
    const uint32_t receive_us=10000U,now_us=12000U;
    GimbalYawObservationUpdate(&state,packet,receive_us,1U,now_us);
    const uint32_t expected_sample=receive_us-900U-GIMBAL_FIRST_FRAME_DELAY_US-
        GIMBAL_IMU_GROUP_DELAY_US;
    assert(state.sample_us==expected_sample && state.generation==1U);
    assert(fabsf(state.axis.position-(1.0f+2.0f*(now_us-expected_sample)*1e-6f))<1e-6f);
    assert(GimbalYawObservationFresh(&state,expected_sample+GIMBAL_YAW_OBSERVATION_TIMEOUT_US));
    assert(!GimbalYawObservationFresh(&state,expected_sample+GIMBAL_YAW_OBSERVATION_TIMEOUT_US+1U));
    GimbalYawObservationAdvance(&state,now_us+1000U);
    assert(fabsf(state.axis.position-(1.0f+2.0f*(now_us+1000U-expected_sample)*1e-6f))<1e-6f);
    /* The adjacent-gyro finite difference remains observable for diagnostics,
     * but must not be used as physical acceleration.  Actual queued motor
     * inputs propagate this P/V anchor inside the yaw controller. */
    packet.yaw_velocity_q=GimbalQuantize(2.001f,GIMBAL_VELOCITY_SCALE);
    GimbalYawObservationUpdate(&state,packet,receive_us+1000U,2U,now_us+1000U);
    const float age_s=(now_us-expected_sample)*1e-6f;
    assert(fabsf(state.diagnostic_acceleration-1.0f)<1e-3f);
    assert(state.sample.acceleration==0.0f);
    assert(fabsf(state.axis.velocity-2.001f)<1e-5f);
    assert(fabsf(state.axis.position-(1.0f+2.001f*age_s))<1e-5f);
}

static void timed_base_rate_test(void) {
    TimedRateHistory history={0};
    TimedRateHistoryPush(&history,1000U,1.0f);
    TimedRateHistoryPush(&history,2000U,2.0f);
    TimedRateHistoryPush(&history,3000U,3.0f);
    float angle=0,rate_delta=0;
    assert(TimedRateHistoryDelta(&history,1500U,3500U,20000U,
                                 &angle,&rate_delta));
    /* Linear ramp from 1.5 to 3 rad/s, then 0.5 ms constant extrapolation. */
    assert(fabsf(angle-0.004875f)<1e-7f);
    assert(fabsf(rate_delta-1.5f)<1e-7f);
    assert(!TimedRateHistoryDelta(&history,0U,3500U,20000U,&angle,&rate_delta));
    assert(!TimedRateHistoryDelta(&history,1500U,30000U,20000U,&angle,&rate_delta));
}
static void transport_test(void) {
    CANComm_Init_Config_s cfg={.send_data_len=sizeof(GimbalAimPacket),
        .recv_data_len=sizeof(GimbalAimPacket)};
    cfg.can_config.tx_id=GIMBAL_AIM_ID;cfg.can_config.rx_id=GIMBAL_AIM_ID;
    CANCommInstance *tx=CANCommInit(&cfg),*rx=CANCommInit(&cfg);
    GimbalAimPacket p=aim_packet(1,2,0,0,0,0,GIMBAL_LINK_WORLD);
    clock_us=1000;
    CANCommSendStamped(tx,&p,1000,offsetof(GimbalAimPacket,sample_age_us));
    mailbox_budget=0;CANCommService();assert(wire_count==0);
    clock_us=2000;mailbox_budget=3;CANCommService();assert(wire_count==3);
    deliver(rx,0,3);
    GimbalAimPacket out;uint32_t first,last;
    assert(CANCommSnapshot(rx,&out,&first,&last)==1 && packet_yaw(out)==1);
    assert(out.sample_age_us==1000);
    GimbalReference r=GimbalReferenceFromPacket(out,last);
    assert(r.epoch_us==last); /* Transport delays the whole unchanged PVA. */
    assert(GimbalAimSourceEpochUs(out,first)==1000U);
    assert(last-GimbalAimSourceEpochUs(out,first)==
        out.sample_age_us+GIMBAL_FIRST_FRAME_DELAY_US);
    /* A fresh source epoch is admitted on the next pump. */
    set_packet_yaw(&p,2);CANCommSendStamped(tx,&p,2000,offsetof(GimbalAimPacket,sample_age_us));
    clock_us=3000;mailbox_budget=3;CANCommService();assert(wire_count==6);
    deliver(rx,3,6);
    assert(CANCommSnapshot(rx,&out,&first,&last)==2 && packet_yaw(out)==2);
    assert(GimbalReferenceFromPacket(out,last).epoch_us==last);

    /* One fragment then a long interruption: discard unfinished TX, accept a
     * fresh envelope, and never resume old dynamics after the link comes back. */
    clock_us=42000;set_packet_yaw(&p,3);CANCommSendStamped(tx,&p,clock_us,offsetof(GimbalAimPacket,sample_age_us));
    mailbox_budget=1;CANCommService();assert(wire_count==7);deliver(rx,6,7);
    clock_us=70000;mailbox_budget=0;CANCommService();
    clock_us=155000;set_packet_yaw(&p,2.5f);
    CANCommSendStamped(tx,&p,clock_us,offsetof(GimbalAimPacket,sample_age_us));
    mailbox_budget=0;CANCommService();
    clock_us=160000;assert(!CANCommIsOnline(rx));
    set_packet_yaw(&p,3);CANCommSendStamped(tx,&p,clock_us,offsetof(GimbalAimPacket,sample_age_us));
    mailbox_budget=3;CANCommService();
    clock_us=161000;mailbox_budget=3;CANCommService();
    assert(wire_count==10);deliver(rx,7,10);
    const uint32_t recovered_generation=CANCommSnapshot(rx,&out,&first,&last);
    if(recovered_generation!=3 || packet_yaw(out)!=3)
        fprintf(stderr,"recovery mismatch: generation=%u yaw=%g first=%u last=%u\n",
            recovered_generation,(double)packet_yaw(out),first,last);
    assert(recovered_generation==3 && packet_yaw(out)==3);
    assert(CANCommIsOnline(rx));
    assert(first==160000+GIMBAL_FIRST_FRAME_DELAY_US);
    /* Corruption is never published. A following complete packet recovers. */
    wire[8].data[2]^=128;deliver(rx,7,10);
    assert(rx->rx_generation==3);
    wire[8].data[2]^=128;deliver(rx,7,10);
    assert(rx->rx_generation==4);
    /* Expired age cannot wrap into a fresh reference. */
    clock_us=300000;CANCommSendStamped(tx,&p,1000,offsetof(GimbalAimPacket,sample_age_us));
    mailbox_budget=3;CANCommService();assert(wire_count==10);
    assert(test_scheduler_locks==0);
}

/* Independent double-precision quaternion calculation for finite differences. */
typedef struct {double w,x,y,z;} DQ;
static DQ mul(DQ a,DQ b) {
    return (DQ){a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
      a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
      a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
      a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}
static void angles_at(GAim target,GQuat frame,GVec3 omega,GVec3 alpha,double t,double out[2]) {
    double y=target.yaw.position+target.yaw.velocity*t+.5*target.yaw.acceleration*t*t;
    double p=target.pitch.position+target.pitch.velocity*t+.5*target.pitch.acceleration*t*t;
    DQ d={0,cos(p)*cos(y),cos(p)*sin(y),sin(p)};
    double x=omega.x*t+.5*alpha.x*t*t,z=omega.z*t+.5*alpha.z*t*t;
    double v=omega.y*t+.5*alpha.y*t*t,a=sqrt(x*x+v*v+z*z),s=a>1e-12?sin(a/2)/a:.5;
    DQ q=mul((DQ){frame.w,frame.x,frame.y,frame.z},(DQ){cos(a/2),x*s,v*s,z*s});
    /* Normalize to eliminate float input quaternion length error. */
    double n=sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z);
    q=(DQ){q.w/n,q.x/n,q.y/n,q.z/n};
    DQ conj={q.w,-q.x,-q.y,-q.z};d=mul(mul(conj,d),q);
    out[0]=atan2(d.y,d.x);out[1]=atan2(d.z,hypot(d.x,d.y));
}

static float quat_error(GQuat a,GQuat b) {
    float dot=a.w*b.w+a.x*b.x+a.y*b.y+a.z*b.z;
    const float sign=dot<0?-1:1;
    const float dw=a.w-sign*b.w,dx=a.x-sign*b.x;
    const float dy=a.y-sign*b.y,dz=a.z-sign*b.z;
    float half=sqrtf(dw*dw+dx*dx+dy*dy+dz*dz)*.5f;
    if(half>1)half=1;
    return 2*asinf(half);
}

/* No-navigation acceptance for a short test session.  The chassis IMU defines
 * only a session-local world frame.  Smooth chassis rotation is removed on the
 * chassis board, while the independent gimbal IMU is re-aligned from the
 * mechanical chain every 20 ms.  This is deliberately not a long-term heading
 * claim. */
static void short_session_bridge_test(void) {
    const float dt=.001f;
    /* Gravity fixes cloud-IMU roll/pitch locally; only the unobservable yaw
     * bias is aligned from the chassis pose plus local yaw encoder.  Injecting
     * unbounded roll/pitch drift here would contradict that contract and would
     * require the bridge to overwrite the trusted gravity direction. */
    const GVec3 cloud_bias_rate={0,0,.004f};
    GQuat alignment={1,0,0,0};
    float max_joint_position_error=0,max_joint_velocity_error=0;
    float max_cloud_alignment_error=0,max_common_frame_error=0;

    for(unsigned k=0;k<=10000;k++) {
        const float t=k*dt;
        const float base_yaw=.7f*sinf(.8f*t)+.18f*sinf(2.1f*t);
        const float base_rate=.56f*cosf(.8f*t)+.378f*cosf(2.1f*t);
        const float base_acc=-.448f*sinf(.8f*t)-.7938f*sinf(2.1f*t);
        const GQuat world_from_base=grotvec(gv(0,0,base_yaw));
        const GAim fixed_world={{.35f,0,0},{.08f,0,0}};
        GAim joint;
        assert(gjoint_reference(gdirection_in_frame(gaim_direction(fixed_world),
            world_from_base,gv(0,0,base_rate),gv(0,0,base_acc)),&joint));
        const float expected_position=remainderf(.35f-base_yaw,6.28318530718f);
        max_joint_position_error=fmaxf(max_joint_position_error,
            fabsf(remainderf(joint.yaw.position-expected_position,6.28318530718f)));
        max_joint_velocity_error=fmaxf(max_joint_velocity_error,
            fabsf(joint.yaw.velocity+base_rate));
        assert(fabsf(joint.yaw.acceleration+base_acc)<2e-5f);

        /* A common short-term heading error rotates both the measured target
         * and base pose.  It therefore cancels in the local joint reference. */
        const float common_drift=.006f*t;
        const GQuat drift=grotvec(gv(0,0,common_drift));
        const GQuat reported_base=gmul(drift,world_from_base);
        GAim reported_world=fixed_world;
        reported_world.yaw.position+=common_drift;
        reported_world.yaw.velocity+=.006f;
        GAim drifted_joint;
        assert(gjoint_reference(gdirection_in_frame(gaim_direction(reported_world),
            reported_base,gv(0,0,base_rate+.006f),gv(0,0,base_acc)),&drifted_joint));
        max_common_frame_error=fmaxf(max_common_frame_error,
            fabsf(remainderf(drifted_joint.yaw.position-joint.yaw.position,6.28318530718f)));

        /* The second IMU has its own heading bias. Pose alignment is refreshed
         * from base pose + local yaw encoder at 50 Hz. Roll/pitch remain the
         * gravity-referenced cloud-IMU values. */
        const unsigned yaw_raw=(GIMBAL_YAW_ZERO+700U+(k/37U)%900U)&8191U;
        const float yaw=GimbalEncoderAngle(yaw_raw,GIMBAL_YAW_ZERO,GIMBAL_YAW_SIGN,
            GIMBAL_YAW_MOTOR_TO_JOINT_RATIO);
        const float pitch=.12f*sinf(.43f*t);
        const GQuat expected=gmul(world_from_base,gjoints(yaw,pitch));
        const GQuat independent_drift=grotvec(gscale(cloud_bias_rate,t));
        const GQuat raw_cloud=gmul(independent_drift,gmul(expected,GIMBAL_Q_PI));
        if(k%20U==0) {
            const GVec3 rv=grotation_vector(world_from_base);
            const GimbalPosePacket pose={{rv.x,rv.y,rv.z},(uint16_t)yaw_raw,0};
            const GimbalPoseSample sample={(uint32_t)(t*1e6f),raw_cloud,pitch};
            alignment=GimbalPoseAlignment(pose,sample);
        }
        const GQuat reconstructed=gmul(alignment,gmul(raw_cloud,gconj(GIMBAL_Q_PI)));
        max_cloud_alignment_error=fmaxf(max_cloud_alignment_error,
            quat_error(reconstructed,expected));
    }
    assert(max_joint_position_error<2e-6f);
    assert(max_joint_velocity_error<2e-6f);
    assert(max_common_frame_error<2e-6f);
    assert(max_cloud_alignment_error<1.5e-4f);
    printf("short-session bridge: base P/V errors %.3g/%.3g, common-frame %.3g, independent-IMU max %.3g rad\n",
        max_joint_position_error,max_joint_velocity_error,max_common_frame_error,
        max_cloud_alignment_error);
}
static void geometry_test(void) {
    YawLqrEsoParams_ResetToDefaults();
    YawAutoLqrEsoConfig_t production_defaults;
    YawLqrEsoParams_BuildConfig(&production_defaults);
    assert(fabsf(production_defaults.input_acceleration_rad_s2-
                 YAW_INPUT_ACCELERATION_RAD_S2)<1e-6f);
    assert(fabsf(production_defaults.b_damping_per_s-YAW_DAMPING_PER_S)<1e-6f);
    assert(fabsf(production_defaults.k_theta-YAW_LQR_K_THETA)<1e-6f);
    assert(fabsf(production_defaults.k_omega-YAW_LQR_K_OMEGA)<1e-6f);
    assert(fabsf(production_defaults.k_i-YAW_LQR_KI)<1e-6f);
    assert(fabsf(production_defaults.actuator_delay_s-YAW_ACTUATOR_DELAY_S)<1e-6f);
    assert(GimbalImuPhysicalSampleAgeUs(10000U,8000U)==
        2000U+GIMBAL_IMU_GROUP_DELAY_US);
    assert(production_defaults.alpha_ff_mode==0U); /* direct acceleration FF; no causal filter phase lag */
    assert(fabsf(production_defaults.eso_comp_limit_drive-
                 YAW_ESO_COMP_LIMIT_DRIVE)<1e-6f);
    /* The diagnostic 25000-code normalization preserves the accepted old
     * physical +/-16384 maximum: 79.345703125 * 16384/25000 == 52 rad/s^2. */
    assert(fabsf(production_defaults.input_acceleration_rad_s2*
                 production_defaults.torque_max_drive-52.0f)<1e-5f);
    /* Negative motor voltage produced positive IMU yaw in the 20261112 trace.
     * World drive has a separate measured direction calibration. Test
     * both command and committed-command conversions so the observer cannot
     * silently use the opposite input from the motor. */
    assert(GimbalYawDriveToMotor(-.4f,GIMBAL_LINK_WORLD,GIMBAL_YAW_SIGN)==.4f);
    assert(GimbalYawMotorToDrive(.4f,GIMBAL_LINK_WORLD,GIMBAL_YAW_SIGN)==-.4f);
    assert(GimbalYawDriveToMotor(-.4f,GIMBAL_LINK_JOINT,GIMBAL_YAW_SIGN)==.4f);
    assert(GimbalYawMotorToDrive(.4f,GIMBAL_LINK_JOINT,GIMBAL_YAW_SIGN)==-.4f);
    for(int turns=-10;turns<=10;turns++) {
        GAim a={{6.26573201466f+turns*6.28318530718f,.7f,-2.0f},{0}};
        GimbalAimPacket packet=GimbalAimPacketFromAim(a,GIMBAL_LINK_WORLD);
        float received=packet.yaw_position_q/(float)GIMBAL_POSITION_SCALE;
        assert(fabsf(gnear(received,6.3006386f)-6.26573201466f)<.00006f);
        assert(fabsf(packet.yaw_velocity_q/(float)GIMBAL_VELOCITY_SCALE-.7f)<.001f);
        const float boundary_degrees[]={359,1,179,-179,-1,361,-361,719};
        for(unsigned i=0;i<sizeof(boundary_degrees)/sizeof(boundary_degrees[0]);i++) {
            float angle=boundary_degrees[i]*.0174532925199f;
            GAim multi={{angle+turns*6.28318530718f,.7f,-2.0f},{0}};
            GimbalAimPacket encoded=GimbalAimPacketFromAim(multi,GIMBAL_LINK_WORLD);
            float decoded=encoded.yaw_position_q/(float)GIMBAL_POSITION_SCALE;
            float restored=gnear(decoded,angle+.03f);
            assert(fabsf(restored-angle)<.00006f);
        }
    }
    /* External PVA is world-frame regardless of the manual right-switch
     * selection.  Only a locally generated manual/free command is joint. */
    /* Visual mode is not selectable at all: its production path is a literal
     * GIMBAL_LINK_WORLD.  Only local/manual commands use this selector. */
    assert(GimbalManualLinkMode(0U)==GIMBAL_LINK_WORLD);
    assert(GimbalManualLinkMode(1U)==GIMBAL_LINK_JOINT);
    GAxis clipped=GimbalBoundAxis((GAxis){1,2,3},-.5f,.5f);
    assert(clipped.position==.5f && clipped.velocity==0 && clipped.acceleration==0);
    clipped=GimbalBoundAxis((GAxis){.5f,-2,3},-.5f,.5f);
    assert(clipped.velocity==-2 && clipped.acceleration==3);
    GimbalAimPacket bad_aim=aim_packet(0,0,0,0,0,0,99);
    assert(!GimbalAimPacketValid(bad_aim));
    GimbalPosePacket bad_pose={{NAN,0,0},0,0};assert(!GimbalPosePacketValid(bad_pose));
    bad_pose=(GimbalPosePacket){{0,0,0},8192,0};assert(!GimbalPosePacketValid(bad_pose));
    GAim invalid;
    assert(!gjoint_reference((GDirection){gv(NAN,0,0),gv(0,0,0),gv(0,0,0)},&invalid));
    assert(!gjoint_reference((GDirection){gv(1,0,0),gv(NAN,0,0),gv(0,0,0)},&invalid));
    double max_v=0,max_a=0;
    for(int k=0;k<1000;k++) {
        float t=k*.013f;
        GAim target={{.7f*sinf(t),2*cosf(t),3*sinf(2*t)},
                     {.3f*cosf(t),.4f*sinf(t),.8f*cosf(2*t)}};
        GQuat q=grotvec(gv(.2f*sinf(t),.3f*cosf(t),.7f*sinf(3*t)));
        GVec3 w=gv(.3f*cosf(t),.4f*sinf(t),1.2f*cosf(2*t));
        GVec3 a=gv(.2f*sinf(t),.5f*cosf(t),.7f*sinf(2*t));
        GAim joint;
        assert(gjoint_reference(gdirection_in_frame(gaim_direction(target),q,w,a),&joint));
        double before[2],center[2],after[2],h=1e-4;
        angles_at(target,q,w,a,-h,before);angles_at(target,q,w,a,0,center);angles_at(target,q,w,a,h,after);
        GAxis axes[2]={joint.yaw,joint.pitch};
        for(unsigned i=0;i<2;i++) {
            double velocity=(after[i]-before[i])/(2*h);
            double acceleration=(after[i]-2*center[i]+before[i])/(h*h);
            max_v=fmax(max_v,fabs(axes[i].velocity-velocity));
            max_a=fmax(max_a,fabs(axes[i].acceleration-acceleration));
            assert(fabs(axes[i].position-center[i])<2e-6);
            assert(fabs(axes[i].velocity-velocity)<1e-5);
            assert(fabs(axes[i].acceleration-acceleration)<1e-4);
        }
        /* Pitch must not depend on the current yaw error, including a target
         * behind or sideways during acquisition. Measured joint acceleration
         * cancels the same physical joint contribution in local gyro alpha. */
        const float yp=3.1f*sinf(t), pp=.5f*cosf(t),yv=2*cosf(t),pv=.7f*sinf(t);
        const float ya=3*sinf(t),pa=2*cosf(t),sp=sinf(pp),cp=cosf(pp);
        GVec3 wp=gv(sp*yv,-pv,cp*yv);
        GVec3 ap=gv(cp*pv*yv+sp*ya,-pa,-sp*pv*yv+cp*ya);
        GAxis pr=gpitch_reference(gdirection_in_frame(gaim_direction(target),gjoints(yp,pp),wp,ap),
            (GAxis){pp,pv,pa});
        assert(fabsf(pr.position-target.pitch.position)<2e-6f);
        assert(fabsf(pr.velocity-target.pitch.velocity)<1e-5f);
        assert(fabsf(pr.acceleration-target.pitch.acceleration)<2e-5f);
        /* The pose wire stores three rotation coordinates, not a reduced-
         * precision quaternion. Check rotations across the pi branch too. */
        GQuat original=grotvec(gv(3.3f*sinf(t),2.4f*cosf(t),2.9f*sinf(2*t)));
        GVec3 rv=grotation_vector(original);
        GQuat roundtrip=grotvec(rv);
        float dot=original.w*roundtrip.w+original.x*roundtrip.x+
                  original.y*roundtrip.y+original.z*roundtrip.z;
        assert(1-fabsf(dot)<1e-6f);
        GimbalPosePacket pose={{rv.x,rv.y,rv.z},7242,0};
        float jy=GimbalEncoderAngle(pose.yaw_encoder,GIMBAL_YAW_ZERO,GIMBAL_YAW_SIGN,
            GIMBAL_YAW_MOTOR_TO_JOINT_RATIO);
        GQuat expected=gmul(original,gjoints(jy,pp));
        GQuat drift=grotvec(gv(.1f,.05f,.8f));
        GimbalPoseSample observed={0,gmul(drift,gmul(expected,GIMBAL_Q_PI)),pp};
        GQuat aligned=gmul(GimbalPoseAlignment(pose,observed),
            gmul(observed.imu,gconj(GIMBAL_Q_PI)));
        /* Alignment may correct heading only; preserve IMU gravity even if
         * the joint pitch or chassis attitude disagrees with the IMU. */
        GVec3 gravity_before=grot(gmul(observed.imu,gconj(GIMBAL_Q_PI)),gv(1,0,0));
        GVec3 after_alignment=grot(aligned,gv(1,0,0));
        GVec3 heading_target=grot(gmul(original,gjoints(jy,0)),gv(1,0,0));
        assert(fabsf(gravity_before.z-after_alignment.z)<1e-6f);
        assert(fabsf(remainderf(atan2f(after_alignment.y,after_alignment.x)-
            atan2f(heading_target.y,heading_target.x),6.28318530718f))<2e-5f);
    }
    GimbalReference r={{{1,2,3},{.1f,.2f,.3f}},0xfffffff0U,GIMBAL_LINK_WORLD};
    GAim after=GimbalReferenceAt(r,0x10U);
    assert(fabsf(after.yaw.position-(1+2*32e-6f))<1e-6f);
    after=GimbalReferenceAt(r,r.epoch_us+30001);
    assert(after.yaw.velocity==0 && after.yaw.acceleration==0);
    assert(GimbalReferenceFresh(r,r.epoch_us+30000));
    assert(!GimbalReferenceFresh(r,r.epoch_us+30001));
    const float endpoint=1+2*.02f+1.5f*.02f*.02f+(2+3*.02f)*.01f;
    assert(fabsf(after.yaw.position-endpoint)<1e-6f);
    GimbalAimPacket aged=aim_packet(1,2,3,0,0,0,GIMBAL_LINK_WORLD);
    aged.sample_age_us=40000;
    const uint32_t apply=1000+40000+GIMBAL_FIRST_FRAME_DELAY_US;
    GimbalReference original=GimbalReferenceFromPacket(aged,apply);
    after=GimbalReferenceAt(original,apply);
    assert(after.yaw.position==1 && after.yaw.velocity==2 && after.yaw.acceleration==3);
    after=GimbalReferenceAt(original,apply+30001);
    assert(after.yaw.velocity==0 && after.yaw.acceleration==0);
    assert(fabsf(after.yaw.position-endpoint)<1e-6f);
    GimbalJoint joint={0};
    GimbalJointUpdate(&joint,8190,0,1,1,2,.001f);
    float previous=joint.axis.position;
    GimbalJointUpdate(&joint,2,0,1,1,2,.001f);
    assert(fabsf(joint.axis.position-previous-4*GIMBAL_RAD_PER_ECD)<1e-6f);
    GimbalJoint scaled={0};
    GimbalJointUpdate(&scaled,100,0,1,.75f,2,.001f);
    assert(fabsf(scaled.axis.position-75*GIMBAL_RAD_PER_ECD)<1e-6f);
    assert(fabsf(scaled.axis.velocity-1.5f)<1e-6f);
    GimbalJoint sampled={0};
    GimbalJointUpdateTimed(&sampled,10,0,1,1,1,1,1000,1100);
    GimbalJointUpdateTimed(&sampled,11,0,1,1,1.004f,2,3000,3100);
    assert(fabsf(sampled.axis.acceleration-2)<1e-4f); /* 2 ms, not 1 ms. */
    const float sample_position=sampled.sample.position;
    GimbalJointUpdateTimed(&sampled,11,0,1,1,1.004f,2,3000,4100);
    assert(fabsf(sampled.axis.acceleration-2)<1e-4f);
    assert(fabsf(sampled.axis.position-sample_position-1.004f*.0011f)<1e-6f);
    GimbalJointUpdateTimed(&sampled,11,0,1,1,1.004f,2,3000,
        3000+GIMBAL_MOTOR_FEEDBACK_TIMEOUT_US+1000000U);
    assert(fabsf(sampled.axis.position-sample_position-
        1.004f*GIMBAL_MOTOR_FEEDBACK_TIMEOUT_US*1e-6f)<1e-6f);
    assert(sampled.axis.velocity==0 && sampled.axis.acceleration==0);
    /* Pitch feedback compensation uses the effective motor sample epoch, not
     * the CAN receipt epoch. Exercise a nonzero calibration independently of
     * the current external default (which remains zero until measured). */
    GimbalJoint pitch_delayed={0};
    const uint32_t pitch_rx_us=9000U,test_feedback_delay_us=2500U;
    GimbalJointUpdateTimed(&pitch_delayed,20,0,1,1,2,1,
        pitch_rx_us-test_feedback_delay_us,10000U);
    assert(fabsf(pitch_delayed.axis.position-pitch_delayed.sample.position-
        2*.0035f)<1e-6f);
    GimbalPoseHistory history={0};
    GimbalPoseRecord(&history,0xfffffff0U,(GQuat){1,0,0,0},.1f);
    GimbalPoseRecord(&history,0x10U,(GQuat){-1,0,0,0},.2f);
    GimbalPoseSample sample;
    assert(GimbalPoseAt(&history,0,&sample));
    assert(fabsf(sample.pitch-.15f)<1e-6f && fabsf(sample.imu.w-1)<1e-6f);
    assert(!GimbalPoseAt(&history,0xffffff00U,&sample));
    printf("1000 tilted/moving-frame PVA cases: max velocity error %.3g rad/s, acceleration %.3g rad/s2\n",max_v,max_a);
}

/* One packet through the complete board-to-board path.  The source values use
 * the legacy SP boundary (pitch-down positive), while both boards use the
 * internal pitch-up/world-direction convention.  This deliberately includes
 * a mailbox wait and all four CAN fragments: the chassis must recover the
 * original SP epoch instead of restarting the PVA at CAN receipt. */
static void exercise_local_controllers(GAim world_aim,float time_s) {
    const GQuat world_from_base=grotvec(gv(.04f*sinf(.7f*time_s),
        -.03f*cosf(.4f*time_s),.35f*sinf(.6f*time_s)));
    const GVec3 base_omega=gv(.028f*cosf(.7f*time_s),
        .012f*sinf(.4f*time_s),.21f*cosf(.6f*time_s));
    const GVec3 base_alpha=gv(-.0196f*sinf(.7f*time_s),
        .0048f*cosf(.4f*time_s),-.126f*sinf(.6f*time_s));
    GAim yaw_joint;
    assert(gjoint_reference(gdirection_in_frame(gaim_direction(world_aim),
        world_from_base,base_omega,base_alpha),&yaw_joint));

    const float measured_pitch=.11f+.04f*sinf(.5f*time_s);
    const GQuat world_from_pitch=gmul(world_from_base,gjoints(.21f,measured_pitch));
    const GDirection pitch_local=gdirection_in_frame(gaim_direction(world_aim),
        world_from_pitch,gv(.02f,.3f,.6f),gv(.1f,-.2f,.2f));
    const GAxis pitch_joint=gpitch_reference(pitch_local,(GAxis){measured_pitch,.3f,-.2f});

    YawAutoLqrEso_t yaw_controller;
    YawAutoLqrEsoConfig_t yaw_config;
    YawAutoLqrEsoOutput_t yaw_output;
    YawAutoLqrEso_Init(&yaw_controller);
    YawLqrEsoParams_BuildConfig(&yaw_config);
    const YawAutoLqrEsoReference_t yaw_ref={yaw_joint.yaw.position,
        yaw_joint.yaw.velocity,yaw_joint.yaw.acceleration};
    const YawAutoLqrEsoFeedback_t yaw_feedback={.theta_rad=yaw_joint.yaw.position-.01f,
        .omega_rad_s=yaw_joint.yaw.velocity-.02f,.feedback_ok=1,.generation=1};
    YawAutoLqrEso_Calc(&yaw_controller,&yaw_config,&yaw_feedback,&yaw_ref,.001f,&yaw_output);
    assert(isfinite(yaw_output.tau_cmd_drive));

    PitchLqiController pitch_controller;
    PitchLqiReset(&pitch_controller);
    const PitchLqiConfig pitch_config={
        .k_theta_current_per_rad=300000,.k_omega_current_per_rad_s=12000,
        .integral_limit_rad_s=.2,.integral_output_limit_current=1500,
        .gravity_sin_current=-9848.0775,.gravity_cos_current=-1736.4818,
        .direction_blend_rad_s=.3,.stribeck_velocity_rad_s=.2,
        .output_limit_current=12000,.eso_b0_rad_s2_per_current=.005,
        .eso_bandwidth_rad_s=30,.eso_comp_gain=1,.eso_limit_current=1500,
        .actuator_delay_s=.0026f};
    const float pitch_output=PitchLqiCalculateFrame(&pitch_controller,&pitch_config,
        pitch_joint.position,pitch_joint.velocity,pitch_joint.acceleration,
        measured_pitch,.3f,.001f,world_aim.pitch.position);
    assert(isfinite(pitch_output));
    const unsigned attempted=pitch_controller.input_history.count;
    PitchLqiCommitEnqueue(&pitch_controller,&pitch_config,0,0);
    assert(pitch_controller.input_history.count==attempted-1 && pitch_controller.output_current==0);

    /* A pose already outside a software limit must remain actively
     * recoverable. The limit clips only the requested target; it must not
     * disable control or preserve an outward command. */
    PitchLqiConfig recovery=pitch_config;
    recovery.gravity_sin_current=recovery.gravity_cos_current=0;
    recovery.gravity_bias_current=0;
    recovery.friction_up_current=recovery.friction_down_current=0;
    recovery.static_friction_up_current=recovery.static_friction_down_current=0;
    recovery.eso_comp_gain=0;
    PitchLqiReset(&pitch_controller);
    GAxis safe=GimbalBoundAxis((GAxis){GIMBAL_PITCH_MAX_RAD+.2f,1,1},
        GIMBAL_PITCH_MIN_RAD,GIMBAL_PITCH_MAX_RAD);
    assert(safe.position==GIMBAL_PITCH_MAX_RAD && safe.velocity==0 && safe.acceleration==0);
    assert(PitchLqiCalculateFrame(&pitch_controller,&recovery,safe.position,0,0,
        GIMBAL_PITCH_MAX_RAD+.1f,0,.001f,0)<0);
    PitchLqiReset(&pitch_controller);
    safe=GimbalBoundAxis((GAxis){GIMBAL_PITCH_MIN_RAD-.2f,-1,-1},
        GIMBAL_PITCH_MIN_RAD,GIMBAL_PITCH_MAX_RAD);
    assert(safe.position==GIMBAL_PITCH_MIN_RAD && safe.velocity==0 && safe.acceleration==0);
    assert(PitchLqiCalculateFrame(&pitch_controller,&recovery,safe.position,0,0,
        GIMBAL_PITCH_MIN_RAD-.1f,0,.001f,0)>0);
}

static void trajectory_chain_test(CANCommInstance *cloud,CANCommInstance *chassis,
                                  const char *path,uint32_t start_us) {
    FILE *file=fopen(path,"r");assert(file);
    char line[512];assert(fgets(line,sizeof(line),file));
    float t,y,yv,ya,p,pv,pa,first_t=0;unsigned rows=0,last_generation=chassis->rx_generation;
    GimbalReference final_reference={0};
    while(fgets(line,sizeof(line),file)) {
        assert(sscanf(line,"%f,%f,%f,%f,%f,%f,%f",&t,&y,&yv,&ya,&p,&pv,&pa)==7);
        if(!rows)first_t=t;
        const uint32_t epoch=start_us+(uint32_t)lroundf((t-first_t)*1e6f);
        GimbalAimPacket packet=aim_packet(y,yv,ya,p,pv,pa,GIMBAL_LINK_WORLD);
        wire_count=0;clock_us=epoch+300U;
        CANCommSendStamped(cloud,&packet,epoch,offsetof(GimbalAimPacket,sample_age_us));
        mailbox_budget=3;CANCommService();
        clock_us+=1000U;mailbox_budget=3;CANCommService();
        assert(wire_count==3);
        /* One incomplete command exercises automatic recovery on the next
         * ordinary 20 ms command without a reset or recovery handshake. */
        if(rows==75)deliver(chassis,0,1);else deliver(chassis,0,3);
        if(rows!=75) {
            GimbalAimPacket received;uint32_t first_us,complete_us;
            const uint32_t generation=CANCommSnapshot(chassis,&received,&first_us,&complete_us);
            assert(generation==last_generation+1U);last_generation=generation;
            const uint32_t apply_us=clock_us;
            final_reference=GimbalReferenceFromPacket(received,apply_us);
            assert(final_reference.epoch_us==apply_us);
            exercise_local_controllers(GimbalReferenceAt(final_reference,apply_us+5000U),t-first_t);
        }
        rows++;
    }
    fclose(file);assert(rows==199);
    const GAim held=GimbalReferenceAt(final_reference,final_reference.epoch_us+120000U);
    assert(held.yaw.velocity==0&&held.yaw.acceleration==0&&
           held.pitch.velocity==0&&held.pitch.acceleration==0);
}

/* Source receipts and the 1 kHz task have independent phases. Unlike the old
 * per-row test, the service runs continuously between SP frames. */
static void phase_sweep_test(CANCommInstance *cloud,CANCommInstance *chassis,
                            const char *path,uint32_t start_us) {
    FILE *file=fopen(path,"r");assert(file);
    char line[512];assert(fgets(line,sizeof(line),file));
    GAim rows[220];unsigned count=0;
    float t,y,yv,ya,p,pv,pa;
    while(fgets(line,sizeof(line),file)) {
        assert(sscanf(line,"%f,%f,%f,%f,%f,%f,%f",&t,&y,&yv,&ya,&p,&pv,&pa)==7);
        rows[count++]=(GAim){{y,yv,ya},{p,pv,pa}};
    }
    fclose(file);assert(count==199);
    uint32_t max_receive_age=0,max_running_age=0;
    float max_p_jump=0,max_v_jump=0;
    unsigned packets=0;
    for(unsigned phase=0;phase<20;phase++) {
        const uint32_t base=start_us+phase*5000000U;
        GimbalAimPublisher publisher={0};
        GimbalReference current={0};
        uint32_t seen=chassis->rx_generation;
        unsigned received=0;
        for(uint32_t tick=0;tick<4000000U;tick+=1000U) {
            clock_us=base+tick;
            const uint32_t offset=phase*1000U+123U;
            if(tick>=offset) {
                const unsigned index=(tick-offset)/20000U;
                if(index<count) {
                    const uint32_t epoch=base+offset+index*20000U;
                    if(GimbalAimShouldPublish(&publisher,epoch,clock_us,GIMBAL_LINK_WORLD,1,1)) {
                        const GAim a=rows[index];
                        GimbalAimPacket packet=GimbalAimPacketFromAim(a,GIMBAL_LINK_WORLD);
                        CANCommSendStamped(cloud,&packet,epoch,offsetof(GimbalAimPacket,sample_age_us));
                    }
                }
            }
            wire_count=0;mailbox_budget=3;CANCommService();deliver(chassis,0,wire_count);
            GimbalAimPacket packet;uint32_t first,complete;
            const uint32_t generation=CANCommSnapshot(chassis,&packet,&first,&complete);
            if(generation!=seen) {
                GimbalReference next=GimbalReferenceFromPacket(packet,clock_us);
                const uint32_t age=complete-first;
                if(age>max_receive_age)max_receive_age=age;
                assert(age<=2135U);
                if(received) {
                    const GAim a=GimbalReferenceAt(current,complete),b=GimbalReferenceAt(next,complete);
                    max_p_jump=fmaxf(max_p_jump,fabsf(a.yaw.position-b.yaw.position));
                    max_v_jump=fmaxf(max_v_jump,fabsf(a.yaw.velocity-b.yaw.velocity));
                }
                current=next;seen=generation;received++;packets++;
            }
            if(received && received<count) {
                const uint32_t age=clock_us-current.epoch_us;
                if(age>max_running_age)max_running_age=age;
                assert(age<23000U);
            }
        }
        assert(received==count); /* No repeated old SP and no lost fresh source. */
    }
    printf("phase sweep %s: %u packets; receive-age max %u us, moving-source-age max %u us; residual handoff P/V %.6f deg / %.6f deg/s\n",
        path,packets,max_receive_age,max_running_age,max_p_jump*57.2957795f,max_v_jump*57.2957795f);
    GimbalAimPublisher manual={0};
    assert(GimbalAimShouldPublish(&manual,1,1,GIMBAL_LINK_JOINT,0,1));
    assert(!GimbalAimShouldPublish(&manual,2,1001,GIMBAL_LINK_JOINT,0,1));
    assert(GimbalAimShouldPublish(&manual,3,20001,GIMBAL_LINK_JOINT,0,1));
    assert(GimbalAimShouldPublish(&manual,3,21001,GIMBAL_LINK_DISABLED,0,1));
    GimbalAimPublisher hold={0};
    assert(GimbalAimShouldPublish(&hold,10,100,GIMBAL_LINK_WORLD,1,1));
    assert(!GimbalAimShouldPublish(&hold,10,20100,GIMBAL_LINK_WORLD,1,1));
    assert(GimbalAimShouldPublish(&hold,10,30100,GIMBAL_LINK_WORLD,1,0));
    assert(!GimbalAimShouldPublish(&hold,10,50100,GIMBAL_LINK_WORLD,1,0));
}

static void integrated_chain_test(int argc,char **argv) {
    typedef struct __attribute__((packed)) {
        uint8_t head[2],mode;
        float yaw,yaw_vel,yaw_acc,pitch,pitch_vel,pitch_acc;
        uint16_t crc;
    } SpCommand;
    _Static_assert(sizeof(SpCommand)==29,"SP command ABI");

    const uint32_t sp_epoch=1000000U;
    const SpCommand sp={{'S','P'},1,.55f,1.2f,-3.0f,-.18f,-.25f,.4f,0};
    const uint32_t cloud_now=sp_epoch+7000U;
    const GimbalReference cloud_reference={
        {{sp.yaw,sp.yaw_vel,sp.yaw_acc},{-sp.pitch,-sp.pitch_vel,-sp.pitch_acc}},
        cloud_now,GIMBAL_LINK_WORLD};
    const GAim cloud_now_aim=GimbalReferenceAt(cloud_reference,cloud_now);
    assert(fabsf(cloud_now_aim.pitch.position-.18f)<1e-6f);

    GimbalAimPacket packet=aim_packet(sp.yaw,sp.yaw_vel,sp.yaw_acc,
        -sp.pitch,-sp.pitch_vel,-sp.pitch_acc,GIMBAL_LINK_WORLD);
    CANComm_Init_Config_s cfg={.send_data_len=sizeof(packet),.recv_data_len=sizeof(packet)};
    cfg.can_config.tx_id=GIMBAL_AIM_ID;cfg.can_config.rx_id=GIMBAL_AIM_ID;
    CANCommInstance *cloud=CANCommInit(&cfg),*chassis=CANCommInit(&cfg);
    wire_count=0;clock_us=cloud_now;
    CANCommSendStamped(cloud,&packet,sp_epoch,offsetof(GimbalAimPacket,sample_age_us));
    mailbox_budget=3;CANCommService();
    clock_us+=1000U;mailbox_budget=3;CANCommService();
    assert(wire_count==3);
    deliver(chassis,0,wire_count);

    GimbalAimPacket received;uint32_t first_us,complete_us;
    assert(CANCommSnapshot(chassis,&received,&first_us,&complete_us)==1);
    const uint32_t apply_us=sp_epoch+23000U;
    const GimbalReference chassis_reference=GimbalReferenceFromPacket(received,apply_us);
    assert(chassis_reference.epoch_us==apply_us);
    assert(complete_us>=first_us);

    const GAim world_aim=GimbalReferenceAt(chassis_reference,apply_us);
    assert(fabsf(world_aim.yaw.position-sp.yaw)<1e-6f);
    exercise_local_controllers(world_aim,0.0f);

    /* A short broken envelope does not publish; the next complete packet
     * resumes without changing the recovered source epoch. */
    wire_count=0;clock_us=sp_epoch+40000U;
    set_packet_yaw(&packet,.9f);
    CANCommSendStamped(cloud,&packet,sp_epoch+40000U,offsetof(GimbalAimPacket,sample_age_us));
    mailbox_budget=1;CANCommService();
    deliver(chassis,0,1);
    assert(CANCommSnapshot(chassis,&received,&first_us,&complete_us)==1);
    clock_us=sp_epoch+70000U;mailbox_budget=3;CANCommService();
    wire_count=0;set_packet_yaw(&packet,1.1f);
    CANCommSendStamped(cloud,&packet,clock_us,offsetof(GimbalAimPacket,sample_age_us));
    mailbox_budget=3;CANCommService();clock_us+=1000U;mailbox_budget=3;CANCommService();
    assert(wire_count==3);deliver(chassis,0,3);
    assert(CANCommSnapshot(chassis,&received,&first_us,&complete_us)==2);
    assert(fabsf(packet_yaw(received)-1.1f)<1e-6f);
    assert(GimbalReferenceFromPacket(received,clock_us).epoch_us==clock_us);
    assert(argc==5);
    for(int i=1;i<argc;i++)
        trajectory_chain_test(cloud,chassis,argv[i],2000000U+(uint32_t)i*5000000U);
    for(int i=1;i<argc;i++)
        phase_sweep_test(cloud,chassis,argv[i],30000000U+(uint32_t)i*110000000U);
}

static void manual_pva_continuity_test(void) {
    GAxis state={0};
    for(int i=0;i<4;i++)state=GimbalManualPvaStep(state,100.0f,1000.0f,.005f);
    /* One 20 ms constant-A segment must land exactly on the state produced by
     * the four 200 Hz command updates. This is what the 50 Hz receiver sees. */
    assert(fabsf(state.position-.2f)<1e-6f);
    assert(fabsf(state.velocity-20.0f)<1e-6f);
    assert(fabsf(state.acceleration-1000.0f)<1e-6f);
    const float old_position=state.position,old_velocity=state.velocity;
    state=GimbalManualPvaStep(state,0.0f,1000.0f,.005f);
    assert(state.position>old_position);
    assert(state.velocity<old_velocity); /* release brakes instead of P stepping */
    assert(fabsf(state.position-(old_position+old_velocity*.005f+
        .5f*state.acceleration*.005f*.005f))<1e-6f);
}
int main(int argc,char **argv) {
    if(argc==2 && !strcmp(argv[1],"--geometry-only")) {
        geometry_test();puts("PASS: yaw multi-turn encoding, inverse drive mapping, gravity-preserving alignment");return 0;
    }
    transport_test();yaw_observation_test();timed_base_rate_test();geometry_test();short_session_bridge_test();manual_pva_continuity_test();integrated_chain_test(argc,argv);
    puts("PASS: application-scheduled AIM forwarding, SP boundary, world-to-local PVA, local controllers, independent receipt/task phases, finite mailboxes, interrupted-envelope recovery, CRC, stale age, clock wrap, pose history");
    return 0;
}
