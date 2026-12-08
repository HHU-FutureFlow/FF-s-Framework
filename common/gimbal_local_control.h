#ifndef GIMBAL_LOCAL_CONTROL_H
#define GIMBAL_LOCAL_CONTROL_H
#include "gimbal_link.h"
#include "gimbal_geometry_config.h"

/* Only local timestamps are compared. The wire carries age, not another clock. */
typedef struct { GAim aim; uint32_t epoch_us; uint8_t mode; } GimbalReference;
typedef struct {
    GAxis sample,axis;
    float diagnostic_acceleration;
    uint32_t sample_us,generation;
    uint8_t initialized;
} GimbalYawObservation;
static inline int GimbalAimPacketValid(GimbalAimPacket p) {
    return p.mode<=GIMBAL_LINK_JOINT;
}
/* Convert the controller's feedback-coordinate drive to motor voltage.
 * World direction is measured against gimbal IMU, independently of encoder
 * calibration. Apply the identical inverse map to the committed ESO input. */
static inline float GimbalYawDriveToMotor(float drive,uint8_t mode,float joint_sign) {
    return (mode==GIMBAL_LINK_WORLD?GIMBAL_YAW_WORLD_DRIVE_SIGN:joint_sign)*drive;
}
static inline float GimbalYawMotorToDrive(float motor,uint8_t mode,float joint_sign) {
    return (mode==GIMBAL_LINK_WORLD?GIMBAL_YAW_WORLD_DRIVE_SIGN:joint_sign)*motor;
}
enum { GIMBAL_POSITION_SCALE=10000, GIMBAL_VELOCITY_SCALE=1000,
       GIMBAL_ACCELERATION_SCALE=200 };
/* SP/vision PVA has one fixed contract: world coordinates.  Do not pass an
 * external/manual flag into this selector: keeping the visual path out of the
 * selector makes it impossible for a switch or a stale mode to reinterpret an
 * external packet as a joint-space command. */
static inline uint8_t GimbalManualLinkMode(uint8_t manual_joint_mode) {
    return manual_joint_mode ? GIMBAL_LINK_JOINT : GIMBAL_LINK_WORLD;
}
static inline int16_t GimbalQuantize(float value,float scale) {
    float scaled=value*scale;
    if(scaled>32767)scaled=32767;
    if(scaled<-32768)scaled=-32768;
    return (int16_t)(scaled+(scaled>=0?.5f:-.5f));
}
static inline GimbalAimPacket GimbalAimPacketFromAim(GAim a,uint8_t mode) {
    return (GimbalAimPacket){
        GimbalQuantize(remainderf(a.yaw.position,6.28318530718f),GIMBAL_POSITION_SCALE),
        GimbalQuantize(a.yaw.velocity,GIMBAL_VELOCITY_SCALE),
        GimbalQuantize(a.yaw.acceleration,GIMBAL_ACCELERATION_SCALE),
        GimbalQuantize(a.pitch.position,GIMBAL_POSITION_SCALE),
        GimbalQuantize(a.pitch.velocity,GIMBAL_VELOCITY_SCALE),
        GimbalQuantize(a.pitch.acceleration,GIMBAL_ACCELERATION_SCALE),0,mode};
}
static inline int GimbalPosePacketValid(GimbalPosePacket p) {
    const float x=p.chassis_rotation_vector[0],y=p.chassis_rotation_vector[1],z=p.chassis_rotation_vector[2];
    const float norm2=x*x+y*y+z*z;
    return p.yaw_encoder<8192U && isfinite(norm2) && norm2<=9.8700f;
}

/* The INS timestamp is acquisition-complete time.  The configured sensor
 * group delay places the represented physical sample earlier.  Local gimbal
 * consumers and the remote yaw-observation consumer must use this same age;
 * the latter receives it as packet age plus GIMBAL_IMU_GROUP_DELAY_US. */
static inline uint32_t GimbalImuPhysicalSampleAgeUs(uint32_t now_us,
                                                   uint32_t acquisition_us) {
    return (uint32_t)(now_us-acquisition_us)+GIMBAL_IMU_GROUP_DELAY_US;
}

/* Derivatives of a position clipped to its mechanical domain are zero while
 * outside that domain. Retaining outward feedforward would push into the stop. */
static inline GAxis GimbalBoundAxis(GAxis a,float minimum,float maximum) {
    if(a.position<minimum || (a.position==minimum &&
       (a.velocity<0 || (a.velocity==0 && a.acceleration<0))))return (GAxis){minimum,0,0};
    if(a.position>maximum || (a.position==maximum &&
       (a.velocity>0 || (a.velocity==0 && a.acceleration>0))))return (GAxis){maximum,0,0};
    return a;
}
typedef struct {
    GAxis axis,sample;
    uint32_t sample_us,generation;
    uint8_t initialized;
} GimbalJoint;

/* Build a continuous manual PVA from a velocity request. Position and
 * velocity remain continuous; acceleration may change at a command boundary.
 * Units are generic as long as all arguments use the same unit family. */
static inline GAxis GimbalManualPvaStep(GAxis state,float target_velocity,
        float max_acceleration,float dt) {
    if(!(dt>0) || !(max_acceleration>0))return state;
    float acceleration=(target_velocity-state.velocity)/dt;
    if(acceleration>max_acceleration)acceleration=max_acceleration;
    if(acceleration<-max_acceleration)acceleration=-max_acceleration;
    state.position+=state.velocity*dt+.5f*acceleration*dt*dt;
    state.velocity+=acceleration*dt;
    state.acceleration=acceleration;
    return state;
}

/* External PVA is forwarded on receipt, not on a second free-running 50 Hz
 * clock. Equal values with a new source epoch are still a new command.
 * Manual references retain one 50 Hz publisher; mode/end-of-motion changes
 * bypass that period. No heartbeat renews an old external acceleration. */
typedef struct {
    uint32_t source_us,sent_us;
    uint8_t initialized,mode,external,moving;
} GimbalAimPublisher;
static inline int GimbalAimShouldPublish(GimbalAimPublisher *p,uint32_t source_us,
        uint32_t now,uint8_t mode,uint8_t external,uint8_t moving) {
    const int changed=!p->initialized || mode!=p->mode || external!=p->external || moving!=p->moving;
    const int due=external?(source_us!=p->source_us):
        (uint32_t)(now-p->sent_us)>=GIMBAL_LINK_PERIOD_US;
    if(!changed && !due)return 0;
    *p=(GimbalAimPublisher){source_us,now,1,mode,external,moving};
    return 1;
}

static inline void GimbalJointUpdate(GimbalJoint *joint, unsigned encoder,
                                    unsigned zero, float sign, float ratio, float motor_speed,
                                    float dt) {
    float position=GimbalEncoderAngle(encoder,zero,sign,ratio);
    if(joint->initialized) position=gnear(position,joint->axis.position);
    const float velocity=sign*ratio*motor_speed;
    const float acceleration=joint->initialized?(velocity-joint->axis.velocity)/dt:0;
    joint->axis=(GAxis){position,velocity,acceleration};
    joint->initialized=1;
}
/* Derivatives use feedback sample intervals, not the control-task interval.
 * Re-reading a held RPM at 1 kHz must not create alternating 0/double-alpha.
 * Position is re-anchored to the encoder before advancing known RX age. */
static inline void GimbalJointUpdateTimed(GimbalJoint *joint,unsigned encoder,
        unsigned zero,float sign,float ratio,float motor_speed,uint32_t generation,
        uint32_t sample_us,uint32_t now) {
    if(!generation)return;
    if(generation!=joint->generation) {
        const uint32_t elapsed=sample_us-joint->sample_us;
        const uint8_t derivative=joint->initialized && elapsed!=0;
        GimbalJointUpdate(joint,encoder,zero,sign,ratio,motor_speed,
            derivative?elapsed*1e-6f:1.0f);
        if(!derivative)joint->axis.acceleration=0;
        joint->sample=joint->axis;
        joint->sample_us=sample_us;joint->generation=generation;
    }
    joint->axis=joint->sample;
    const uint32_t age_us=(uint32_t)(now-joint->sample_us);
    const uint32_t extrapolate_us=age_us<GIMBAL_MOTOR_FEEDBACK_TIMEOUT_US?
        age_us:GIMBAL_MOTOR_FEEDBACK_TIMEOUT_US;
    joint->axis.position+=joint->axis.velocity*extrapolate_us*1e-6f;
    if(age_us>=GIMBAL_MOTOR_FEEDBACK_TIMEOUT_US) {
        /* A held RPM is not evidence of continued motion.  Keep the last
         * bounded angle estimate but never integrate stale motor feedback
         * indefinitely or expose stale speed as current speed. */
        joint->axis.velocity=0;
        joint->axis.acceleration=0;
    }
}
/* The host planner already advanced the desired physical trajectory to the
 * configured downstream-response epoch.  Present the unchanged command
 * trajectory when this controller actually receives it.  Packet age remains
 * diagnostic and must never advance the command a second time. */
static inline GimbalReference GimbalReferenceFromPacket(GimbalAimPacket p,
                                                        uint32_t apply_us) {
    if(p.mode==GIMBAL_LINK_DISABLED)return (GimbalReference){.epoch_us=apply_us};
    return (GimbalReference){
        {{p.yaw_position_q/(float)GIMBAL_POSITION_SCALE,
          p.yaw_velocity_q/(float)GIMBAL_VELOCITY_SCALE,
          p.yaw_acceleration_q/(float)GIMBAL_ACCELERATION_SCALE},
         {p.pitch_position_q/(float)GIMBAL_POSITION_SCALE,
          p.pitch_velocity_q/(float)GIMBAL_VELOCITY_SCALE,
          p.pitch_acceleration_q/(float)GIMBAL_ACCELERATION_SCALE}},
        apply_us,p.mode};
}
/* Diagnostic only.  sample_age_us was frozen when the first CAN fragment was
 * enqueued.  Mapping that age onto the receiver's first-fragment timestamp
 * reconstructs the source epoch without synchronized board clocks.  This
 * epoch must never be used to advance the command reference. */
static inline uint32_t GimbalAimSourceEpochUs(GimbalAimPacket p,
                                              uint32_t first_receive_us) {
    return first_receive_us-(uint32_t)p.sample_age_us-
        GIMBAL_FIRST_FRAME_DELAY_US;
}
/* The gimbal IMU and the external PVA share the same yaw coordinate. The
 * packet carries elapsed producer time; CAN wire time and the configured IMU
 * group delay complete the effective sample epoch without synchronized clocks. */
static inline void GimbalYawObservationUpdate(GimbalYawObservation *state,
        GimbalYawObservationPacket packet,uint32_t receive_us,
        uint32_t generation,uint32_t now_us) {
    if(!generation)return;
    const uint32_t total_age=(uint32_t)packet.sample_age_us+
        GIMBAL_FIRST_FRAME_DELAY_US+GIMBAL_IMU_GROUP_DELAY_US;
    const uint32_t sample_us=receive_us-total_age;
    float position=packet.yaw_position_q/(float)GIMBAL_POSITION_SCALE;
    const float velocity=packet.yaw_velocity_q/(float)GIMBAL_VELOCITY_SCALE;
    if(state->initialized)position=gnear(position,state->axis.position);
    float diagnostic_acceleration=0;
    if(state->initialized && sample_us!=state->sample_us)
        diagnostic_acceleration=(velocity-state->sample.velocity)*1e6f/
            (uint32_t)(sample_us-state->sample_us);
    /* Adjacent gyro finite differences are a noisy diagnostic, not a plant
     * acceleration estimate.  The controller replays actual enqueued motor
     * inputs from this physical P/V anchor instead. */
    state->diagnostic_acceleration=diagnostic_acceleration;
    state->sample=(GAxis){position,velocity,0};
    state->sample_us=sample_us;state->generation=generation;state->initialized=1;
    state->axis=state->sample;
    const float age_s=(uint32_t)(now_us-sample_us)*1e-6f;
    state->axis.position+=state->axis.velocity*age_s;
}
static inline void GimbalYawObservationAdvance(GimbalYawObservation *state,uint32_t now_us) {
    if(!state->initialized)return;
    state->axis=state->sample;
    const float age_s=(uint32_t)(now_us-state->sample_us)*1e-6f;
    state->axis.position+=state->axis.velocity*age_s;
}
static inline int GimbalYawObservationFresh(const GimbalYawObservation *state,uint32_t now_us) {
    return state->initialized &&
        (uint32_t)(now_us-state->sample_us)<=GIMBAL_YAW_OBSERVATION_TIMEOUT_US;
}
static inline GAim GimbalReferenceAt(GimbalReference r,uint32_t now_us) {
    uint32_t elapsed=now_us-r.epoch_us;
    const uint32_t horizon=GIMBAL_PVA_HORIZON_US;
    GAim a=gaim_at(r.aim,(elapsed>horizon?horizon:elapsed)*1e-6f);
    if(elapsed>=horizon) {
        const uint32_t over=elapsed-horizon;
        const uint32_t coast=over>GIMBAL_PVA_VELOCITY_GRACE_US?
            GIMBAL_PVA_VELOCITY_GRACE_US:over;
        a.yaw.position+=a.yaw.velocity*coast*1e-6f;
        a.pitch.position+=a.pitch.velocity*coast*1e-6f;
        a.yaw.acceleration=a.pitch.acceleration=0;
        if(over>=GIMBAL_PVA_VELOCITY_GRACE_US)
            a.yaw.velocity=a.pitch.velocity=0;
    }
    return a;
}
/* A 20 ms external segment may coast at its endpoint velocity for at most
 * another 10 ms.  It is not a persistent lower-board target.  Manual joint
 * commands remain alive because their publisher sends a fresh packet every
 * 20 ms. */
static inline int GimbalReferenceFresh(GimbalReference r,uint32_t now_us) {
    return r.mode!=GIMBAL_LINK_DISABLED &&
        (uint32_t)(now_us-r.epoch_us)<=
        GIMBAL_PVA_HORIZON_US+GIMBAL_PVA_VELOCITY_GRACE_US;
}
/* 64 ms of local IMU/joint history aligns the 50 Hz base pose at its sample
 * epoch. No extrapolating a remote angular rate into either local feedback loop. */
#define GIMBAL_POSE_HISTORY 64U
typedef struct { uint32_t time_us; GQuat imu; float pitch; } GimbalPoseSample;
typedef struct {
    GimbalPoseSample samples[GIMBAL_POSE_HISTORY];
    unsigned next,count;
} GimbalPoseHistory;
static inline void GimbalPoseRecord(GimbalPoseHistory *h,uint32_t now,GQuat q,float pitch) {
    h->samples[h->next]=(GimbalPoseSample){now,q,pitch};
    h->next=(h->next+1U)%GIMBAL_POSE_HISTORY;
    if(h->count<GIMBAL_POSE_HISTORY)h->count++;
}
/* No matching history (startup or stale packet) is a data boundary, not a
 * reason to reset a controller. A later fresh pose can establish alignment. */
static inline int GimbalPoseAt(const GimbalPoseHistory *h,uint32_t epoch,GimbalPoseSample *out) {
    for(unsigned n=1;n<h->count;n++) {
        const GimbalPoseSample b=h->samples[(h->next+GIMBAL_POSE_HISTORY-n)%GIMBAL_POSE_HISTORY];
        const GimbalPoseSample a=h->samples[(h->next+GIMBAL_POSE_HISTORY-n-1U)%GIMBAL_POSE_HISTORY];
        const uint32_t span=b.time_us-a.time_us, offset=epoch-a.time_us;
        if(offset>span || !span)continue;
        const float t=(float)offset/span;
        float dot=a.imu.w*b.imu.w+a.imu.x*b.imu.x+a.imu.y*b.imu.y+a.imu.z*b.imu.z;
        const float s=dot<0?-1:1;
        *out=(GimbalPoseSample){epoch,
          gunit((GQuat){a.imu.w*(1-t)+s*b.imu.w*t,a.imu.x*(1-t)+s*b.imu.x*t,
                       a.imu.y*(1-t)+s*b.imu.y*t,a.imu.z*(1-t)+s*b.imu.z*t}),
          a.pitch+(b.pitch-a.pitch)*t};
        return 1;
    }
    return 0;
}
static inline GQuat GimbalPoseAlignment(GimbalPosePacket pose,GimbalPoseSample sample) {
    GQuat base=grotvec(gv(pose.chassis_rotation_vector[0],pose.chassis_rotation_vector[1],pose.chassis_rotation_vector[2]));
    float yaw=GimbalEncoderAngle(pose.yaw_encoder,GIMBAL_YAW_ZERO,GIMBAL_YAW_SIGN,
        GIMBAL_YAW_MOTOR_TO_JOINT_RATIO);
    /* IMU gravity fixes elevation. Align heading only: encoder pitch and
     * startup pose must never tilt that gravity frame or redefine pitch zero. */
    GQuat expected=gmul(base,gjoints(yaw,0));
    GQuat observed=gmul(sample.imu,gconj(GIMBAL_Q_PI));
    GVec3 expected_forward=grot(expected,gv(1,0,0));
    GVec3 observed_forward=grot(observed,gv(1,0,0));
    float heading=atan2f(expected_forward.y,expected_forward.x)-
        atan2f(observed_forward.y,observed_forward.x);
    return gjoints(heading,0);
}
#endif
