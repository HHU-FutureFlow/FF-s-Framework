#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "can_comm.h"
#include "gimbal_local_control.h"
#include "sp_protocol.h"
#include "pitch_lqi_controller.h"
#include "pitch_lqi_config.h"
#include "bsp_dwt.h"
#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"

/* Pitch 直接电流 LQI：反馈、重力和加速度前馈在同一控制量中合成。
 * 重力余弦的相位共享，上/下行分别使用幅值和恒定偏置，用于表达摩擦、
 * 线束拖拽和非对称负载。换向时使用平滑混合，不引入电流阶跃。 */
/* ======================= Yaw 速度+加速度前馈 ==========================
 * 视觉端(SP)下发 yaw 角速度/角加速度, VisionAimSet 消费后写入
 * gimbal_cmd_send(Gimbal_Ctrl_Cmd_s), 经消息中心透传本任务, 组帧 0x350 发底盘:
 *   yaw_vel(deg/s)  -> 底盘 yaw 速度环前馈(SPEED_FEEDFORWARD);
 *   yaw_acc(rad/s^2) -> 底盘 yaw 电流前馈(CURRENT_FEEDFORWARD, 底盘侧乘 K_ACC_YAW).
 * 方向符号已在 VisionAimSet 消费口取反(VISION_YAW_SIGN), 此处仅做增益透传.
 * K_FF_YAW 已启用(纯透传 1.0): 视觉 SP 下发的 yaw_vel 经本增益后随 0x350
 *   送底盘板 LQR+ESO 的 ωr 前馈通道(yaw_auto_lqr_eso_controller.c).
 *   若实车出现跟随反向加剧/高频振荡, 先置 0 复核符号, 再小步试探
 *   (0.3 -> 0.6 -> 1.0) 重新标定.
 * ==================================================================== */
#define K_FF_YAW 1.0f   // yaw 速度前馈增益(纯透传, 已启用)

#ifndef DEG2RAD
#define DEG2RAD(deg) ((deg) * DEGREE_2_RAD) // 度 -> 弧度(复用 general_def.h 的 DEGREE_2_RAD)
#endif

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DJIMotorInstance *pitch_motor;
static DJI_Motor_Measure_s pitch_measurement;
/* Current bench has no usable pitch mechanics.  Keep yaw/PVA operational but
 * never energize pitch until this explicit gate is changed after repair. */
volatile uint8_t g_pitch_output_enable = 1;
/* Read-only calibration evidence. These do not enter control. */
volatile uint16_t dbg_pitch_encoder_raw;
volatile float dbg_pitch_imu_world_rad;

static CANCommInstance *yaw_can_comm;
static CANInstance *yaw_observation_can;
static GimbalYawObservationPacket yaw_observation_send;
static uint32_t yaw_observation_sample_us;
/* One-cycle yaw truth audit.  Sequence is odd while the producer writes and
 * even when every field belongs to the same GimbalTask iteration.  This is
 * diagnostic only: neither controller nor communication consumes it. */
typedef struct {
    uint32_t sequence,now_us,imu_sample_us,imu_age_us;
    float sampled_yaw_rad,advanced_yaw_rad;
    float sampled_velocity_rad_s,advanced_velocity_rad_s;
    float observation_packet_yaw_rad;
    uint8_t sampled_valid,advanced_valid;
    uint8_t reserved[2];
} GimbalYawTruthAudit;
volatile GimbalYawTruthAudit dbg_yaw_truth_audit;
volatile uint32_t dbg_yaw_observation_tx_age_us[256];
volatile uint32_t dbg_yaw_observation_tx_write,dbg_yaw_observation_tx_count;

//板间通信内容的缓存
static GimbalAimPacket yaw_cmd_send;
static uint32_t yaw_packet_sample_us;
static uint32_t yaw_source_epoch_us;
static uint8_t yaw_external_source,yaw_moving_epoch;
static GimbalReference reference;
static GimbalJoint local_pitch;
static GimbalPoseHistory pose_history;
static GQuat world_alignment={1,0,0,0};
static uint8_t alignment_ready;
static uint32_t consumed_sp_rx_us,first_sp_consume_us;
static uint8_t pitch_control_active;
static GAxis pitch_control_feedback;
/* RAM-only audit of the SP -> local reference handoff.  These fields make a
 * failed bench run attributable without changing the wire contract or control
 * result. */
volatile uint32_t dbg_pva_sp_generation,dbg_pva_sp_age_us;
volatile uint32_t dbg_pva_consumed_generation,dbg_pva_reference_epoch_us;
volatile uint8_t dbg_pva_sp_mode,dbg_pva_external_selected;
volatile uint8_t dbg_pva_fresh_sp,dbg_pva_vision_enabled,dbg_pva_command_active;

#include "gimbal_alignment_trace.h"
volatile GimbalAlignmentSample dbg_alignment_trace[GIMBAL_ALIGNMENT_CAPACITY];
volatile uint32_t dbg_alignment_enabled,dbg_alignment_count,dbg_alignment_full;
volatile uint32_t dbg_alignment_wait_motion=1;
volatile uint32_t dbg_alignment_arm=1;
static uint8_t alignment_trace_triggered;
static GAim alignment_trace_origin;

static void RecordAlignment(uint32_t now,uint32_t epoch,uint32_t first,uint32_t complete,
        uint32_t imu_us,uint32_t pitch_us,uint32_t flags,GimbalPosePacket pose,
        GimbalPoseSample history,GQuat before,GQuat after) {
    if(!dbg_alignment_enabled)return;
    if(dbg_alignment_arm){
        alignment_trace_origin=reference.aim;
        alignment_trace_triggered=!dbg_alignment_wait_motion;
        dbg_alignment_arm=0;
    }
    if(!alignment_trace_triggered){
        if(!memcmp(&alignment_trace_origin,&reference.aim,sizeof(GAim)))return;
        alignment_trace_triggered=1;
    }
    const uint32_t index=dbg_alignment_count;
    if(index>=GIMBAL_ALIGNMENT_CAPACITY){dbg_alignment_full=1;dbg_alignment_enabled=0;return;}
    GimbalAlignmentSample row;
    GimbalAlignmentSampleBuild(&row,index,now,epoch,first,complete,imu_us,pitch_us,
        flags,pose,history,before,after);
    dbg_alignment_trace[index]=row;
    __DMB();dbg_alignment_count=index+1;
    if(index+1==GIMBAL_ALIGNMENT_CAPACITY){dbg_alignment_full=1;dbg_alignment_enabled=0;}
}

/* Communication loss holds the last accepted reference. Only an explicit
 * source-off/mode-zero command clears it; selecting vision at boot does not arm. */
static uint8_t ExternalReferenceEnabled(uint8_t selected, uint8_t force_off,
                                        uint32_t generation, uint32_t age_us,
                                        uint8_t mode)
{
    static uint32_t consumed;
    static uint8_t enabled;
    if (!selected || force_off) enabled=0;
    else if (generation && generation!=consumed) {
        consumed=generation;
        if (mode==0) enabled=0;
        else if (mode<=3 && age_us<GIMBAL_EXTERNAL_COMMAND_TIMEOUT_US) enabled=1;
    }
    return enabled;
}

/* Source handoff reads the latest local receipt, not a delayed PubSub copy. */
int GimbalGetJointPose(float *yaw_rad,float *pitch_rad)
{
    if(!yaw_can_comm || !CANCommIsOnline(yaw_can_comm))return 0;
    GimbalPosePacket pose;uint32_t first,complete;
    if(!CANCommSnapshot(yaw_can_comm,&pose,&first,&complete) || !GimbalPosePacketValid(pose))return 0;
    *yaw_rad=GimbalEncoderAngle(pose.yaw_encoder,GIMBAL_YAW_ZERO,GIMBAL_YAW_SIGN,
        GIMBAL_YAW_MOTOR_TO_JOINT_RATIO);
    *pitch_rad=local_pitch.axis.position;
    return 1;
}

static uint16_t yaw_motor_single_round_angle;
static float yaw_joint_feedback_rad;


static struct { float q[4]; GAim aim; uint32_t sample_time_us; uint8_t valid; } world_feedback;
/* Upload-only local INS pose, available before the first chassis packet.
 * Never consumed by the controller or used to mark shared-W alignment ready. */
static struct { float q[4]; GAim aim; uint32_t sample_time_us; uint8_t valid; } capture_feedback;
static struct {
    float yaw_error,pitch_error;
    uint32_t generation;
    uint8_t valid;
} world_aim_error;
int GimbalGetWorldFeedback(float q[4],float *yaw,float *yaw_vel,float *pitch,float *pitch_vel,
                           uint32_t *sample_time_us) {
    if(!world_feedback.valid)return 0;
    for(unsigned i=0;i<4;i++)q[i]=world_feedback.q[i];
    *yaw=world_feedback.aim.yaw.position;
    *yaw_vel=world_feedback.aim.yaw.velocity;
    *pitch=world_feedback.aim.pitch.position;
    *pitch_vel=world_feedback.aim.pitch.velocity;
    if(sample_time_us)*sample_time_us=world_feedback.sample_time_us;
    return 1;
}

int GimbalGetUploadFeedback(float q[4],float *yaw,float *yaw_vel,float *pitch,float *pitch_vel,
                            uint32_t *sample_time_us)
{
    if(alignment_ready && GimbalGetWorldFeedback(q,yaw,yaw_vel,pitch,pitch_vel,sample_time_us))
        return 1;
    if(!capture_feedback.valid)return 0;
    for(unsigned i=0;i<4;i++)q[i]=capture_feedback.q[i];
    *yaw=capture_feedback.aim.yaw.position;
    *yaw_vel=capture_feedback.aim.yaw.velocity;
    *pitch=capture_feedback.aim.pitch.position;
    *pitch_vel=capture_feedback.aim.pitch.velocity;
    if(sample_time_us)*sample_time_us=capture_feedback.sample_time_us;
    return 2;
}

int GimbalGetWorldAimError(uint32_t *generation,float *yaw_error,float *pitch_error)
{
    if(!world_aim_error.valid)return 0;
    *generation=world_aim_error.generation;
    *yaw_error=world_aim_error.yaw_error;
    *pitch_error=world_aim_error.pitch_error;
    return 1;
}

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息


// Pitch outputs GM6020 voltage command codes; legacy field names say current. Gravity is angle-only; asymmetric
// friction is a separate speed/direction model so the two effects cannot be
// fitted into each other.
static PitchLqiController pitch_lqi;
static PitchLqiConfig pitch_lqi_config = PITCH_LQI_CONFIG_DEFAULTS;
static float pitch_lqi_current = 0.0f;

void PitchLqiSetPrimaryParams(float k_theta,
                              float k_omega,
                              float k_i,
                              float k_alpha,
                              float output_limit,
                              float integral_limit)
{
    pitch_lqi_config.k_theta_current_per_rad = k_theta;
    pitch_lqi_config.k_omega_current_per_rad_s = k_omega;
    pitch_lqi_config.k_i_current_per_rad_s = k_i;
    pitch_lqi_config.k_alpha_current_per_rad_s2 = k_alpha;
    pitch_lqi_config.output_limit_current = output_limit;
    pitch_lqi_config.integral_limit_rad_s = integral_limit;
}

void PitchLqiSetFeedforwardParams(float gravity_sin,
                                  float gravity_cos,
                                  float gravity_bias,
                                  float friction_up,
                                  float friction_down,
                                  float direction_blend)
{
    pitch_lqi_config.gravity_sin_current = gravity_sin;
    pitch_lqi_config.gravity_cos_current = gravity_cos;
    pitch_lqi_config.gravity_bias_current = gravity_bias;
    pitch_lqi_config.friction_up_current = friction_up;
    pitch_lqi_config.friction_down_current = friction_down;
    pitch_lqi_config.direction_blend_rad_s = direction_blend;
}

void PitchLqiSetLowSpeedParams(float static_friction_up,
                               float static_friction_down,
                               float stribeck_velocity,
                               float friction_intent_gain,
                               float integral_output_limit,
                               float output_slew)
{
    pitch_lqi_config.static_friction_up_current = static_friction_up;
    pitch_lqi_config.static_friction_down_current = static_friction_down;
    pitch_lqi_config.stribeck_velocity_rad_s = stribeck_velocity;
    pitch_lqi_config.friction_intent_gain = friction_intent_gain;
    pitch_lqi_config.integral_output_limit_current = integral_output_limit;
    pitch_lqi_config.output_slew_current_per_s = output_slew;
}

volatile uint32_t dbg_pitch_load_map_reject_count = 0U;
static float pending_load_map_theta0_rad;
static float pending_load_map_up0_current;
static float pending_load_map_down0_current;
static float pending_load_map_theta1_rad;
static float pending_load_map_up1_current;
static float pending_load_map_down1_current;
static uint8_t pending_load_map01_valid;

void PitchLqiSetLoadMap01(float theta0, float up0, float down0,
                          float theta1, float up1, float down1)
{
    /* Runtime calibration is transported as two SP frames.  Never let a
     * malformed first half destroy the last known-good table: the controller
     * would otherwise silently fall back to its legacy load model. */
    if (!isfinite(theta0) || !isfinite(up0) || !isfinite(down0) ||
        !isfinite(theta1) || !isfinite(up1) || !isfinite(down1) ||
        theta1 <= theta0) {
        pending_load_map01_valid = 0U;
        dbg_pitch_load_map_reject_count++;
        return;
    }
    pending_load_map_theta0_rad = theta0;
    pending_load_map_up0_current = up0;
    pending_load_map_down0_current = down0;
    pending_load_map_theta1_rad = theta1;
    pending_load_map_up1_current = up1;
    pending_load_map_down1_current = down1;
    pending_load_map01_valid = 1U;
}

void PitchLqiSetLoadMap2(float theta2, float up2, float down2,
                         float count, float reserved0, float reserved1)
{
    (void)reserved0;
    (void)reserved1;
    const int point_count = (int)(count + 0.5f);
    if (!isfinite(theta2) || !isfinite(up2) || !isfinite(down2) ||
        !isfinite(count) || !pending_load_map01_valid ||
        point_count < 2 || point_count > 3 ||
        (point_count == 3 &&
         theta2 <= pending_load_map_theta1_rad)) {
        pending_load_map01_valid = 0U;
        dbg_pitch_load_map_reject_count++;
        return;
    }
    /* Commit both transport frames together.  Until this point the active
     * controller table remains entirely unchanged. */
    pitch_lqi_config.load_map_theta0_rad = pending_load_map_theta0_rad;
    pitch_lqi_config.load_map_up0_current = pending_load_map_up0_current;
    pitch_lqi_config.load_map_down0_current = pending_load_map_down0_current;
    pitch_lqi_config.load_map_theta1_rad = pending_load_map_theta1_rad;
    pitch_lqi_config.load_map_up1_current = pending_load_map_up1_current;
    pitch_lqi_config.load_map_down1_current = pending_load_map_down1_current;
    pitch_lqi_config.load_map_theta2_rad = theta2;
    pitch_lqi_config.load_map_up2_current = up2;
    pitch_lqi_config.load_map_down2_current = down2;
    /* Write the enable/count last so a partially received pair of bench
     * frames cannot activate a half-updated table. */
    pitch_lqi_config.load_map_count = (float)point_count;
    pending_load_map01_valid = 0U;
}

// 视觉端以 50 Hz 下发 PVA，电机任务以 200 Hz 执行。收到新帧后在板端按
// 匀加速度模型连续展开参考，避免把连续轨迹退化成 20 ms 一次的位置阶跃。
static float pitch_pva_acc_rad_s2 = 0.0f;
static float pitch_pva_ref_deg = 0.0f;
static float pitch_pva_ref_omega_rad_s = 0.0f;


// ------------------- VarScope 调试观测变量 -------------------
// VarScope 不支持观察指针与结构体成员, 故用独立全局变量桥接,
// 供重力补偿 K 标定采样(角度-稳态控制量)使用; 标定结束后可整段删除。
volatile float dbg_pitch_angle = 0.0f; // IMU 解算的 pitch 角(度, 抬头为正)
volatile float dbg_pitch_gyro = 0.0f;  // pitch 轴角速度(rad/s)
volatile float dbg_pitch_out = 0.0f;   // pitch 串级末端输出(控制量计数, 限幅前)
volatile float dbg_yaw_angle = 0.0f;   // yaw 相对角(底盘回传 yaw_feedback_recv.yaw_angle, 度)
volatile float dbg_pitch_ref = 0.0f;   // pitch 参考角(限幅后 gimbal_cmd_recv.pitch, 度)
volatile float dbg_pitch_lqi_gravity = 0.0f;
volatile float dbg_pitch_lqi_friction = 0.0f;
volatile float dbg_pitch_lqi_feedback = 0.0f;
volatile float dbg_pitch_lqi_blend = 0.0f;
volatile uint8_t dbg_pitch_lqi_integral_frozen = 0U;
volatile uint8_t dbg_pitch_lqi_output_limited = 0U;
volatile uint8_t dbg_pitch_lqi_slew_limited = 0U;
volatile uint32_t dbg_yaw_can_tx_count = 0U;
volatile uint32_t dbg_yaw_can_feedback_valid_count = 0U;
volatile uint32_t dbg_sp_to_pva_consume_us = 0U;
volatile uint64_t dbg_pitch_reference_time_us = 0U;
volatile uint64_t dbg_yaw_can_send_time_us = 0U;
volatile float dbg_pitch_eso_current;
volatile float dbg_pitch_eso_disturbance_rad_s2;

#define PITCH_DAP_TRACE_CAPACITY 480U
typedef struct
{
    uint32_t sequence;
    uint32_t sample_time_us_low;
    uint32_t sp_rx_time_us_low;
    uint32_t sp_consume_time_us_low;
    float ref_theta_rad;
    float ref_omega_rad_s;
    float ref_alpha_rad_s2;
    float fb_theta_rad;
    float fb_omega_rad_s;
    float error_rad;
    float current_code;
    float gravity_code;
    float friction_code;
    float feedback_code;
    float measured_current_code;
    float encoder_theta_rad;
    float encoder_omega_rad_s;
    float accel_x_m_s2;
    float accel_y_m_s2;
    float accel_z_m_s2;
    float accel_norm_m_s2;
    float gyro_x_rad_s;
    float gyro_y_rad_s;
    float gyro_z_rad_s;
    float gyro_bias_x_rad_s;
    float gyro_bias_y_rad_s;
    float chi_square;
    float adaptive_gain;
    uint8_t enabled;
    uint8_t output_limited;
    uint8_t integral_frozen;
    uint8_t slew_limited;
    uint8_t imu_stable;
    uint8_t imu_converged;
    uint8_t reserved[2];
} PitchDapTraceSample_t;

__attribute__((section(".ccmram"), used))
volatile PitchDapTraceSample_t dbg_pitch_dap_trace[PITCH_DAP_TRACE_CAPACITY];
volatile uint32_t dbg_pitch_dap_trace_write;
volatile uint32_t dbg_pitch_dap_trace_count;
volatile uint32_t dbg_pitch_dap_trace_sequence;
volatile uint32_t dbg_pitch_dap_trace_enabled = 1U;
volatile uint32_t dbg_pitch_dap_trace_stream;
/* RAM-only automatic jitter evidence.  Keep the newest samples until four
 * alternating high-pass velocity-residual crossings occur within 250 ms,
 * then retain 1.2 s after the trigger and freeze for DAP extraction. */
volatile uint32_t dbg_pitch_jitter_capture_enabled = 1U;
volatile uint32_t dbg_pitch_jitter_capture_state;
volatile uint32_t dbg_pitch_jitter_event_count;
volatile uint32_t dbg_pitch_jitter_trigger_sequence;
volatile uint32_t dbg_pitch_jitter_trigger_time_us;
volatile uint32_t dbg_pitch_jitter_trigger_reason;
volatile float dbg_pitch_jitter_velocity_threshold_rad_s = 0.08f;
static float pitch_jitter_velocity_lowpass;
static float pitch_jitter_reference_lowpass;
static int8_t pitch_jitter_last_sign;
static int8_t pitch_jitter_reference_last_sign;
static uint8_t pitch_jitter_crossings;
static uint8_t pitch_jitter_reference_crossings;
static uint32_t pitch_jitter_window_start_us;
static uint32_t pitch_jitter_reference_window_start_us;
static uint32_t pitch_jitter_post_samples;
static uint8_t pitch_dap_trace_previous_enabled;
static uint8_t pitch_trace_divider;

/* Diagnostic build: retain every 1 kHz pitch-control sample so a visible
 * high-frequency oscillation cannot alias into the normal 100 Hz trace.  The
 * ring remains RAM-only and freezes automatically; no serial/DAP traffic is
 * generated while control is running. */
#define PITCH_DAP_TRACE_DIVIDER 1U

static void UpdatePitchJitterCapture(const PitchDapTraceSample_t *sample)
{
    if (dbg_pitch_jitter_capture_enabled == 0U ||
        dbg_pitch_dap_trace_stream != 0U || sample->enabled == 0U)
        return;
    if (dbg_pitch_jitter_capture_state == 1U)
    {
        if (pitch_jitter_post_samples > 0U)
            pitch_jitter_post_samples--;
        if (pitch_jitter_post_samples == 0U)
        {
            dbg_pitch_jitter_capture_state = 2U;
            dbg_pitch_dap_trace_enabled = 0U;
        }
        return;
    }
    if (dbg_pitch_jitter_capture_state != 0U)
        return;

    const float residual = sample->fb_omega_rad_s - sample->ref_omega_rad_s;
    pitch_jitter_velocity_lowpass += 0.20f *
        (residual - pitch_jitter_velocity_lowpass);
    const float highpass = residual - pitch_jitter_velocity_lowpass;
    const float threshold = dbg_pitch_jitter_velocity_threshold_rad_s;
    const uint32_t now = sample->sample_time_us_low;
    if (fabsf(highpass) > threshold)
    {
        const int8_t sign = highpass > 0.0f ? 1 : -1;
        if (pitch_jitter_last_sign != 0 && sign != pitch_jitter_last_sign)
        {
            if (pitch_jitter_window_start_us == 0U ||
                now - pitch_jitter_window_start_us > 250000U)
            {
                pitch_jitter_window_start_us = now;
                pitch_jitter_crossings = 1U;
            }
            else if (pitch_jitter_crossings < 255U)
                pitch_jitter_crossings++;
        }
        pitch_jitter_last_sign = sign;
    }

    pitch_jitter_reference_lowpass += 0.20f *
        (sample->ref_omega_rad_s - pitch_jitter_reference_lowpass);
    const float reference_highpass =
        sample->ref_omega_rad_s - pitch_jitter_reference_lowpass;
    if (fabsf(reference_highpass) > threshold)
    {
        const int8_t sign = reference_highpass > 0.0f ? 1 : -1;
        if (pitch_jitter_reference_last_sign != 0 &&
            sign != pitch_jitter_reference_last_sign)
        {
            if (pitch_jitter_reference_window_start_us == 0U ||
                now - pitch_jitter_reference_window_start_us > 250000U)
            {
                pitch_jitter_reference_window_start_us = now;
                pitch_jitter_reference_crossings = 1U;
            }
            else if (pitch_jitter_reference_crossings < 255U)
                pitch_jitter_reference_crossings++;
        }
        pitch_jitter_reference_last_sign = sign;
    }

    const uint32_t reason =
        (pitch_jitter_crossings >= 4U ? 1U : 0U) |
        (pitch_jitter_reference_crossings >= 4U ? 2U : 0U);
    if (reason != 0U)
    {
        dbg_pitch_jitter_capture_state = 1U;
        dbg_pitch_jitter_event_count++;
        dbg_pitch_jitter_trigger_sequence = sample->sequence;
        dbg_pitch_jitter_trigger_time_us = now;
        dbg_pitch_jitter_trigger_reason = reason;
        pitch_jitter_post_samples = 120U; /* 100 Hz trace, 1.2 seconds. */
    }
}

static void RecordPitchDapTrace(const INS_KinematicSample *imu)
{
    if (dbg_pitch_dap_trace_enabled == 0U)
    {
        pitch_dap_trace_previous_enabled = 0U;
        pitch_trace_divider = 0U;
        return;
    }
    /* Normal frozen captures arm while disabled and start on the exact control
     * cycle that pitch is enabled.  A host-requested live stream is also an
     * explicit diagnostic mode: while output is disabled it records the local
     * barrel IMU and encoder so a hand-motion check does not depend on CAN1. */
    const uint8_t manual_diagnostic =
        (pitch_control_active == 0U && dbg_pitch_dap_trace_stream != 0U);
    if (pitch_control_active == 0U && manual_diagnostic == 0U)
    {
        pitch_dap_trace_previous_enabled = 0U;
        pitch_trace_divider = 0U;
        return;
    }
    if (pitch_dap_trace_previous_enabled == 0U)
    {
        dbg_pitch_dap_trace_write = 0U;
        dbg_pitch_dap_trace_count = 0U;
        dbg_pitch_dap_trace_sequence = 0U;
        pitch_dap_trace_previous_enabled = 1U;
        pitch_jitter_velocity_lowpass = 0.0f;
        pitch_jitter_reference_lowpass = 0.0f;
        pitch_jitter_last_sign = 0;
        pitch_jitter_reference_last_sign = 0;
        pitch_jitter_crossings = 0U;
        pitch_jitter_reference_crossings = 0U;
        pitch_jitter_window_start_us = 0U;
        pitch_jitter_reference_window_start_us = 0U;
        pitch_jitter_post_samples = 0U;
    }
    /* A short one-shot capture retains its beginning until the host reads it.
     * Slow USB draining must not overwrite the startup/control evidence. */
    if(dbg_pitch_dap_trace_stream==2U &&
       dbg_pitch_dap_trace_count>=PITCH_DAP_TRACE_CAPACITY)return;
    if (++pitch_trace_divider < PITCH_DAP_TRACE_DIVIDER)
        return;
    pitch_trace_divider = 0U;
    const uint32_t index = dbg_pitch_dap_trace_write;
    volatile PitchDapTraceSample_t *sample = &dbg_pitch_dap_trace[index];
    sample->sequence = dbg_pitch_dap_trace_sequence;
    sample->sample_time_us_low = (uint32_t)DWT_GetTimeline_us();
    sample->sp_rx_time_us_low = consumed_sp_rx_us;
    sample->sp_consume_time_us_low = first_sp_consume_us;
    sample->ref_theta_rad = pitch_pva_ref_deg * DEGREE_2_RAD;
    sample->ref_omega_rad_s = pitch_pva_ref_omega_rad_s;
    sample->ref_alpha_rad_s2 = pitch_pva_acc_rad_s2;
    float trace_theta = pitch_control_feedback.position;
    float trace_omega = pitch_control_feedback.velocity;
    if (manual_diagnostic)
    {
        const GQuat imu_q = {imu->q[0], imu->q[1], imu->q[2], imu->q[3]};
        const GQuat local_from_pitch = gmul(imu_q, gconj(GIMBAL_Q_PI));
        const GVec3 barrel = grot(local_from_pitch, gv(1, 0, 0));
        const GVec3 body_omega = grot(GIMBAL_Q_PI,
            gv(imu->gyro[0], imu->gyro[1], imu->gyro[2]));
        const GVec3 local_omega = grot(local_from_pitch, body_omega);
        GAim local_aim = {0};
        if (gjoint_reference((GDirection){barrel,
            gcross(local_omega, barrel), gv(0, 0, 0)}, &local_aim))
        {
            trace_theta = local_aim.pitch.position;
            trace_omega = local_aim.pitch.velocity;
        }
    }
    sample->fb_theta_rad = trace_theta;
    sample->fb_omega_rad_s = trace_omega;
    sample->error_rad = sample->ref_theta_rad - sample->fb_theta_rad;
    sample->current_code = pitch_lqi_current;
    sample->gravity_code = pitch_lqi.gravity_current;
    sample->friction_code = pitch_lqi.friction_current;
    sample->feedback_code = pitch_lqi.feedback_current;
    sample->measured_current_code = (float)pitch_motor->measure.real_current;
    sample->encoder_theta_rad = local_pitch.axis.position;
    sample->encoder_omega_rad_s = local_pitch.axis.velocity;
    sample->accel_x_m_s2 = imu->accel[0];
    sample->accel_y_m_s2 = imu->accel[1];
    sample->accel_z_m_s2 = imu->accel[2];
    sample->accel_norm_m_s2 = imu->accel_norm;
    sample->gyro_x_rad_s = imu->gyro[0];
    sample->gyro_y_rad_s = imu->gyro[1];
    sample->gyro_z_rad_s = imu->gyro[2];
    sample->gyro_bias_x_rad_s = imu->gyro_bias[0];
    sample->gyro_bias_y_rad_s = imu->gyro_bias[1];
    sample->chi_square = imu->chi_square;
    sample->adaptive_gain = imu->adaptive_gain;
    sample->enabled = pitch_control_active;
    sample->output_limited = pitch_lqi.output_limited;
    sample->integral_frozen = pitch_lqi.integral_frozen;
    sample->slew_limited = pitch_lqi.slew_limited;
    sample->imu_stable = imu->stable;
    sample->imu_converged = imu->converged;
    sample->reserved[0] = 0U;
    sample->reserved[1] = 0U;
    UpdatePitchJitterCapture((const PitchDapTraceSample_t *)sample);
    dbg_pitch_dap_trace_write = (index + 1U) % PITCH_DAP_TRACE_CAPACITY;
    if (dbg_pitch_dap_trace_count < PITCH_DAP_TRACE_CAPACITY)
        dbg_pitch_dap_trace_count++;
    __DMB();
    dbg_pitch_dap_trace_sequence++;
    if (dbg_pitch_dap_trace_count >= PITCH_DAP_TRACE_CAPACITY &&
        dbg_pitch_dap_trace_stream == 0U &&
        dbg_pitch_jitter_capture_enabled == 0U)
        dbg_pitch_dap_trace_enabled = 0U;
}

volatile uint32_t dbg_gimbal_boot_reset_flags;



void GimbalInit()
{   
    dbg_gimbal_boot_reset_flags=RCC->CSR;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    /* Do not initialize hardware here: RobotInit runs with interrupts masked.
     * A slow BMI088 power-up used to block USB CDC enumeration indefinitely,
     * which made a manual C-board restart appear necessary.  The INS task
     * initializes the sensor after the scheduler starts; the storage address
     * itself is stable and can be bound immediately. */
    gimba_IMU_data = INS_GetAttitudeStorage();
    
    // PITCH
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .current_feedforward_ptr = &pitch_lqi_current,
        },
        .controller_setting_init_config = {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = 0,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = CURRENT_FEEDFORWARD,
        },
        .motor_type = GM6020,
    };
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
   
    pitch_motor = DJIMotorInit(&pitch_config);
    PitchLqiReset(&pitch_lqi);


    CANComm_Init_Config_s yaw_comm_config = 
    {
    .can_config = 
    {
        .can_handle = &hcan1,
        .tx_id = GIMBAL_AIM_ID,
        .rx_id = GIMBAL_POSE_ID,
    },
    .send_data_len = sizeof(GimbalAimPacket),
    .recv_data_len = sizeof(GimbalPosePacket),
    };

    yaw_can_comm = CANCommInit(&yaw_comm_config);
    CAN_Init_Config_s observation_config={
        .can_handle=&hcan1,.tx_id=GIMBAL_YAW_OBSERVATION_ID,.rx_id=0x7feU};
    yaw_observation_can=CANRegister(&observation_config);


    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 1 kHz: local encoder feedback; only reference and base pose cross the link. */
void GimbalTask(void)
{
    SubGetMessage(gimbal_sub,&gimbal_cmd_recv);
    uint32_t motor_time_us;
    const uint32_t motor_generation=DJIMotorGetFeedback(pitch_motor,&pitch_measurement,&motor_time_us);
    if(motor_generation)dbg_pitch_encoder_raw=pitch_measurement.ecd;
    INS_KinematicSample imu;
    const uint32_t imu_generation=INS_GetKinematicSample(&imu);
    SP_VisionToGimbal_t sp;
    uint64_t sp_time;
    const uint32_t sp_generation=SPProtocolSnapshot(&sp,&sp_time);
    GimbalPosePacket pose;
    uint32_t first_us,complete_us;
    const uint32_t pose_generation=CANCommSnapshot(yaw_can_comm,&pose,&first_us,&complete_us);
    /* All input snapshots precede now. An IRQ/task may publish a newer sample
     * while we run; subtracting it from an earlier now would wrap the age. */
    const uint32_t now=(uint32_t)DWT_GetTimeline_us();
    static uint32_t previous_us;
    const float dt=previous_us?(now-previous_us)*1e-6f:.001f;
    previous_us=now;
    /* motor_time_us is CAN receipt. Subtract the separately calibratable
     * motor sample-to-C-board age, then propagate that sample to this 1 kHz
     * control instant inside GimbalJointUpdateTimed. */
    const uint32_t pitch_motor_sample_us=motor_time_us-
        GIMBAL_PITCH_MOTOR_FEEDBACK_DELAY_US;
    GimbalJointUpdateTimed(&local_pitch,pitch_measurement.ecd,GIMBAL_PITCH_ZERO,
        GIMBAL_PITCH_SIGN,GIMBAL_PITCH_MOTOR_TO_JOINT_RATIO,pitch_measurement.speed_aps*DEGREE_2_RAD,
        motor_generation,pitch_motor_sample_us,now);
    if(!imu_generation)return; /* INS has not yet published its first complete sample. */
    /* QuaternionEKF stays close to unit length but is not bit-exactly unit.
     * grot() assumes a unit quaternion, while gadvance() normalizes its output.
     * Normalize once at the boundary so the raw observation and advanced
     * feedback cannot acquire different yaw offsets from the same sample. */
    GQuat raw_imu_sample=gunit((GQuat){imu.q[0],imu.q[1],imu.q[2],imu.q[3]});
    GQuat raw_imu=raw_imu_sample;
    /* The quaternion represents the sensor's physical sample, not the later
     * acquisition-complete timestamp.  Apply the same group-delay correction
     * used by the remote yaw observation before using it for local pitch,
     * host feedback, or pose alignment. */
    raw_imu=gadvance(raw_imu,gv(imu.gyro[0],imu.gyro[1],imu.gyro[2]),
        GimbalImuPhysicalSampleAgeUs(now,imu.time_us)*1e-6f);
    GimbalPoseRecord(&pose_history,now,raw_imu,local_pitch.axis.position);
    static uint32_t consumed_pose_generation;
    if(pose_generation!=consumed_pose_generation) {
        GimbalPoseSample sample={0};
        const GQuat before=world_alignment;
        const uint32_t epoch=first_us-pose.sample_age_us-GIMBAL_FIRST_FRAME_DELAY_US;
        uint32_t flags=GimbalPosePacketValid(pose)?1U:0U;
        if(alignment_ready)flags|=4U;
        /* Establish the arbitrary gimbal-IMU world origin once. Re-aligning it
         * from the chassis every 20 ms would move the feedback coordinate under
         * an external PVA that was generated from that same IMU. */
        /* Keep the diagnostic sample tied to the pose packet epoch even after
         * the one-time world alignment has been established.  Previously the
         * history lookup only ran during initial alignment, so later trace
         * rows contained a zero quaternion and could not audit IMU/mechanics. */
        if((flags&1U) && GimbalPoseAt(&pose_history,epoch,&sample)) {
            flags|=2U;
            if(!alignment_ready) {
                world_alignment=GimbalPoseAlignment(pose,sample);
                alignment_ready=1;
            }
        }
        RecordAlignment(now,epoch,first_us,complete_us,imu.time_us,motor_time_us,
            flags,pose,sample,before,world_alignment);
        consumed_pose_generation=pose_generation;
        if(GimbalPosePacketValid(pose)) {
            yaw_motor_single_round_angle=(uint16_t)(pose.yaw_encoder*(360.0f/8192.0f));
            yaw_joint_feedback_rad=GimbalEncoderAngle(pose.yaw_encoder,
                GIMBAL_YAW_ZERO,GIMBAL_YAW_SIGN,GIMBAL_YAW_MOTOR_TO_JOINT_RATIO);
            dbg_yaw_can_feedback_valid_count++;
        }
    }
    GQuat world_from_pitch=gmul(world_alignment,gmul(raw_imu,gconj(GIMBAL_Q_PI)));
    GVec3 omega=grot(GIMBAL_Q_PI,gv(imu.gyro[0],imu.gyro[1],imu.gyro[2]));
    /* Same timestamp/IMU mounting convention as the normal upload, but in the
     * local INS world. Publishing it does not enable any motor or alignment. */
    const GQuat local_from_pitch=gmul(raw_imu,gconj(GIMBAL_Q_PI));
    const GVec3 local_barrel=grot(local_from_pitch,gv(1,0,0));
    const GVec3 local_omega=grot(local_from_pitch,omega);
    GAim local_actual={0};
    capture_feedback.valid=0;
    if(gjoint_reference((GDirection){local_barrel,gcross(local_omega,local_barrel),gv(0,0,0)},
                        &local_actual)) {
        capture_feedback.q[0]=raw_imu.w;capture_feedback.q[1]=raw_imu.x;
        capture_feedback.q[2]=raw_imu.y;capture_feedback.q[3]=raw_imu.z;
        capture_feedback.aim=local_actual;
        capture_feedback.sample_time_us=now;
        capture_feedback.valid=1;
    }
    const GQuat sampled_world_from_pitch=gmul(world_alignment,
        gmul(raw_imu_sample,gconj(GIMBAL_Q_PI)));
    const GVec3 sampled_barrel=grot(sampled_world_from_pitch,gv(1,0,0));
    const GVec3 sampled_world_omega=grot(sampled_world_from_pitch,omega);
    GAim sampled_actual={0};
    const uint8_t sampled_actual_valid=gjoint_reference((GDirection){sampled_barrel,
       gcross(sampled_world_omega,sampled_barrel),gv(0,0,0)},&sampled_actual);
    if(sampled_actual_valid) {
        yaw_observation_send=(GimbalYawObservationPacket){
            GimbalQuantize(sampled_actual.yaw.position,GIMBAL_POSITION_SCALE),
            GimbalQuantize(sampled_actual.yaw.velocity,GIMBAL_VELOCITY_SCALE),0};
        yaw_observation_sample_us=imu.time_us;
    }
    static uint32_t consumed_sp;
    static float manual_yaw,manual_pitch;
    static uint8_t reference_ready,last_vision;
    const uint32_t sp_age=now-(uint32_t)sp_time;
    const uint8_t fresh_sp=sp_generation && sp_age<GIMBAL_EXTERNAL_COMMAND_TIMEOUT_US;
    const uint8_t vision=ExternalReferenceEnabled(gimbal_cmd_recv.external_pva,
        gimbal_cmd_recv.gimbal_mode==GIMBAL_ZERO_FORCE,sp_generation,sp_age,sp.mode);
    dbg_pva_sp_generation=sp_generation;
    dbg_pva_sp_age_us=sp_age;
    dbg_pva_sp_mode=sp.mode;
    dbg_pva_external_selected=gimbal_cmd_recv.external_pva;
    dbg_pva_fresh_sp=fresh_sp;
    dbg_pva_vision_enabled=vision;
    /* External SP/vision PVA is unconditionally world-frame.  The right
     * switch may choose a manual feedback mode, but can never reinterpret an
     * external command as joint-frame. */
    const uint8_t mode=gimbal_cmd_recv.external_pva?GIMBAL_LINK_WORLD:
        GimbalManualLinkMode(gimbal_cmd_recv.gimbal_mode==GIMBAL_FREE_MODE);
    if(vision && fresh_sp && sp.mode>0 && sp.mode<=3 &&
       (!last_vision || sp_generation!=consumed_sp || reference.mode!=mode)) {
        /* Legacy SP boundary: yaw CCW; pitch down. Internally all angles are SI,
         * yaw CCW and pitch up, independent of the old degree-valued cmd struct. */
        reference=(GimbalReference){
            {{sp.yaw,sp.yaw_vel,sp.yaw_acc},{-sp.pitch,-sp.pitch_vel,-sp.pitch_acc}},
            now,mode};
        consumed_sp=sp_generation;
        dbg_pva_consumed_generation=consumed_sp;
        consumed_sp_rx_us=(uint32_t)sp_time;first_sp_consume_us=now;
        gimbal_cmd_recv.pva_rx_time_us=sp_time;
        dbg_sp_to_pva_consume_us=now-(uint32_t)sp_time;
        reference_ready=1;
    } else if(!gimbal_cmd_recv.external_pva && (!reference_ready || last_vision ||
              reference.mode!=mode || manual_yaw!=gimbal_cmd_recv.yaw || manual_pitch!=gimbal_cmd_recv.pitch)) {
        reference=(GimbalReference){
            {{-gimbal_cmd_recv.yaw*DEGREE_2_RAD,
              -gimbal_cmd_recv.yaw_vel*DEGREE_2_RAD,-gimbal_cmd_recv.yaw_acc},
             {gimbal_cmd_recv.pitch*DEGREE_2_RAD,0,0}},now,mode};
        manual_yaw=gimbal_cmd_recv.yaw;
        manual_pitch=gimbal_cmd_recv.pitch;
        reference_ready=1;
    }
    last_vision=vision;
    const GAim aim=GimbalReferenceAt(reference,now);
    const uint8_t reference_fresh=!gimbal_cmd_recv.external_pva ||
        GimbalReferenceFresh(reference,now);
    const uint8_t command_active=reference_ready && reference_fresh &&
        (gimbal_cmd_recv.external_pva?vision:gimbal_cmd_recv.manual_origin_ready) && gimbal_cmd_recv.gimbal_mode!=GIMBAL_ZERO_FORCE &&
        (mode==GIMBAL_LINK_JOINT || alignment_ready);
    dbg_pva_reference_epoch_us=reference.epoch_us;
    dbg_pva_command_active=command_active;
    const uint8_t active=command_active && motor_generation &&
        (uint32_t)(now-motor_time_us)<GIMBAL_MOTOR_FEEDBACK_TIMEOUT_US;
    /* The host already compensated total downstream phase. Preserve the PVA
     * values and start this segment at local application; do not skip forward
     * by transport age. A downstream consumer likewise starts the unchanged
     * segment at its own application instant. */
    const uint8_t moving_epoch=(uint32_t)(now-reference.epoch_us)<=
        GIMBAL_PVA_HORIZON_US+GIMBAL_PVA_VELOCITY_GRACE_US;
    yaw_external_source=gimbal_cmd_recv.external_pva;
    /* A manual reference is periodically republished as a heartbeat.  It has
     * already been expanded to `now`, so stamp and serialize that current
     * state.  Reusing the original epoch made every unchanged manual command
     * exceed the 16-bit wire-age range after 65 ms and be discarded forever.
     * External PVA remains receipt-driven and preserves its original segment. */
    const GAim forwarded_aim=yaw_external_source?reference.aim:aim;
    yaw_cmd_send=GimbalAimPacketFromAim(forwarded_aim,
        command_active?mode:GIMBAL_LINK_DISABLED);
    yaw_packet_sample_us=yaw_external_source?reference.epoch_us:now;
    yaw_source_epoch_us=yaw_external_source?reference.epoch_us:now;
    yaw_moving_epoch=moving_epoch;
    GVec3 barrel=grot(world_from_pitch,gv(1,0,0));
    GVec3 world_omega=grot(world_from_pitch,omega);
    GDirection actual_direction={barrel,gcross(world_omega,barrel),gv(0,0,0)};
    GAim actual={0};
    const uint8_t actual_valid=alignment_ready && gjoint_reference(actual_direction,&actual);

    /* Freeze the two yaw paths before either is published.  In a correct
     * contract their position difference is only the causal IMU-age advance
     * implied by the measured angular rate. */
    dbg_yaw_truth_audit.sequence++;
    __DMB();
    dbg_yaw_truth_audit.now_us=now;
    dbg_yaw_truth_audit.imu_sample_us=imu.time_us;
    dbg_yaw_truth_audit.imu_age_us=GimbalImuPhysicalSampleAgeUs(now,imu.time_us);
    dbg_yaw_truth_audit.sampled_yaw_rad=sampled_actual.yaw.position;
    dbg_yaw_truth_audit.advanced_yaw_rad=actual.yaw.position;
    dbg_yaw_truth_audit.sampled_velocity_rad_s=sampled_actual.yaw.velocity;
    dbg_yaw_truth_audit.advanced_velocity_rad_s=actual.yaw.velocity;
    dbg_yaw_truth_audit.observation_packet_yaw_rad=
        yaw_observation_send.yaw_position_q/(float)GIMBAL_POSITION_SCALE;
    dbg_yaw_truth_audit.sampled_valid=sampled_actual_valid;
    dbg_yaw_truth_audit.advanced_valid=actual_valid;
    __DMB();
    dbg_yaw_truth_audit.sequence++;

    /* Fire gating consumes this exact controller reference, not a duplicate
     * 200 Hz reconstruction of the incoming PVA.  Invalidate before updating
     * the tuple so a preemption can only suppress a shot, never authorize one
     * from mixed epochs. */
    world_aim_error.valid=0;
    if(command_active && mode==GIMBAL_LINK_WORLD && actual_valid) {
        world_aim_error.yaw_error=
            remainderf(aim.yaw.position-actual.yaw.position,2.0f*PI);
        world_aim_error.pitch_error=aim.pitch.position-actual.pitch.position;
        world_aim_error.generation=consumed_sp;
        world_aim_error.valid=1;
    }

    /* External/world PVA belongs to the upper computer. Never rewrite it
     * using a motor-derived joint angle or local travel limits. */
    GAxis pitch_reference=aim.pitch;
    if(mode==GIMBAL_LINK_JOINT)
        pitch_reference=GimbalBoundAxis(aim.pitch,GIMBAL_PITCH_MIN_RAD,GIMBAL_PITCH_MAX_RAD);
    pitch_control_feedback=(mode==GIMBAL_LINK_WORLD && actual_valid)?
        actual.pitch:local_pitch.axis;
    pitch_pva_ref_deg=pitch_reference.position*RAD_2_DEGREE;
    pitch_pva_ref_omega_rad_s=pitch_reference.velocity;
    pitch_pva_acc_rad_s2=pitch_reference.acceleration;
    dbg_pitch_reference_time_us=now;
    static uint8_t previously_active;
    const uint8_t pitch_active=active && g_pitch_output_enable &&
        (mode==GIMBAL_LINK_JOINT || actual_valid);
    if(pitch_active) {
        /* Gravity and world-mode feedback use the same barrel-mounted IMU
         * orientation, so gyro drift correction cannot create two pitch truths. */
        float gravity_angle=atan2f(barrel.z,sqrtf(barrel.x*barrel.x+barrel.y*barrel.y));
        pitch_lqi_current=GIMBAL_PITCH_SIGN*PitchLqiCalculateFrame(&pitch_lqi,&pitch_lqi_config,
            pitch_reference.position,pitch_reference.velocity,pitch_reference.acceleration,
            pitch_control_feedback.position,pitch_control_feedback.velocity,dt,gravity_angle);
        DJIMotorEnable(pitch_motor);
    } else {
        if(previously_active)PitchLqiReset(&pitch_lqi);
        pitch_lqi_current=0;
        DJIMotorStop(pitch_motor);
    }
    previously_active=pitch_active;
    pitch_control_active=pitch_active;
    dbg_pitch_angle=pitch_control_feedback.position*RAD_2_DEGREE;
    dbg_pitch_gyro=pitch_control_feedback.velocity;
    dbg_pitch_out=pitch_lqi_current;
    dbg_pitch_ref=pitch_pva_ref_deg;
    dbg_pitch_lqi_gravity=pitch_lqi.gravity_current;
    dbg_pitch_lqi_friction=pitch_lqi.friction_current;
    dbg_pitch_lqi_feedback=pitch_lqi.feedback_current;
    dbg_pitch_eso_current=pitch_lqi.eso_current;
    RecordPitchDapTrace(&imu);
    world_feedback.valid=0;
    dbg_pitch_imu_world_rad=NAN;
    if(mode==GIMBAL_LINK_JOINT) {
        /* Joint-mode bench/degraded operation must not depend on the yaw-board
         * CAN link.  In this mode the host consumes local joint coordinates;
         * pitch therefore remains observable and controllable if CAN1 is
         * temporarily open-circuit.  Do not label this as world feedback. */
        world_feedback.q[0]=1.0f;world_feedback.q[1]=0.0f;
        world_feedback.q[2]=0.0f;world_feedback.q[3]=0.0f;
        world_feedback.aim.yaw.position=yaw_joint_feedback_rad;
        world_feedback.aim.yaw.velocity=0.0f;
        world_feedback.aim.yaw.acceleration=0.0f;
        world_feedback.aim.pitch=local_pitch.axis;
        world_feedback.sample_time_us=now;
        world_feedback.valid=1;
    } else if(sampled_actual_valid) {
        /* Publish the exact IMU sample consumed by the yaw observation link.
         * Its timestamp is the represented physical sample epoch.  The old
         * path published a locally advanced pose with a later timestamp while
         * yaw control consumed the raw sample, creating two yaw truths.  Host
         * interpolation, not an unreported second pose, handles the age. */
        GQuat sensor=gmul(sampled_world_from_pitch,GIMBAL_Q_PI);
        world_feedback.q[0]=sensor.w;world_feedback.q[1]=sensor.x;
        world_feedback.q[2]=sensor.y;world_feedback.q[3]=sensor.z;
        world_feedback.aim=sampled_actual;
        world_feedback.sample_time_us=imu.time_us-GIMBAL_IMU_GROUP_DELAY_US;
        dbg_pitch_imu_world_rad=sampled_actual.pitch.position;
        world_feedback.valid=1;
    }
    gimbal_feedback_data.gimbal_imu_data=*gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle=yaw_motor_single_round_angle;
    gimbal_feedback_data.pitch_motor_single_round_angle=pitch_motor->measure.angle_single_round;
    gimbal_feedback_data.yaw_joint_rad=yaw_joint_feedback_rad;
    gimbal_feedback_data.pitch_joint_rad=local_pitch.axis.position;
}

void GimbalMotorCommandCommitted(void)
{
    int16_t code;
    const uint8_t accepted=DJIMotorGetCommandEnqueue(pitch_motor,&code);
    PitchLqiCommitEnqueue(&pitch_lqi,&pitch_lqi_config,accepted,GIMBAL_PITCH_SIGN*(float)code);
}

void GimbalCommunicationTask(void)
{
    GimbalAimPacket snapshot;
    Gimbal_Upload_Data_s feedback;
    uint32_t sample_us,source_us;
    uint8_t external,moving;
    vTaskSuspendAll();
    snapshot=yaw_cmd_send;
    const GimbalYawObservationPacket observation_snapshot=yaw_observation_send;
    const uint32_t observation_sample_snapshot=yaw_observation_sample_us;
    sample_us=yaw_packet_sample_us;
    source_us=yaw_source_epoch_us;
    external=yaw_external_source;moving=yaw_moving_epoch;
    feedback=gimbal_feedback_data;
    xTaskResumeAll();
    CANCommTraceProducer(snapshot.mode,gimbal_cmd_recv.external_pva);
    const uint32_t now=(uint32_t)DWT_GetTimeline_us();
    static uint32_t observation_published_us;
    if(observation_sample_snapshot &&
       (uint32_t)(now-observation_published_us)>=GIMBAL_YAW_OBSERVATION_PERIOD_US) {
        GimbalYawObservationPacket observation=observation_snapshot;
        const uint32_t age=now-observation_sample_snapshot;
        if(age<=UINT16_MAX) {
            observation.sample_age_us=(uint16_t)age;
            CANSetDLC(yaw_observation_can,sizeof(observation));
            memcpy(yaw_observation_can->tx_buff,&observation,sizeof(observation));
            if(CANTransmit(yaw_observation_can,0.0f)) {
                dbg_yaw_observation_tx_age_us[dbg_yaw_observation_tx_write++&255U]=age;
                if(dbg_yaw_observation_tx_count<256U)dbg_yaw_observation_tx_count++;
                observation_published_us=now;
            }
        }
    }
    static GimbalAimPublisher publisher;
    if(GimbalAimShouldPublish(&publisher,source_us,now,snapshot.mode,external,moving))
        CANCommSendStamped(yaw_can_comm,&snapshot,sample_us,offsetof(GimbalAimPacket,sample_age_us));
    static uint32_t feedback_published_us;
    if((uint32_t)(now-feedback_published_us)>=GIMBAL_LINK_PERIOD_US) {
        PubPushMessage(gimbal_pub,&feedback);
        feedback_published_us=now;
    }
}
