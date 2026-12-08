#include "gimbal.h"
#include "robot_def.h"
#include "yaw_auto_lqr_eso_controller.h"
#include "yaw_lqr_eso_params.h"
#include "yaw_lqr_eso_runtime_params.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "controller.h"
#include "bmi088.h"
#include "can_comm.h"
#include "gimbal_local_control.h"
#include "timed_rate_history.h"
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

static DJIMotorInstance *yaw_motor;
static DJI_Motor_Measure_s yaw_measurement;

static CANCommInstance *yaw_can_comm;
volatile uint32_t dbg_yaw_can_rx_valid_count;
volatile uint32_t dbg_yaw_can_rx_reused_count;
volatile uint64_t dbg_yaw_can_receive_time_us;
volatile uint64_t dbg_yaw_control_apply_time_us;
extern volatile uint32_t dbg_yaw_rx_last_time_us;
extern volatile uint32_t dbg_yaw_rx_complete;
volatile float dbg_yaw_prediction_theta_rad;
volatile float dbg_yaw_prediction_omega_rad_s;

static Yaw_Ctrl_Cmd_s yaw_cmd_recv; /* local debug view, never transmitted */
static GimbalReference world_reference;
static GimbalJoint local_yaw;
static GimbalPosePacket pose_send;
static CANInstance *yaw_observation_can;
static volatile GimbalYawObservationPacket yaw_observation_rx;
static volatile uint32_t yaw_observation_rx_us,yaw_observation_generation;
static GimbalYawObservation world_yaw_observation;
volatile uint32_t dbg_yaw_observation_rx_age_us[256];
volatile uint32_t dbg_yaw_observation_apply_age_us[256];
volatile uint32_t dbg_yaw_observation_rx_write,dbg_yaw_observation_rx_count;
volatile uint32_t dbg_aim_complete_to_apply_us[256];
volatile uint32_t dbg_aim_complete_to_apply_write,dbg_aim_complete_to_apply_count;
volatile uint32_t dbg_aim_source_to_apply_us[256];
volatile uint32_t dbg_aim_source_to_apply_write,dbg_aim_source_to_apply_count;
static void YawObservationRx(CANInstance *can)
{
    if(can->rx_len!=sizeof(GimbalYawObservationPacket))return;
    memcpy((void *)&yaw_observation_rx,can->rx_buff,sizeof(GimbalYawObservationPacket));
    yaw_observation_rx_us=(uint32_t)DWT_GetTimeline_us();
    __DMB();yaw_observation_generation++;
}
static uint32_t pose_sample_us;
static GQuat base_orientation;
static GVec3 base_omega,base_alpha;
static uint32_t base_imu_sample_us;
static TimedRateHistory base_yaw_rate_history;
/* Kept off until the timestamped short-horizon path passes offline and live
 * A/B validation.  This is an architecture switch, not a tuning parameter. */
volatile float dbg_yaw_base_motion_theta_delta_rad;
volatile float dbg_yaw_base_motion_omega_delta_rad_s;
static uint32_t consumed_generation;

static float yaw_speed_feedback_deg_per_sec;

/* ======================= Yaw LQR+ESO 控制(直通电压码) ========================
 * 原三路并联 PID(角度/速度/加速度)已废弃, 替换为 YAW_Auto_Controller 的
 * yaw_auto_lqr_eso_controller 算法链:
 *   视觉参考 θr/ωr/αr -> 前馈(J·αr + B·ωr + 库仑tanh) + LQR 反馈
 *   (k_theta·eθ + k_omega·eω + k_i·∫eθ) -> ESO 扰动补偿(门控) -> tau_meas
 *   偏置补偿 -> 软/硬限幅 -> tau_cmd_drive -> 0x1FF 电压码 SetRef 直通 GM6020
 *   (电机 close_loop_type=0 保持旁路 DJI 三环, feedforward_flag=0 不注入前馈).
 * 所有需调测参数以宏默认值集中在 yaw_lqr_eso_params.h, 运行时由 volatile
 * 全局变量(yaw_lqr_eso_runtime_params.c)承载, VarScope/EmberProbe 可在线改写,
 * 每控制周期 BuildConfig 组装后生效(免重编译); 宏仅作上电默认值.
 * 视觉量纲: yaw_ref(deg 累积域)/yaw_vel(deg/s)/yaw_acc(rad/s^2),
 *   与 yaw_angle(deg 累积域)/yaw_gyro(rad/s) 同为云台 IMU 域, 角度误差由
 *   gimbal 板最短弧处理, 本侧直接 deg->rad 即可(误差在 ±π 内).
 * ================================================================================== */
#define YAW_DEG2RAD(v)         ((v) * DEGREE_2_RAD) /* deg -> rad(复用 modules/general_def.h) */
/* GM6020 ID1--4 use the 0x1FF voltage-command contract.  Keep a conservative
 * 25000 working range inside the protocol's approximately +/-30000 range. */
#define YAW_CODE_FULL_SCALE    25000.0f
#define YAW_CODE_OUT_LIMIT     25000.0f

static float yaw_speed_ff;   // 已废弃: 仅作 speed_feedforward_ptr 指针占位(flag=0 不注入)
static float yaw_current_ff; // 已废弃: 仅作 current_feedforward_ptr 指针占位(flag=0 不注入)

// Yaw LQR+ESO 控制器实例(算法见 yaw_auto_lqr_eso_controller.c)
static YawAutoLqrEso_t        yaw_lqr_eso;
static YawAutoLqrEsoConfig_t  yaw_lqr_config;
static YawAutoLqrEsoOutput_t  yaw_lqr_eso_out;
static YawAutoLqrEsoReference_t yaw_lqr_eso_ref;
static YawAutoLqrEsoFeedback_t  yaw_lqr_eso_fb;

// 控制态标志: 上一拍是否处于"使能+控制模式"闭环(用于重使能时 Reset 控制器)
static uint8_t yaw_lqr_eso_armed = 0;

// omega 反馈一阶低通滤波状态(YAW_OMEGA_FB_SRC==2 时使用)

// Standalone debug symbols for VarScope.这里是为了调参临时创建的调试变量，方便Varscope监视。
volatile float yaw_debug_angle_pid_ref;
volatile float yaw_debug_angle_pid_measure;
volatile float yaw_debug_angle_pid_err;
volatile float yaw_debug_angle_pid_pout;
volatile float yaw_debug_angle_pid_iout;
volatile float yaw_debug_angle_pid_dout;
volatile float yaw_debug_angle_pid_output;
volatile float yaw_debug_speed_pid_ref;
volatile float yaw_debug_speed_pid_measure;
volatile float yaw_debug_speed_pid_err;
volatile float yaw_debug_speed_pid_pout;
volatile float yaw_debug_speed_pid_iout;
volatile float yaw_debug_speed_pid_dout;
volatile float yaw_debug_speed_pid_output;
volatile float yaw_debug_motor_speed_aps;
volatile float yaw_debug_motor_current;
volatile uint16_t yaw_debug_motor_ecd;
volatile float yaw_debug_motor_angle_single_round;
volatile float yaw_debug_motor_total_angle;
volatile float yaw_debug_gyro_deg_per_sec;

// Standalone debug symbols for VarScope (chassis yaw monitor)
volatile float dbg_yaw_cmd;   // yaw 命令量(底盘侧消费的目标角度), 单位 deg
volatile float dbg_yaw_angle; // yaw 电机实际角度, 单位 deg
volatile float dbg_yaw_gyro;  // yaw 角速度反馈 = 云台 IMU 陀螺角速度(经 0x350 yaw_gyro 下发, RAD_2_DEGREE 转 deg/s)
volatile float dbg_yaw_current; // yaw 电机实际电流(反馈采样值), 单位 0.1A
volatile float dbg_yaw_speed;   // yaw 电机实际角速度(编码器速度), 单位 deg/s

// Standalone debug symbols for VarScope: Yaw 三路并联 PID 观测
volatile float dbg_yaw_acc_fb;     // 角加速度反馈(微分+低通), rad/s^2
volatile float dbg_yaw_acc_raw;    // 角加速度微分原始值, rad/s^2
volatile float dbg_yaw_u_angle;    // 角度路 PID 输出(电流码)
volatile float dbg_yaw_u_speed;    // 速度路 PID 输出(电流码)
volatile float dbg_yaw_u_acc;      // 加速度路 PID 输出(电流码)
volatile float dbg_yaw_u_total;    // 三路叠加最终下发(电流码)

// Standalone debug symbols for VarScope: Yaw LQR+ESO 控制观测
volatile float dbg_yaw_lqr_ref_theta;     // 参考 θr(rad)
volatile float dbg_yaw_lqr_ref_omega;     // 参考 ωr(rad/s)
volatile float dbg_yaw_lqr_ref_alpha;     // 参考 αr(rad/s^2)
volatile float dbg_yaw_lqr_fb_theta;      // 反馈 θ(rad)
volatile float dbg_yaw_lqr_fb_omega;      // 反馈 ω(rad/s)
volatile float dbg_yaw_lqr_fb_tau_meas;   // 反馈 tau_meas(normalized drive, 电流×Kt)
volatile float dbg_yaw_lqr_e_theta;       // 角度误差 eθ(rad)
volatile float dbg_yaw_lqr_tau_ff;        // 前馈力矩(normalized drive)
volatile float dbg_yaw_alpha_ff_used_rad_s2;
volatile float dbg_yaw_alpha_ff_drive;
volatile float dbg_yaw_lqr_tau_lqr;       // LQR 合成力矩(normalized drive)
volatile float dbg_yaw_lqr_tau_eso;       // ESO 扰动补偿(normalized drive)
volatile float dbg_yaw_lqr_tau_bias;      // 偏置补偿(normalized drive)
volatile float dbg_yaw_lqr_tau_cmd;       // 最终力矩命令(normalized drive)
volatile float dbg_yaw_lqr_code;          // 最终下发电流码(SetRef 值)
volatile float dbg_yaw_lqr_eso_z1;        // ESO z1(角位置估计, rad)
volatile float dbg_yaw_lqr_eso_z2;        // ESO z2(角速度估计, rad/s)
volatile float dbg_yaw_lqr_eso_z3;        // ESO z3(归一化扰动)
volatile uint8_t dbg_yaw_lqr_eso_armed;   // 闭环控制态标志
/* Last fully reassembled AIM packet, retained only in local RAM.  These
 * fields add no CAN traffic and make an ABI/mode rejection diagnosable even
 * when the controller correctly refuses to arm. */
volatile uint32_t dbg_yaw_aim_invalid_count;
volatile uint32_t dbg_yaw_aim_last_mode;
volatile uint32_t dbg_yaw_aim_last_sample_age_us;
volatile int32_t dbg_yaw_aim_last_yaw_position_q;

/* DAP-Link board-local trace. Configurable 100/1000 Hz recording without
 * stopping the MCU or relying on the delayed vision feedback packet. It is
 * diagnostic-only: no value from this buffer is consumed by the controller. */
#define YAW_DAP_TRACE_CAPACITY 600U
typedef struct
{
    uint32_t sequence;
    uint32_t sample_time_us_low;
    uint32_t can_rx_time_us_low;
    uint32_t control_apply_time_us_low;
    float ref_theta_rad;
    float ref_omega_rad_s;
    float ref_alpha_rad_s2;
    float fb_theta_rad;
    float fb_omega_rad_s;
    float fb_current_raw;
    uint32_t reference_epoch_us_low;
    float tau_ff_drive;
    float tau_lqr_drive;
    float tau_eso_drive;
    float tau_cmd_drive;
    float control_code;
    uint32_t motor_rx_time_us_low;
    uint32_t motor_rx_generation;
    uint32_t motor_tx_submit_us_low;
    uint32_t motor_tx_complete_us_low;
    float motor_tx_code;
    int16_t raw_rpm,raw_current;
    uint16_t raw_encoder,motor_tx_generation;
    uint8_t enable;
    uint8_t mode;
    uint8_t can_online;
    uint8_t armed;
    float integral_torque_drive;
    float friction_torque_drive;
} YawDapTraceSample_t;

__attribute__((section(".ccmram"), used))
volatile YawDapTraceSample_t dbg_yaw_dap_trace[YAW_DAP_TRACE_CAPACITY];
volatile uint32_t dbg_yaw_dap_trace_write;
volatile uint32_t dbg_yaw_dap_trace_count;
volatile uint32_t dbg_yaw_dap_trace_sequence;
volatile uint32_t dbg_yaw_dap_trace_enabled = 1U;
volatile const uint32_t dbg_yaw_trace_schema=3U;
volatile uint32_t dbg_yaw_trace_period_us=5000U;
volatile uint32_t dbg_yaw_trace_delay_us;
volatile uint32_t dbg_yaw_trace_wait_motion;
/* Diagnostic-only field selection.  When enabled, the final two trace floats
 * carry chassis yaw rate and chassis yaw instead of integral/friction terms.
 * The controller never reads this flag, so the measurement cannot perturb the
 * 1 kHz control path or add CAN traffic. */
volatile uint32_t dbg_yaw_trace_base_motion;
/* Alternate diagnostic selection for the same two tail fields: the raw IMU
 * yaw velocity sample and the finite-difference acceleration used by the
 * age compensator.  Mutually exclusive with base-motion capture. */
volatile uint32_t dbg_yaw_trace_observation_motion;
/* Causal diagnostic mode reuses the otherwise-zero integral trace slot for
 * the ESO request before compensation limiting.  It never enters control. */
volatile uint32_t dbg_yaw_trace_causal;
volatile float dbg_yaw_observation_raw_omega_rad_s;
volatile float dbg_yaw_observation_raw_alpha_rad_s2;
static uint32_t yaw_trace_arm_us;
static GAim yaw_trace_armed_aim;
static uint32_t yaw_feedback_rx_us,yaw_feedback_generation;
/* Diagnostic streaming only: host drains the ring; controller never reads it. */
volatile uint32_t dbg_yaw_dap_trace_stream;
/* Always-on, RAM-only jitter evidence.  State 0 continuously retains the
 * newest samples.  Four alternating high-pass velocity-residual crossings in
 * 250 ms arm state 1; after one second of post-trigger data state 2 freezes
 * the ring for DAP extraction.  No printf, flash write, CAN frame or control
 * input is added. */
volatile uint32_t dbg_yaw_jitter_capture_enabled = 1U;
volatile uint32_t dbg_yaw_jitter_capture_state;
volatile uint32_t dbg_yaw_jitter_event_count;
volatile uint32_t dbg_yaw_jitter_trigger_sequence;
volatile uint32_t dbg_yaw_jitter_trigger_time_us;
volatile uint32_t dbg_yaw_jitter_trigger_reason;
volatile float dbg_yaw_jitter_velocity_threshold_rad_s = 0.12f;
static float yaw_jitter_velocity_lowpass;
static float yaw_jitter_reference_lowpass;
static int8_t yaw_jitter_last_sign;
static int8_t yaw_jitter_reference_last_sign;
static uint8_t yaw_jitter_crossings;
static uint8_t yaw_jitter_reference_crossings;
static uint32_t yaw_jitter_window_start_us;
static uint32_t yaw_jitter_reference_window_start_us;
static uint32_t yaw_jitter_post_samples;
static uint8_t yaw_dap_trace_previous_enabled;
static uint8_t yaw_dap_trace_triggered;
static uint32_t yaw_trace_last_us;
/* Explicit RAM request only; never starts at boot or on mode changes. */
volatile uint32_t dbg_yaw_ident_request;
volatile uint32_t dbg_yaw_ident_elapsed_us;
volatile float dbg_yaw_ident_amplitude_code = YAW_IDENT_AMPLITUDE_CODE;
static uint8_t yaw_ident_running;
static uint32_t yaw_ident_start_us;

static void UpdateYawJitterCapture(const YawDapTraceSample_t *sample)
{
    if (dbg_yaw_jitter_capture_enabled == 0U ||
        dbg_yaw_dap_trace_stream != 0U || sample->armed == 0U)
        return;
    if (dbg_yaw_jitter_capture_state == 1U)
    {
        if (yaw_jitter_post_samples > 0U)
            yaw_jitter_post_samples--;
        if (yaw_jitter_post_samples == 0U)
        {
            dbg_yaw_jitter_capture_state = 2U;
            dbg_yaw_dap_trace_enabled = 0U;
        }
        return;
    }
    if (dbg_yaw_jitter_capture_state != 0U)
        return;

    const float residual = sample->fb_omega_rad_s - sample->ref_omega_rad_s;
    yaw_jitter_velocity_lowpass += 0.15f *
        (residual - yaw_jitter_velocity_lowpass);
    const float highpass = residual - yaw_jitter_velocity_lowpass;
    const float threshold = dbg_yaw_jitter_velocity_threshold_rad_s;
    const uint32_t now = sample->sample_time_us_low;
    if (fabsf(highpass) > threshold)
    {
        const int8_t sign = highpass > 0.0f ? 1 : -1;
        if (yaw_jitter_last_sign != 0 && sign != yaw_jitter_last_sign)
        {
            if (yaw_jitter_window_start_us == 0U ||
                now - yaw_jitter_window_start_us > 250000U)
            {
                yaw_jitter_window_start_us = now;
                yaw_jitter_crossings = 1U;
            }
            else if (yaw_jitter_crossings < 255U)
                yaw_jitter_crossings++;
        }
        yaw_jitter_last_sign = sign;
    }

    /* Also trigger when the PVA itself oscillates while feedback follows it.
     * The reason bit keeps command jitter distinct from tracking jitter. */
    yaw_jitter_reference_lowpass += 0.15f *
        (sample->ref_omega_rad_s - yaw_jitter_reference_lowpass);
    const float reference_highpass =
        sample->ref_omega_rad_s - yaw_jitter_reference_lowpass;
    if (fabsf(reference_highpass) > threshold)
    {
        const int8_t sign = reference_highpass > 0.0f ? 1 : -1;
        if (yaw_jitter_reference_last_sign != 0 &&
            sign != yaw_jitter_reference_last_sign)
        {
            if (yaw_jitter_reference_window_start_us == 0U ||
                now - yaw_jitter_reference_window_start_us > 250000U)
            {
                yaw_jitter_reference_window_start_us = now;
                yaw_jitter_reference_crossings = 1U;
            }
            else if (yaw_jitter_reference_crossings < 255U)
                yaw_jitter_reference_crossings++;
        }
        yaw_jitter_reference_last_sign = sign;
    }

    const uint32_t reason =
        (yaw_jitter_crossings >= 4U ? 1U : 0U) |
        (yaw_jitter_reference_crossings >= 4U ? 2U : 0U);
    if (reason != 0U)
    {
        dbg_yaw_jitter_capture_state = 1U;
        dbg_yaw_jitter_event_count++;
        dbg_yaw_jitter_trigger_sequence = sample->sequence;
        dbg_yaw_jitter_trigger_time_us = now;
        dbg_yaw_jitter_trigger_reason = reason;
        yaw_jitter_post_samples = 200U; /* 200 Hz trace, one second. */
    }
}

static void RecordYawDapTrace(uint8_t can_online)
{
    if (dbg_yaw_dap_trace_enabled == 0U)
    {
        yaw_dap_trace_previous_enabled = 0U;
        return;
    }
    if(dbg_yaw_trace_schema!=3U)return;
    if (yaw_dap_trace_previous_enabled == 0U)
    {
        dbg_yaw_dap_trace_write = 0U;
        dbg_yaw_dap_trace_count = 0U;
        dbg_yaw_dap_trace_sequence = 0U;
        yaw_dap_trace_triggered = 0U;
        yaw_dap_trace_previous_enabled = 1U;
        yaw_trace_arm_us=(uint32_t)DWT_GetTimeline_us();
        yaw_trace_armed_aim=world_reference.aim;
        yaw_jitter_velocity_lowpass = 0.0f;
        yaw_jitter_reference_lowpass = 0.0f;
        yaw_jitter_last_sign = 0;
        yaw_jitter_reference_last_sign = 0;
        yaw_jitter_crossings = 0U;
        yaw_jitter_reference_crossings = 0U;
        yaw_jitter_window_start_us = 0U;
        yaw_jitter_reference_window_start_us = 0U;
        yaw_jitter_post_samples = 0U;
    }
    if(dbg_yaw_trace_wait_motion && !yaw_dap_trace_triggered) {
        const GAim a=world_reference.aim,b=yaw_trace_armed_aim;
        if(!yaw_lqr_eso_armed || (a.yaw.position==b.yaw.position &&
            a.yaw.velocity==b.yaw.velocity && a.yaw.acceleration==b.yaw.acceleration &&
            a.pitch.position==b.pitch.position && a.pitch.velocity==b.pitch.velocity &&
            a.pitch.acceleration==b.pitch.acceleration))return;
        /* Preparation/SSH time and repeated stationary heartbeats do not
         * consume the finite capture. Delay is relative to actual new motion. */
        yaw_dap_trace_triggered=1;
        yaw_trace_arm_us=(uint32_t)DWT_GetTimeline_us();
    }
    if (!dbg_yaw_trace_wait_motion && yaw_dap_trace_triggered == 0U && dbg_yaw_dap_trace_stream == 0U)
    {
        if (!yaw_lqr_eso_armed)
            return;
        yaw_dap_trace_triggered = 1U;
    }
    const uint32_t trace_now = (uint32_t)DWT_GetTimeline_us();
    if(trace_now-yaw_trace_arm_us<dbg_yaw_trace_delay_us)return;
    if (!yaw_ident_running && dbg_yaw_trace_period_us>1000U && dbg_yaw_dap_trace_count && trace_now - yaw_trace_last_us < dbg_yaw_trace_period_us)
        return;
    yaw_trace_last_us = trace_now;
    const uint32_t index = dbg_yaw_dap_trace_write;
    volatile YawDapTraceSample_t *sample = &dbg_yaw_dap_trace[index];
    sample->sequence = dbg_yaw_dap_trace_sequence;
    sample->sample_time_us_low = (uint32_t)DWT_GetTimeline_us();
    sample->can_rx_time_us_low = (uint32_t)dbg_yaw_can_receive_time_us;
    sample->control_apply_time_us_low =
        (uint32_t)dbg_yaw_control_apply_time_us;
    sample->ref_theta_rad = yaw_lqr_eso_out.theta_ref_rad;
    sample->ref_omega_rad_s = yaw_lqr_eso_out.omega_ref_rad_s;
    sample->ref_alpha_rad_s2 = yaw_lqr_eso_out.alpha_ref_rad_s2;
    /* Plot the controller's current-epoch physical-state estimate. In world
     * mode it is the raw timestamped gimbal-IMU P/V replayed with commands
     * that actually entered the motor queue, never a best-fit time shift. */
    sample->fb_theta_rad = yaw_lqr_eso_out.feedback_theta_used_rad;
    sample->fb_omega_rad_s = yaw_lqr_eso_out.feedback_omega_used_rad_s;
    sample->fb_current_raw = (float)yaw_measurement.real_current; /* raw feedback; trace v2 */
    sample->reference_epoch_us_low=world_reference.epoch_us;
    /* During the bounded open-loop identification, the LQR/ESO components
     * are not consumed. Reuse those diagnostic slots for the simultaneous
     * local chassis-IMU sample without enlarging CCM or a CAN packet. Normal
     * closed-loop trace semantics remain exactly unchanged. */
    sample->tau_ff_drive = yaw_ident_running ? base_omega.x :
        (yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_ff_drive : 0.0f);
    sample->tau_lqr_drive = yaw_ident_running ? base_omega.y :
        (yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_lqr_drive : 0.0f);
    sample->tau_eso_drive = yaw_ident_running ? base_omega.z :
        (yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_eso_active_drive : 0.0f);
    sample->tau_cmd_drive = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_cmd_drive : 0.0f;
    const GVec3 base_rotation=grotation_vector(base_orientation);
    sample->integral_torque_drive = dbg_yaw_trace_causal ?
        (yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_eso_unclamped_drive : 0.0f) :
        (dbg_yaw_trace_observation_motion ?
        dbg_yaw_observation_raw_omega_rad_s :
        ((yaw_ident_running || dbg_yaw_trace_base_motion) ? base_rotation.z :
         (yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_i_drive : 0.0f)));
    sample->friction_torque_drive = dbg_yaw_trace_observation_motion ?
        world_yaw_observation.sample.position :
        (yaw_ident_running ?
         (uint32_t)(sample->sample_time_us_low-base_imu_sample_us)*1e-6f :
         (dbg_yaw_trace_base_motion ? base_omega.z :
          (yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_ff_coulomb_drive : 0.0f)));
    sample->control_code = yaw_lqr_eso_armed && yaw_motor != NULL ? yaw_motor->motor_controller.pid_ref : 0.0f;
    sample->motor_rx_time_us_low=yaw_feedback_rx_us;
    sample->motor_rx_generation=yaw_feedback_generation;
    uint32_t submitted,completed;int16_t sent_code;
    const uint32_t sent=DJIMotorGetTransmission(yaw_motor,&submitted,&completed,&sent_code);
    sample->motor_tx_submit_us_low=submitted;
    sample->motor_tx_complete_us_low=completed;
    sample->motor_tx_generation=(uint16_t)sent;
    sample->motor_tx_code=(float)sent_code;
    sample->raw_encoder=yaw_measurement.ecd;
    sample->raw_rpm=yaw_measurement.raw_rpm;
    sample->raw_current=yaw_measurement.raw_current;
    if(dbg_yaw_trace_observation_motion) {
        /* Same-size diagnostic projection: actual IMU epoch and the final
         * actuator-horizon prediction, rather than unused motor-side truth. */
        const uint32_t age=sample->sample_time_us_low-world_yaw_observation.sample_us;
        sample->raw_encoder=(uint16_t)(age>65535U?65535U:age);
        sample->raw_rpm=GimbalQuantize(yaw_lqr_eso_out.predicted_omega_rad_s,1000.0f);
        sample->raw_current=GimbalQuantize(remainderf(yaw_lqr_eso_out.predicted_theta_rad,
            6.28318530718f),10000.0f);
    }
    sample->enable = yaw_cmd_recv.enable;
    sample->mode = (uint8_t)yaw_cmd_recv.mode;
    sample->can_online = can_online;
    sample->armed = yaw_lqr_eso_armed;
    UpdateYawJitterCapture((const YawDapTraceSample_t *)sample);
    dbg_yaw_dap_trace_write = (index + 1U) % YAW_DAP_TRACE_CAPACITY;
    if (dbg_yaw_dap_trace_count < YAW_DAP_TRACE_CAPACITY)
        dbg_yaw_dap_trace_count++;
    /* Publish after all sample fields and indexes have been written. */
    __DMB();
    dbg_yaw_dap_trace_sequence++;
    if (dbg_yaw_dap_trace_count >= YAW_DAP_TRACE_CAPACITY &&
        dbg_yaw_dap_trace_stream == 0U &&
        dbg_yaw_jitter_capture_enabled == 0U)
        dbg_yaw_dap_trace_enabled = 0U;
}

// Standalone debug symbols for VarScope: 遥控原始值由云台板经 CAN 0x352 每周期转发,
// 底盘板 GimbalTask 解包后赋值(底盘板 RobotCMDTask 未被链接, 原赋值点已失效)
volatile float dbg_rc_rocker_l_ = 0.0f; // 左水平
volatile float dbg_rc_rocker_l1 = 0.0f; // 左竖直
volatile float dbg_rc_rocker_r_ = 0.0f; // 右水平
volatile float dbg_rc_rocker_r1 = 0.0f; // 右竖直
volatile float dbg_rc_dial      = 0.0f; // 拨轮

static void UpdateYawDebugData()
{
    if (yaw_motor == NULL)
        return;

    // VarScope 观测: 旧 yaw_debug_angle/speed 变量复用为 LQR+ESO 参考/反馈/误差观测
    yaw_debug_angle_pid_ref = yaw_lqr_eso_out.theta_ref_rad;
    yaw_debug_angle_pid_measure = yaw_lqr_eso_fb.theta_rad;
    yaw_debug_angle_pid_err = yaw_lqr_eso_out.e_theta_rad;
    yaw_debug_angle_pid_pout = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_lqr_drive : 0.0f;
    yaw_debug_angle_pid_iout = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_i_drive : 0.0f;
    yaw_debug_angle_pid_dout = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_ff_drive : 0.0f;
    yaw_debug_angle_pid_output = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_cmd_drive : 0.0f;

    yaw_debug_speed_pid_ref = yaw_lqr_eso_out.omega_ref_rad_s;
    yaw_debug_speed_pid_measure = yaw_lqr_eso_fb.omega_rad_s;
    yaw_debug_speed_pid_err = yaw_lqr_eso_out.e_omega_rad_s;
    yaw_debug_speed_pid_pout = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_eso_active_drive : 0.0f;
    yaw_debug_speed_pid_iout = 0.0f;
    yaw_debug_speed_pid_dout = 0.0f;
    yaw_debug_speed_pid_output = yaw_lqr_eso_out.tau_cmd_before_slew_drive;

    yaw_debug_motor_speed_aps = yaw_motor->measure.speed_aps;
    yaw_debug_motor_current = yaw_motor->measure.real_current;
    yaw_debug_motor_ecd = yaw_motor->measure.ecd;
    yaw_debug_motor_angle_single_round = yaw_motor->measure.angle_single_round;
    yaw_debug_motor_total_angle = yaw_motor->measure.total_angle;
    yaw_debug_gyro_deg_per_sec = yaw_speed_feedback_deg_per_sec;

    dbg_yaw_cmd = yaw_cmd_recv.yaw_ref;
    dbg_yaw_angle = yaw_cmd_recv.yaw_angle;
    dbg_yaw_gyro = yaw_speed_feedback_deg_per_sec;
    dbg_yaw_current = (float)yaw_motor->measure.real_current;
    dbg_yaw_speed = yaw_motor->measure.speed_aps;

    // LQR+ESO 环节观测
    dbg_yaw_acc_fb = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_ff_drive : 0.0f;        // 复用: 前馈力矩(normalized drive)
    dbg_yaw_acc_raw = yaw_lqr_eso_out.alpha_ref_rad_s2; // 复用: 参考加速度(rad/s^2)
    dbg_yaw_u_angle = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_lqr_drive : 0.0f;      // 复用: LQR 合成力矩(normalized drive)
    dbg_yaw_u_speed = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_eso_active_drive : 0.0f; // 复用: ESO 补偿(normalized drive)
    dbg_yaw_u_acc = 0.0f;
    dbg_yaw_u_total = yaw_motor->motor_controller.pid_ref; // 最终 SetRef 值(限幅后)

    dbg_yaw_lqr_ref_theta = yaw_lqr_eso_out.theta_ref_rad;
    dbg_yaw_lqr_ref_omega = yaw_lqr_eso_out.omega_ref_rad_s;
    dbg_yaw_lqr_ref_alpha = yaw_lqr_eso_out.alpha_ref_rad_s2;
    dbg_yaw_lqr_fb_theta = yaw_lqr_eso_fb.theta_rad;
    dbg_yaw_lqr_fb_omega = yaw_lqr_eso_fb.omega_rad_s;
    dbg_yaw_lqr_fb_tau_meas = (float)yaw_measurement.real_current; /* raw feedback code */
    dbg_yaw_lqr_e_theta = yaw_lqr_eso_out.e_theta_rad;
    dbg_yaw_lqr_tau_ff = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_ff_drive : 0.0f;
    dbg_yaw_alpha_ff_used_rad_s2=yaw_lqr_eso_armed?yaw_lqr_eso_out.alpha_ff_used_rad_s2:0;
    dbg_yaw_alpha_ff_drive=yaw_lqr_eso_armed?yaw_lqr_eso_out.tau_ff_alpha_drive:0;
    dbg_yaw_lqr_tau_lqr = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_lqr_drive : 0.0f;
    dbg_yaw_lqr_tau_eso = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_eso_active_drive : 0.0f;
    dbg_yaw_lqr_tau_bias = 0.0f;
    dbg_yaw_lqr_tau_cmd = yaw_lqr_eso_armed ? yaw_lqr_eso_out.tau_cmd_drive : 0.0f;
    dbg_yaw_lqr_code = yaw_motor->motor_controller.pid_ref;
    dbg_yaw_lqr_eso_z1 = yaw_lqr_eso.eso.z1;
    dbg_yaw_lqr_eso_z2 = yaw_lqr_eso.eso.z2;
    dbg_yaw_lqr_eso_z3 = yaw_lqr_eso.eso.z3;
    dbg_yaw_lqr_eso_armed = yaw_lqr_eso_armed;
}

float yaw_rpm; // 云台yaw电机转速,单位rpm

void GimbalInit()
{   
    // YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 13, // 8
                .Ki = 0,
                .Kd = 0.0,
                .DeadBand = 0.1,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,

                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 80,
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3000,
                .MaxOut = 20000,
            },
            .other_angle_feedback_ptr = &yaw_cmd_recv.yaw_angle,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &yaw_speed_feedback_deg_per_sec,
            // 前馈指针占位防 NULL(三路 PID 方案下 feedforward_flag=0, 不注入)
            .speed_feedforward_ptr = &yaw_speed_ff,
            .current_feedforward_ptr = &yaw_current_ff,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            // 三路 PID 直通: 旁路 DJI 三环, SetRef 值直接作为 0x1FF 电压码发送
            // (见 dji_motor.c DJIMotorControl: close_loop_type=0 时跳过全部环)
            .close_loop_type = 0,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            // 前馈通道关闭(原速度/电流前馈方案废弃, 指针保留防 NULL)
            .feedforward_flag = 0,
        },
        .motor_type = GM6020};
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = DJIMotorInit(&yaw_config);

    // Yaw LQR+ESO 控制器初始化: 运行时参数先复位为宏默认值(volatile 全局,
    // 后续可由 VarScope/EmberProbe 在线改写, 每周期 BuildConfig 生效)
    YawLqrEsoParams_ResetToDefaults();
    YawAutoLqrEso_Init(&yaw_lqr_eso);
    CANComm_Init_Config_s yaw_comm_config = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = GIMBAL_POSE_ID,
            .rx_id = GIMBAL_AIM_ID,
        },
        .send_data_len = sizeof(GimbalPosePacket),
        .recv_data_len = sizeof(GimbalAimPacket),
    };

    yaw_can_comm = CANCommInit(&yaw_comm_config);
    CAN_Init_Config_s observation_config={
        .can_handle=&hcan1,.tx_id=0x7feU,.rx_id=GIMBAL_YAW_OBSERVATION_ID,
        .can_module_callback=YawObservationRx};
    yaw_observation_can=CANRegister(&observation_config);

}

/* 1 kHz local-joint LQR+ESO; the world reference is transformed locally. */
static float YawLqrEsoControl(uint32_t now)
{
    float tau_code;
    YawAutoLqrEsoConfig_t *cfg=&yaw_lqr_config;

    GAim aim=GimbalReferenceAt(world_reference,now),joint=aim;
    const uint8_t world_mode=world_reference.mode==GIMBAL_LINK_WORLD;
    const GAxis alignment=world_mode?world_yaw_observation.axis:local_yaw.axis;
    const GAxis feedback=world_mode?world_yaw_observation.sample:local_yaw.axis;
    joint.yaw.position=gnear(joint.yaw.position,alignment.position);
    yaw_lqr_eso_ref=(YawAutoLqrEsoReference_t){joint.yaw.position,joint.yaw.velocity,joint.yaw.acceleration};
    YawLqrEsoParams_BuildConfig(cfg);
    if(world_mode)cfg->encoder_feedback_mode=0;
    yaw_lqr_eso_fb.theta_rad=feedback.position;
    yaw_lqr_eso_fb.generation=world_mode?world_yaw_observation.generation:yaw_feedback_generation;
    yaw_lqr_eso_fb.position_age_s=world_mode?
        (uint32_t)(now-world_yaw_observation.sample_us)*1e-6f:
        (uint32_t)(now-yaw_feedback_rx_us)*1e-6f+g_yaw_lqr_param_motor_feedback_delay_s;
    yaw_lqr_eso_fb.timed_state_feedback=world_mode;
    yaw_lqr_eso_fb.external_theta_delta_rad=0.0f;
    yaw_lqr_eso_fb.external_omega_delta_rad_s=0.0f;
    if(world_mode && g_yaw_lqr_param_base_motion_comp_enable) {
        TimedRateHistoryDelta(&base_yaw_rate_history,
            world_yaw_observation.sample_us,now,GIMBAL_YAW_OBSERVATION_TIMEOUT_US,
            &yaw_lqr_eso_fb.external_theta_delta_rad,
            &yaw_lqr_eso_fb.external_omega_delta_rad_s);
    }
    dbg_yaw_base_motion_theta_delta_rad=yaw_lqr_eso_fb.external_theta_delta_rad;
    dbg_yaw_base_motion_omega_delta_rad_s=yaw_lqr_eso_fb.external_omega_delta_rad_s;
    if(!world_mode && cfg->encoder_feedback_mode)
        yaw_lqr_eso_fb.theta_rad=gnear(GimbalEncoderAngle(yaw_measurement.ecd,
            GIMBAL_YAW_ZERO,GIMBAL_YAW_SIGN,GIMBAL_YAW_MOTOR_TO_JOINT_RATIO),local_yaw.axis.position);
    const float measured_omega=feedback.velocity;
    /* The identified plant consumes the same fresh local motor velocity.
     * Do not add another feedback low-pass behind the model/observer. */
    yaw_lqr_eso_fb.omega_rad_s = measured_omega;
    /* Motor current is diagnostic data, not a voltage command. */
    yaw_lqr_eso_fb.feedback_ok  = 1U;

    // 每周期读取 volatile 参数(宏仅作默认值): J/带宽等改动下一拍经 Calc 内部
    // 重算 b0=identified voltage gain, beta=3w0/3w0^2/w0^3 即时生效; 软/硬限幅与斜率同步在线可调
    static uint32_t previous_control_us;
    const uint32_t now_us = now;
    const float dt_s = previous_control_us ? (now_us - previous_control_us) * 1e-6f : YAW_CTRL_TS_S;
    previous_control_us = now_us;
    YawAutoLqrEso_Calc(&yaw_lqr_eso, cfg, &yaw_lqr_eso_fb,
                       &yaw_lqr_eso_ref, dt_s, &yaw_lqr_eso_out);
    dbg_yaw_prediction_theta_rad = yaw_lqr_eso_out.predicted_theta_rad;
    dbg_yaw_prediction_omega_rad_s = yaw_lqr_eso_out.predicted_omega_rad_s;

    // Normalized voltage drive -> signed CAN voltage code.
    tau_code = yaw_lqr_eso_out.tau_cmd_drive * YAW_CODE_FULL_SCALE;
    LIMIT_MIN_MAX(tau_code, -YAW_CODE_OUT_LIMIT, YAW_CODE_OUT_LIMIT);
    return GimbalYawDriveToMotor(tau_code,world_reference.mode,GIMBAL_YAW_SIGN);
}


void GimbalMotorCommandCommitted(void)
{
    int16_t code;
    const uint8_t accepted=DJIMotorGetCommandEnqueue(yaw_motor,&code);
    YawAutoLqrEso_CommitEnqueue(&yaw_lqr_eso,&yaw_lqr_config,&yaw_lqr_eso_out,
        accepted,GimbalYawMotorToDrive((float)code/YAW_CODE_FULL_SCALE,
            world_reference.mode,GIMBAL_YAW_SIGN));
}

void GimbalTask(void)
{
    uint32_t motor_time_us;
    const uint32_t motor_generation=DJIMotorGetFeedback(yaw_motor,&yaw_measurement,&motor_time_us);
    yaw_feedback_generation=motor_generation;
    yaw_feedback_rx_us=motor_time_us;
    INS_KinematicSample imu;
    const uint32_t imu_generation=INS_GetKinematicSample(&imu);
    GimbalAimPacket packet;
    uint32_t first_us,complete_us;
    const uint32_t generation=CANCommSnapshot(yaw_can_comm,&packet,&first_us,&complete_us);
    GimbalYawObservationPacket observation;
    uint32_t observation_generation,receive_us;
    /* CAN IRQ publishes packet, timestamp, then generation. Snapshot them as
     * one version, before reading now; never subtract a newer IRQ timestamp
     * from an older control timestamp. The ISR completes before task resumes. */
    do {
        observation_generation=yaw_observation_generation;
        __DMB();
        observation=yaw_observation_rx;
        receive_us=yaw_observation_rx_us;
        __DMB();
    } while(observation_generation!=yaw_observation_generation);
    /* Timestamp only after every input snapshot, including the local IMU. */
    const uint32_t now=(uint32_t)DWT_GetTimeline_us();
    static uint32_t consumed_observation;
    if(observation_generation!=consumed_observation) {
        const uint32_t receive_age=observation.sample_age_us+GIMBAL_FIRST_FRAME_DELAY_US;
        const uint32_t index=dbg_yaw_observation_rx_write++&255U;
        dbg_yaw_observation_rx_age_us[index]=receive_age;
        dbg_yaw_observation_apply_age_us[index]=now-(receive_us-receive_age);
        if(dbg_yaw_observation_rx_count<256U)dbg_yaw_observation_rx_count++;
        GimbalYawObservationUpdate(&world_yaw_observation,observation,receive_us,
            observation_generation,now);
        consumed_observation=observation_generation;
    } else GimbalYawObservationAdvance(&world_yaw_observation,now);
    dbg_yaw_observation_raw_omega_rad_s=world_yaw_observation.sample.velocity;
    dbg_yaw_observation_raw_alpha_rad_s2=
        world_yaw_observation.diagnostic_acceleration;
    const uint32_t motor_sample_us=motor_time_us-(uint32_t)(g_yaw_lqr_param_motor_feedback_delay_s*1e6f);
    GimbalJointUpdateTimed(&local_yaw,yaw_measurement.ecd,GIMBAL_YAW_ZERO,
        GIMBAL_YAW_SIGN,GIMBAL_YAW_MOTOR_TO_JOINT_RATIO,yaw_measurement.speed_aps*DEGREE_2_RAD,
        motor_generation,motor_sample_us,now);
    static uint32_t previous_imu_generation,previous_imu_us;
    if(imu_generation) {
        GQuat q={imu.q[0],imu.q[1],imu.q[2],imu.q[3]};
        GVec3 omega=grot(GIMBAL_Q_BI,gv(imu.gyro[0],imu.gyro[1],imu.gyro[2]));
        const uint32_t imu_physical_sample_us=imu.time_us-GIMBAL_IMU_GROUP_DELAY_US;
        if(imu_generation!=previous_imu_generation) {
            base_alpha=previous_imu_generation?gscale(gadd(omega,gscale(base_omega,-1)),
                1e6f/(uint32_t)(imu.time_us-previous_imu_us)):gv(0,0,0);
            previous_imu_generation=imu_generation;
            previous_imu_us=imu.time_us;
            base_omega=omega;
            TimedRateHistoryPush(&base_yaw_rate_history,imu_physical_sample_us,
                                 omega.z);
        }
        /* imu.time_us is acquisition-complete time.  Use the same physical
         * sample epoch as every other consumer of this BMI088 measurement. */
        base_orientation=gadvance(gmul(q,gconj(GIMBAL_Q_BI)),omega,
            GimbalImuPhysicalSampleAgeUs(now,imu.time_us)*1e-6f);
        base_imu_sample_us=imu_physical_sample_us;
        GQuat sample_base=gadvance(gmul(q,gconj(GIMBAL_Q_BI)),omega,
            (int32_t)(motor_sample_us-imu_physical_sample_us)*1e-6f);
        GVec3 rotation=grotation_vector(sample_base);
        pose_send=(GimbalPosePacket){{rotation.x,rotation.y,rotation.z},yaw_measurement.ecd,0};
        pose_sample_us=motor_sample_us;
    }
    uint8_t new_command=generation!=consumed_generation;
    if(new_command) {
        dbg_aim_complete_to_apply_us[dbg_aim_complete_to_apply_write++&255U]=now-complete_us;
        if(dbg_aim_complete_to_apply_count<256U)dbg_aim_complete_to_apply_count++;
        consumed_generation=generation;
        dbg_yaw_aim_last_mode=packet.mode;
        dbg_yaw_aim_last_sample_age_us=packet.sample_age_us;
        dbg_yaw_aim_last_yaw_position_q=packet.yaw_position_q;
        if(GimbalAimPacketValid(packet)) {
            world_reference=GimbalReferenceFromPacket(packet,now);
            /* This is source-to-application telemetry, not the reference
             * epoch.  Reference application intentionally remains `now`. */
            const uint32_t source_epoch=GimbalAimSourceEpochUs(packet,first_us);
            dbg_aim_source_to_apply_us[dbg_aim_source_to_apply_write++&255U]=
                now-source_epoch;
            if(dbg_aim_source_to_apply_count<256U)dbg_aim_source_to_apply_count++;
            dbg_yaw_can_rx_valid_count++;
            dbg_yaw_can_receive_time_us=complete_us;
        } else {
            dbg_yaw_aim_invalid_count++;
            new_command=0;
        }
    } else dbg_yaw_can_rx_reused_count++;
    /* A short CAN gap consumes the accepted 20+10 ms segment. It must not turn
     * into a persistent lower-board target. A later fresh packet resumes
     * immediately; joint/manual commands are refreshed every 20 ms. */
    const uint8_t feedback_ready=world_reference.mode==GIMBAL_LINK_WORLD?
        GimbalYawObservationFresh(&world_yaw_observation,now):motor_generation;
    const uint8_t active=motor_generation && (uint32_t)(now-motor_time_us)<GIMBAL_MOTOR_FEEDBACK_TIMEOUT_US && consumed_generation && feedback_ready &&
        GimbalReferenceFresh(world_reference,now) &&
        world_reference.mode!=GIMBAL_LINK_DISABLED &&
        (world_reference.mode==GIMBAL_LINK_JOINT || world_yaw_observation.initialized);
    yaw_cmd_recv.enable=active;
    yaw_cmd_recv.mode=active?GIMBAL_GYRO_MODE:GIMBAL_ZERO_FORCE;
    const GAxis control_feedback=world_reference.mode==GIMBAL_LINK_WORLD?
        world_yaw_observation.axis:local_yaw.axis;
    yaw_cmd_recv.yaw_angle=control_feedback.position*RAD_2_DEGREE;
    yaw_cmd_recv.yaw_gyro=control_feedback.velocity;
    yaw_speed_feedback_deg_per_sec=control_feedback.velocity*RAD_2_DEGREE;
    if(active) {
        DJIMotorEnable(yaw_motor);
        float voltage_code;
        if (dbg_yaw_ident_request) {
            if (!yaw_ident_running) {
                yaw_ident_running=1;
                yaw_ident_start_us=now;
                dbg_yaw_dap_trace_write=dbg_yaw_dap_trace_count=dbg_yaw_dap_trace_sequence=0;
                yaw_dap_trace_previous_enabled=yaw_dap_trace_triggered=1;
                dbg_yaw_dap_trace_enabled=1;
            }
            const uint32_t elapsed=now-yaw_ident_start_us;
            dbg_yaw_ident_elapsed_us=elapsed;
            float amplitude=dbg_yaw_ident_amplitude_code;
            /* Signed amplitude reverses only the calibration pulse order. */
            LIMIT_MIN_MAX(amplitude,-YAW_IDENT_MAX_CODE,YAW_IDENT_MAX_CODE);
            voltage_code=YawIdentificationVoltage(elapsed,amplitude);
            if(elapsed>=550000U) {
                dbg_yaw_ident_request=0;
                dbg_yaw_dap_trace_enabled=0;
                yaw_ident_running=0;
            }
        } else voltage_code=YawLqrEsoControl(now);
        DJIMotorSetRef(yaw_motor,voltage_code);
        yaw_cmd_recv.yaw_ref=yaw_lqr_eso_ref.theta_rad*RAD_2_DEGREE;
        yaw_cmd_recv.yaw_vel=yaw_lqr_eso_ref.omega_rad_s*RAD_2_DEGREE;
        yaw_cmd_recv.yaw_acc=yaw_lqr_eso_ref.alpha_rad_s2;
        if(new_command || !yaw_lqr_eso_armed)dbg_yaw_control_apply_time_us=now;
    } else {
        dbg_yaw_ident_request=0;
        yaw_ident_running=0;
        DJIMotorStop(yaw_motor);
        if(yaw_lqr_eso_armed) {
            YawAutoLqrEso_Reset(&yaw_lqr_eso,control_feedback.position,control_feedback.velocity);
        }
    }
    yaw_lqr_eso_armed=active;
    UpdateYawDebugData();
    RecordYawDapTrace(CANCommIsOnline(yaw_can_comm));
}

void GimbalCommunicationTask(void)
{
    GimbalPosePacket snapshot;
    uint32_t sample_us;
    if(!pose_sample_us)return;
    vTaskSuspendAll();
    snapshot=pose_send;
    sample_us=pose_sample_us;
    xTaskResumeAll();
    CANCommSendStamped(yaw_can_comm,&snapshot,sample_us,offsetof(GimbalPosePacket,sample_age_us));
}
