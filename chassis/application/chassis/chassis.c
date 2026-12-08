#include "chassis.h"
#include "robot_def.h"
#include "power_control.h"
#include "n630.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"

#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"

#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)

#if CHASSIS_USE_N630_VESC
static N630MotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
#else
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
#endif

#ifdef CHASSIS_BOARD
#include "can_comm.h"
#include "gimbal_link.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm;
attitude_t *Chassis_IMU_data;
#endif

#ifdef ONE_BOARD
static Publisher_t *chassis_pub;
static Subscriber_t *chassis_sub;
#endif

static Chassis_Ctrl_Cmd_s chassis_cmd_recv;
static PIDInstance buffer_PID;
static referee_info_t *referee_data;
static Referee_Interactive_info_t ui_data;
static SuperCapInstance *cap;
static float chassis_vx, chassis_vy;
static float vt_lf, vt_rf, vt_lb, vt_rb;
static float target_lf, now_lf, output_lf;

// Standalone debug symbols for VarScope.
volatile float chassis_debug_recv_vx;
volatile float chassis_debug_recv_vy;
volatile float chassis_debug_recv_offset_angle;
volatile float chassis_debug_recv_wz;
volatile float chassis_debug_wz;
volatile float chassis_debug_cos_theta;
volatile float chassis_debug_sin_theta;
volatile float chassis_debug_vx;
volatile float chassis_debug_vy;
volatile float chassis_debug_vt_lf;
volatile float chassis_debug_vt_rf;
volatile float chassis_debug_vt_lb;
volatile float chassis_debug_vt_rb;
volatile float chassis_debug_motor_ref_lf;
volatile float chassis_debug_motor_ref_rf;
volatile float chassis_debug_motor_ref_lb;
volatile float chassis_debug_motor_ref_rb;
volatile float chassis_debug_motor_speed_lf;
volatile float chassis_debug_motor_speed_rf;
volatile float chassis_debug_motor_speed_lb;
volatile float chassis_debug_motor_speed_rb;

/* 50 Hz frozen evidence for the next chassis/nav run. Read over DAP only
 * after the vehicle has stopped; never poll a moving control task. */
typedef struct __attribute__((packed)) {
    uint32_t time_ms;
    int16_t command_vx_mm_s, command_vy_mm_s, command_wz_mrad_s;
    int16_t reference_rpm[4], feedback_rpm[4];
    uint8_t mode, can_online;
    int16_t speed_pid_output[4];
    uint16_t drive_can_age_ms;
} ChassisMotionTrace;
#define CHASSIS_TRACE_CAPACITY 256U
volatile ChassisMotionTrace dbg_chassis_motion_trace[CHASSIS_TRACE_CAPACITY];
volatile uint32_t dbg_chassis_motion_trace_write;
volatile uint32_t dbg_chassis_motion_trace_freeze;
/* 0=manual capture, 1=armed, 2=event seen, 3=event capture complete.
 * Only freezes this diagnostic ring; motor control and wheel telemetry continue. */
volatile uint32_t dbg_chassis_motion_trace_trigger;
static uint8_t chassis_trace_divider;
static uint8_t chassis_was_active;
volatile uint32_t dbg_chassis_wheel_feedback_stale_stops;
static int16_t chassis_trace_last_vx, chassis_trace_last_vy;
static uint8_t chassis_trace_post_event;

static void ResetChassisSpeedPID(void)
{
#if !CHASSIS_USE_N630_VESC
    DJIMotorInstance *motors[4] = {motor_lf, motor_rf, motor_lb, motor_rb};
    for (uint8_t i = 0; i < 4U; ++i) {
        PIDInstance *pid = &motors[i]->motor_controller.speed_PID;
        pid->Iout = pid->ITerm = pid->Last_ITerm = 0.0f;
        pid->Output = pid->Last_Output = 0.0f;
    }
#endif
}

static void RecordChassisMotion(void)
{
    if (++chassis_trace_divider < 4U) return;
    chassis_trace_divider = 0U;
#if !CHASSIS_USE_N630_VESC
    DJIMotorInstance *motors[4] = {motor_lf, motor_rf, motor_lb, motor_rb};
#endif
    if (!dbg_chassis_motion_trace_freeze) {
        ChassisMotionTrace sample = {0};
        sample.time_ms = HAL_GetTick();
        sample.command_vx_mm_s = (int16_t)chassis_cmd_recv.vx;
        sample.command_vy_mm_s = (int16_t)chassis_cmd_recv.vy;
        sample.command_wz_mrad_s = (int16_t)(chassis_cmd_recv.wz * DEGREE_2_RAD * 1000.0f);
        sample.mode = (uint8_t)chassis_cmd_recv.chassis_mode;
#ifdef CHASSIS_BOARD
        sample.can_online = CANCommIsOnline(chasiss_can_comm);
        const uint32_t age_us=(uint32_t)DWT_GetTimeline_us()-chasiss_can_comm->last_valid_rx_us;
        sample.drive_can_age_ms=(uint16_t)(age_us/1000U>UINT16_MAX?UINT16_MAX:age_us/1000U);
#endif
#if !CHASSIS_USE_N630_VESC
        for (uint8_t i = 0; i < 4U; ++i) {
            sample.reference_rpm[i] = (int16_t)(motors[i]->motor_controller.pid_ref / 6.0f);
            sample.feedback_rpm[i] = (int16_t)(motors[i]->measure.speed_aps / 6.0f);
            sample.speed_pid_output[i] = (int16_t)motors[i]->motor_controller.speed_PID.Output;
        }
#endif
        const uint32_t index = dbg_chassis_motion_trace_write % CHASSIS_TRACE_CAPACITY;
        dbg_chassis_motion_trace[index] = sample;
        __DMB();
        ++dbg_chassis_motion_trace_write;
        if (dbg_chassis_motion_trace_trigger == 1U) {
            const int32_t dx = (int32_t)sample.command_vx_mm_s - chassis_trace_last_vx;
            const int32_t dy = (int32_t)sample.command_vy_mm_s - chassis_trace_last_vy;
            uint8_t wheel_overspeed = 0U;
            for (uint8_t i = 0U; i < 4U; ++i) {
                const int32_t fb = sample.feedback_rpm[i];
                const int32_t ref = sample.reference_rpm[i];
                if ((fb > 500 || fb < -500) &&
                    (fb - ref > 300 || ref - fb > 300)) wheel_overspeed = 1U;
            }
            if ((dx > 150 || dx < -150 || dy > 150 || dy < -150 || wheel_overspeed) &&
                sample.mode == CHASSIS_NO_FOLLOW) {
                dbg_chassis_motion_trace_trigger = 2U;
                chassis_trace_post_event = 50U;
            }
        } else if (dbg_chassis_motion_trace_trigger == 2U) {
            if (--chassis_trace_post_event == 0U) {
                dbg_chassis_motion_trace_freeze = 1U;
                dbg_chassis_motion_trace_trigger = 3U;
            }
        }
        chassis_trace_last_vx = sample.command_vx_mm_s;
        chassis_trace_last_vy = sample.command_vy_mm_s;
    }
#ifdef CHASSIS_BOARD
    ChassisWheelPacket wheel = {0};
#if !CHASSIS_USE_N630_VESC
    const uint32_t now_us = (uint32_t)DWT_GetTimeline_us();
    uint32_t age_sum = 0U;
    uint8_t valid = 1U;
    float u[4];
    for (uint8_t i = 0; i < 4U; ++i) {
        DJI_Motor_Measure_s measure;
        uint32_t sample_us;
        const uint32_t generation = DJIMotorGetFeedback(motors[i], &measure, &sample_us);
        const uint32_t age = now_us - sample_us;
        if (!generation || !DaemonIsOnline(motors[i]->daemon) || age > 20000U)
            valid = 0U;
        age_sum += age < 20000U ? age : 20000U;
        u[i] = measure.speed_aps * DEGREE_2_RAD *
               (RADIUS_WHEEL * 0.001f) / REDUCTION_RATIO_WHEEL;
    }
    if (valid) {
        const float k = 0.7071067811865475f;
        const float r = WHEEL_DIST_TO_CENTER * 0.001f;
        wheel.vx_m_s = (-u[0] + u[1] - u[2] + u[3]) / (4.0f * k);
        wheel.vy_m_s = (u[0] + u[1] - u[2] - u[3]) / (4.0f * k);
        wheel.wz_rad_s = (u[0] + u[1] + u[2] + u[3]) / (4.0f * r);
        const float predicted[4] = {
            k*(-wheel.vx_m_s+wheel.vy_m_s)+r*wheel.wz_rad_s,
            k*( wheel.vx_m_s+wheel.vy_m_s)+r*wheel.wz_rad_s,
            k*(-wheel.vx_m_s-wheel.vy_m_s)+r*wheel.wz_rad_s,
            k*( wheel.vx_m_s-wheel.vy_m_s)+r*wheel.wz_rad_s};
        for (uint8_t i=0; i<4U; ++i) {
            const float difference = predicted[i]-u[i];
            wheel.residual_m2_s2 += difference*difference;
        }
        wheel.valid = 1U;
    }
    const uint32_t sample_us = now_us - age_sum/4U;
    CANCommSendStamped(chasiss_can_comm, &wheel, sample_us,
                       offsetof(ChassisWheelPacket,sample_age_us));
#endif
#endif
}

static void UpdateChassisDebugData()
{
    chassis_debug_wz = chassis_cmd_recv.wz;
    chassis_debug_cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_debug_sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_debug_vx = chassis_vx;
    chassis_debug_vy = chassis_vy;
    chassis_debug_vt_lf = vt_lf;
    chassis_debug_vt_rf = vt_rf;
    chassis_debug_vt_lb = vt_lb;
    chassis_debug_vt_rb = vt_rb;
    chassis_debug_motor_ref_lf = motor_lf->motor_controller.pid_ref;
    chassis_debug_motor_ref_rf = motor_rf->motor_controller.pid_ref;
    chassis_debug_motor_ref_lb = motor_lb->motor_controller.pid_ref;
    chassis_debug_motor_ref_rb = motor_rb->motor_controller.pid_ref;
    chassis_debug_motor_speed_lf = motor_lf->measure.speed_aps;
    chassis_debug_motor_speed_rf = motor_rf->measure.speed_aps;
    chassis_debug_motor_speed_lb = motor_lb->measure.speed_aps;
    chassis_debug_motor_speed_rb = motor_rb->measure.speed_aps;
}

static float OutputShaftSpeedToMotorRef(float output_shaft_speed)
{
#if CHASSIS_USE_N630_VESC
    return output_shaft_speed * REDUCTION_RATIO_WHEEL * RAD_2_DEGREE;
#else
    /* This chassis uses PowerControl(), which converts measure.speed_aps to
     * RPM before calling the speed PID. Its reference must therefore be RPM.
     * Passing degrees/second here makes the target six times too large. */
    return output_shaft_speed * REDUCTION_RATIO_WHEEL / RPM_2_RAD_PER_SEC;
#endif
}

static float MotorSpeedToOutputShaftSpeed(float motor_speed_deg_per_sec)
{
    return motor_speed_deg_per_sec * DEGREE_2_RAD / REDUCTION_RATIO_WHEEL;
}

void ChassisInit()
{
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 5.0f,
                .Ki = 1.5f,
                .Kd = 0.0f,
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000,
                .Output_LPF_RC = 0.3f,
            },
        },
        .controller_setting_init_config = {
#if CHASSIS_USE_N630_VESC
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
#else
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
#endif
        },
#if CHASSIS_USE_N630_VESC
        .motor_type = N630,
#else
        .motor_type = M3508,
#endif
    };

    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;

#if CHASSIS_USE_N630_VESC
    motor_lf = N630MotorInit(&chassis_motor_config);
#else
    motor_lf = PowerControlInit(&chassis_motor_config);

#endif

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
#if CHASSIS_USE_N630_VESC
    motor_rf = N630MotorInit(&chassis_motor_config);
#else
    motor_rf = PowerControlInit(&chassis_motor_config);
#endif

    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
#if CHASSIS_USE_N630_VESC
    motor_lb = N630MotorInit(&chassis_motor_config);
#else
    motor_lb = PowerControlInit(&chassis_motor_config);
#endif

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
#if CHASSIS_USE_N630_VESC
    motor_rb = N630MotorInit(&chassis_motor_config);
#else
    motor_rb = PowerControlInit(&chassis_motor_config);
#endif

    referee_data = UITaskInit(&huart6, &ui_data);

    PID_Init_Config_s Buffer_pid_conf = {
        .Kp = 0.1f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .IntegralLimit = 1000,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = 1000,
    };
    PIDInit(&buffer_PID, &Buffer_pid_conf);

    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x302,
            .rx_id = 0x301,
        },
    };
    cap = SuperCapInit(&cap_conf);

#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init();
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(ChassisDrivePacket),
        .send_data_len = sizeof(ChassisWheelPacket),
    };
    chasiss_can_comm = CANCommInit(&comm_conf);
#endif

#ifdef ONE_BOARD
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif
}

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)

static void MecanumCalculate()
{
    vt_lf = (-chassis_vx - chassis_vy - chassis_cmd_recv.wz * LF_CENTER) / RADIUS_WHEEL;
    vt_rf = (-chassis_vx + chassis_vy - chassis_cmd_recv.wz * RF_CENTER) / RADIUS_WHEEL;
    vt_lb = (chassis_vx - chassis_vy - chassis_cmd_recv.wz * LB_CENTER) / RADIUS_WHEEL;
    vt_rb = (chassis_vx + chassis_vy - chassis_cmd_recv.wz * RB_CENTER) / RADIUS_WHEEL;
}


static void OmniCalculate()
{
    vt_lf = (-sqrt(2.0f) / 2.0f * chassis_vx - sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) / RADIUS_WHEEL;
    vt_rf = (-sqrt(2.0f) / 2.0f * chassis_vx + sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) / RADIUS_WHEEL;
    vt_lb = (sqrt(2.0f) / 2.0f * chassis_vx - sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) / RADIUS_WHEEL;
    vt_rb = (sqrt(2.0f) / 2.0f * chassis_vx + sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) / RADIUS_WHEEL;
}

static void NavBodyOmniCalculate()
{
    /* Reuse the direction mapping already checked in FF's temporary dual-board
     * navigation: x forward, y left, yaw CCW. All lengths are mm here. */
    const float k = 0.7071067811865475f;
    const float rotation = chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER;
    vt_lf = (k * (-chassis_cmd_recv.vx + chassis_cmd_recv.vy) + rotation) / RADIUS_WHEEL;
    vt_rf = (k * ( chassis_cmd_recv.vx + chassis_cmd_recv.vy) + rotation) / RADIUS_WHEEL;
    vt_lb = (k * (-chassis_cmd_recv.vx - chassis_cmd_recv.vy) + rotation) / RADIUS_WHEEL;
    vt_rb = (k * ( chassis_cmd_recv.vx - chassis_cmd_recv.vy) + rotation) / RADIUS_WHEEL;
}


static void LimitChassisOutput()
{
#if CHASSIS_USE_N630_VESC
    N630MotorSetRef(motor_lf, OutputShaftSpeedToMotorRef(vt_lf));
    N630MotorSetRef(motor_rf, OutputShaftSpeedToMotorRef(vt_rf));
    N630MotorSetRef(motor_lb, OutputShaftSpeedToMotorRef(vt_lb));
    N630MotorSetRef(motor_rb, OutputShaftSpeedToMotorRef(vt_rb));
#else
    DJIMotorSetRef(motor_lf, OutputShaftSpeedToMotorRef(vt_lf));
    DJIMotorSetRef(motor_rf, OutputShaftSpeedToMotorRef(vt_rf));
    DJIMotorSetRef(motor_lb, OutputShaftSpeedToMotorRef(vt_lb));
    DJIMotorSetRef(motor_rb, OutputShaftSpeedToMotorRef(vt_rb));
#endif
}

static void EstimateSpeed()
{
}

/* Four-wheel motion is enabled only for fresh, valid board-to-board commands. */
#define CHASSIS_MOTION_ENABLED 1

static uint8_t ChassisWheelFeedbackFresh(void)
{
#if CHASSIS_USE_N630_VESC
    return 1U;
#else
    DJIMotorInstance *motors[4]={motor_lf,motor_rf,motor_lb,motor_rb};
    const uint32_t now=(uint32_t)DWT_GetTimeline_us();
    for(uint8_t i=0U;i<4U;++i) {
        DJI_Motor_Measure_s feedback;
        uint32_t sample_us=0U;
        if(!DJIMotorGetFeedback(motors[i],&feedback,&sample_us) ||
           !DaemonIsOnline(motors[i]->daemon) ||
           (uint32_t)(now-sample_us)>20000U) return 0U;
    }
    return 1U;
#endif
}

void ChassisTask()
{
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    if(CANCommIsOnline(chasiss_can_comm)) {
        ChassisDrivePacket drive;
        uint32_t first_us,complete_us;
        CANCommSnapshot(chasiss_can_comm,&drive,&first_us,&complete_us);
        /* Only this legacy drive application uses mm/s and deg/s. */
        chassis_cmd_recv.vx=drive.vx_m_s*1000;
        chassis_cmd_recv.vy=drive.vy_m_s*1000;
        chassis_cmd_recv.wz=drive.wz_rad_s*RAD_2_DEGREE;
        chassis_cmd_recv.offset_angle=drive.offset_rad*RAD_2_DEGREE;
        chassis_cmd_recv.chassis_mode=drive.mode;
    } else {
        chassis_cmd_recv.vx=chassis_cmd_recv.vy=chassis_cmd_recv.wz=0;
        chassis_cmd_recv.chassis_mode=CHASSIS_ZERO_FORCE;
    }
#endif

    chassis_debug_recv_vx = chassis_cmd_recv.vx;
    chassis_debug_recv_vy = chassis_cmd_recv.vy;
    chassis_debug_recv_offset_angle = chassis_cmd_recv.offset_angle;
    chassis_debug_recv_wz = chassis_cmd_recv.wz;

#if !CHASSIS_MOTION_ENABLED
    chassis_cmd_recv.vx = 0.0f;
    chassis_cmd_recv.vy = 0.0f;
    chassis_cmd_recv.wz = 0.0f;
#if CHASSIS_USE_N630_VESC
    N630MotorStop(motor_lf);
    N630MotorStop(motor_rf);
    N630MotorStop(motor_lb);
    N630MotorStop(motor_rb);
#else
    DJIMotorStop(motor_lf);
    DJIMotorStop(motor_rf);
    DJIMotorStop(motor_lb);
    DJIMotorStop(motor_rb);
#endif
    return;
#endif

    SetPowerLimit(1000000.0f);
    //SetPowerLimit(referee_data->GameRobotState.chassis_power_limit);

    const uint8_t wheel_feedback_fresh=ChassisWheelFeedbackFresh();
    if (!wheel_feedback_fresh) ++dbg_chassis_wheel_feedback_stale_stops;
    if (!wheel_feedback_fresh || chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE ||
        (chassis_cmd_recv.chassis_mode != CHASSIS_NO_FOLLOW &&
         chassis_cmd_recv.chassis_mode != CHASSIS_NAV_BODY))
    {
        if (chassis_was_active) ResetChassisSpeedPID();
        chassis_was_active = 0U;
#if CHASSIS_USE_N630_VESC
        N630MotorStop(motor_lf); N630MotorStop(motor_rf);
        N630MotorStop(motor_lb); N630MotorStop(motor_rb);
#else
        DJIMotorStop(motor_lf); DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb); DJIMotorStop(motor_rb);
#endif
        RecordChassisMotion();
        return;
    }
    chassis_was_active = 1U;
#if CHASSIS_USE_N630_VESC
    N630MotorEnable(motor_lf); N630MotorEnable(motor_rf);
    N630MotorEnable(motor_lb); N630MotorEnable(motor_rb);
#else
    DJIMotorEnable(motor_lf); DJIMotorEnable(motor_rf);
    DJIMotorEnable(motor_lb); DJIMotorEnable(motor_rb);
#endif

    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW:
        chassis_cmd_recv.wz = 0;
        break;
    case CHASSIS_NAV_BODY:
        /* Body-frame command; preserve the requested CCW yaw rate. */
        chassis_cmd_recv.offset_angle = 0.0f;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW:
        chassis_cmd_recv.wz = -1.5f * chassis_cmd_recv.offset_angle * abs(chassis_cmd_recv.offset_angle);
        break;
    default:
        /* Mode 1 used to mean independent spin. It is deliberately invalid
         * now; an old/stale packet must never recreate angular motion. */
        chassis_cmd_recv.wz = 0;
        break;
    }

    // 底盘速度指令由非零跳变到零时, 边沿清零四轮速度环积分, 消除停车积分拖尾
    static uint8_t chassis_cmd_zero_last = 0;
    uint8_t chassis_cmd_zero_now = (chassis_cmd_recv.vx > -0.5f && chassis_cmd_recv.vx < 0.5f) &&
                                   (chassis_cmd_recv.vy > -0.5f && chassis_cmd_recv.vy < 0.5f) &&
                                   (chassis_cmd_recv.wz > -0.5f && chassis_cmd_recv.wz < 0.5f);
    if (!chassis_cmd_zero_last && chassis_cmd_zero_now)
        ResetChassisSpeedPID();
    chassis_cmd_zero_last = chassis_cmd_zero_now;

    static float sin_theta, cos_theta;
    cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_vx = chassis_cmd_recv.vx * cos_theta + chassis_cmd_recv.vy * sin_theta;
    chassis_vy = -chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;
   

    if (chassis_cmd_recv.chassis_mode == CHASSIS_NAV_BODY)
        NavBodyOmniCalculate();
    else {
#if CHASSIS_TYPE
        MecanumCalculate();
#else
        OmniCalculate();
#endif
    }

    target_lf = vt_lf;
    now_lf = MotorSpeedToOutputShaftSpeed(motor_lf->measure.speed_aps);
    LimitChassisOutput();
    UpdateChassisDebugData();
    EstimateSpeed();
    output_lf = motor_lf->motor_controller.speed_PID.Output;
    RecordChassisMotion();

#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    /* No return packet: this telemetry has no consumer. */
#endif
}
