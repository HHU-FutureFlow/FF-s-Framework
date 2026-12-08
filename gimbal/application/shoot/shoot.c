#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "can_comm.h"
#include "gimbal_link.h"
#include "rm_referee.h"

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r; // 摩擦轮电机
// static servo_instance *lid; 需要增加弹舱盖
static CANCommInstance *shoot_can_comm;

static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息
float friction_l_speed;

// ------------------- VarScope 调试观测变量 -------------------
// 摩擦轮反馈(speed/cur)已在 dji_motor.c 内做一阶低通滤波, 此处直接桥接滤波后值;
// out 取电流环输出(最终下发电流量), loader 系列取底盘经 CAN 回传的实测值。
volatile float dbg_fric_l_speed = 0.0f;    // 左摩擦轮实测转速(滤波后, deg/s)
volatile float dbg_fric_r_speed = 0.0f;    // 右摩擦轮实测转速(滤波后, deg/s)
volatile float dbg_fric_l_ref = 0.0f;      // 左摩擦轮目标转速(speed_PID.Ref, deg/s)
volatile float dbg_fric_r_ref = 0.0f;      // 右摩擦轮目标转速(speed_PID.Ref, deg/s)
volatile float dbg_fric_l_cur = 0.0f;      // 左摩擦轮实测电流(滤波后, A 计数)
volatile float dbg_fric_r_cur = 0.0f;      // 右摩擦轮实测电流(滤波后, A 计数)
volatile float dbg_fric_l_out = 0.0f;      // 左摩擦轮电流环输出(给定电流, 限幅前)
volatile float dbg_fric_r_out = 0.0f;      // 右摩擦轮电流环输出(给定电流, 限幅前)
volatile float dbg_loader_speed = 0.0f;    // 拨盘实测转速(底盘回传, deg/s)
volatile float dbg_loader_cur = 0.0f;      // 拨盘实测电流(底盘回传)
volatile float dbg_loader_cur_ref = 0.0f;  // 拨盘给定电流 ref(底盘回传)

/* Compact 1 kHz local trace for release-time calibration. It is intentionally
 * kept off CAN/UART and only read after freezing, so control timing is not
 * disturbed. State: 1=armed circular history, 2=post-trigger, 3=frozen. */
#define MUZZLE_TRACE_CAPACITY 320U
#define MUZZLE_TRACE_POST_SAMPLES 100U
typedef struct {
    uint32_t time_us;
    int16_t left_raw_rpm, right_raw_rpm;
    int16_t left_filtered_rpm, right_filtered_rpm;
    int16_t left_raw_current, right_raw_current;
    int16_t left_current_out, right_current_out;
    int16_t left_ref_rpm, right_ref_rpm;
    uint16_t referee_generation;
    uint8_t friction_mode, load_mode, shoot_mode, fire_sequence;
    uint16_t shoot_rate_centihz;
} MuzzleTraceSample_t;
volatile MuzzleTraceSample_t dbg_muzzle_trace[MUZZLE_TRACE_CAPACITY];
volatile uint16_t dbg_muzzle_trace_write;
volatile uint16_t dbg_muzzle_trace_count;
volatile uint16_t dbg_muzzle_trace_post_remaining;
volatile uint8_t dbg_muzzle_trace_state = 1U;
volatile uint8_t dbg_muzzle_trace_freeze_on_event = 1U;
volatile uint8_t dbg_muzzle_trace_decimation = 1U;
volatile uint8_t dbg_muzzle_trace_trigger_source;
volatile uint32_t dbg_muzzle_trace_trigger_time_us;
volatile int16_t dbg_muzzle_dip_threshold_rpm = 80;
volatile uint16_t dbg_estimated_release_count;
volatile uint16_t dbg_release_detector_stable_ms;
volatile int16_t dbg_release_detector_left_drop_rpm;
volatile int16_t dbg_release_detector_right_drop_rpm;

#define RELEASE_DETECTOR_ARM_MS 50U
#define RELEASE_DETECTOR_REARM_MS 20U
#define RELEASE_DETECTOR_REFRACTORY_US 40000U
#define RELEASE_DETECTOR_MIN_SPEED_FRACTION 0.90f
#define RELEASE_DETECTOR_PEAK_DECAY_RPM_PER_MS 2
#define RELEASE_DETECTOR_MIN_DROP_RPM 80
#define RELEASE_DETECTOR_DROP_FRACTION 0.012f

uint16_t ShootEstimatedReleaseCount(void)
{
    return dbg_estimated_release_count;
}

static void SetFrictionSpeedReference(float speed_deg_s)
{
    DJIMotorSetRef(friction_l, speed_deg_s * FRICTION_LEFT_REF_SCALE);
    DJIMotorSetRef(friction_r, speed_deg_s * FRICTION_RIGHT_REF_SCALE);
}

static int16_t abs_i16(int16_t value)
{
    if (value == INT16_MIN) return INT16_MAX;
    return value < 0 ? (int16_t)-value : value;
}

void ShootFastTraceTask(void)
{
    static int16_t previous_left_abs_rpm;
    static int16_t previous_right_abs_rpm;
    static uint32_t previous_referee_generation;
    static int16_t peak_left_abs_rpm;
    static int16_t peak_right_abs_rpm;
    static int16_t previous_left_drop_rpm;
    static int16_t previous_right_drop_rpm;
    static uint32_t last_release_event_us;
    static uint8_t trace_decimation_phase;
    if (friction_l == NULL || friction_r == NULL) return;

    const uint32_t now_us = (uint32_t)DWT_GetTimeline_us();
    const int16_t left_abs_rpm = abs_i16(friction_l->measure.raw_speed_rpm);
    const int16_t right_abs_rpm = abs_i16(friction_r->measure.raw_speed_rpm);
    const int16_t left_ref_abs_rpm = abs_i16(
        (int16_t)(friction_l->motor_controller.speed_PID.Ref / 6.0f));
    const int16_t right_ref_abs_rpm = abs_i16(
        (int16_t)(friction_r->motor_controller.speed_PID.Ref / 6.0f));
    /* Freezing or disabling the one-shot diagnostic buffer must never stop
     * the production release estimator.  The old early return left the
     * cumulative counter permanently stuck after the first captured round. */
    uint8_t decimation = dbg_muzzle_trace_decimation;
    if (decimation == 0U) decimation = 1U;
    trace_decimation_phase++;
    const uint8_t record_trace = trace_decimation_phase >= decimation;
    if (record_trace) trace_decimation_phase = 0U;
    if (record_trace &&
        (dbg_muzzle_trace_state == 1U || dbg_muzzle_trace_state == 2U)) {
        const uint16_t index = dbg_muzzle_trace_write;
        volatile MuzzleTraceSample_t *sample = &dbg_muzzle_trace[index];
        sample->time_us = now_us;
        sample->left_raw_rpm = friction_l->measure.raw_speed_rpm;
        sample->right_raw_rpm = friction_r->measure.raw_speed_rpm;
        sample->left_filtered_rpm = (int16_t)(friction_l->measure.speed_aps / 6.0f);
        sample->right_filtered_rpm = (int16_t)(friction_r->measure.speed_aps / 6.0f);
        sample->left_raw_current = friction_l->measure.raw_current;
        sample->right_raw_current = friction_r->measure.raw_current;
        sample->left_current_out = (int16_t)friction_l->motor_controller.current_PID.Output;
        sample->right_current_out = (int16_t)friction_r->motor_controller.current_PID.Output;
        sample->left_ref_rpm = (int16_t)(friction_l->motor_controller.speed_PID.Ref / 6.0f);
        sample->right_ref_rpm = (int16_t)(friction_r->motor_controller.speed_PID.Ref / 6.0f);
        sample->referee_generation = (uint16_t)referee_shoot_event_generation;
        sample->friction_mode = (uint8_t)shoot_cmd_recv.friction_mode;
        sample->load_mode = (uint8_t)shoot_cmd_recv.load_mode;
        sample->shoot_mode = (uint8_t)shoot_cmd_recv.shoot_mode;
        sample->fire_sequence = shoot_cmd_recv.fire_request_sequence;
        sample->shoot_rate_centihz = (uint16_t)(
            shoot_cmd_recv.shoot_rate > 0.0f
                ? shoot_cmd_recv.shoot_rate * 100.0f + 0.5f : 0.0f);
        __DMB();
        dbg_muzzle_trace_write = (uint16_t)((index + 1U) % MUZZLE_TRACE_CAPACITY);
        if (dbg_muzzle_trace_count < MUZZLE_TRACE_CAPACITY) dbg_muzzle_trace_count++;
    }

    /* Arm only after both wheels have reached and held their commanded speed.
     * This excludes startup acceleration, which previously looked exactly
     * like one large synchronous "drop". Once armed, a short peak-hold makes
     * a multi-millisecond projectile dip observable without requiring it to
     * happen in one 1 ms sample. The estimator never changes motor control. */
    const uint8_t speed_ready =
        shoot_cmd_recv.friction_mode == FRICTION_ON &&
        left_ref_abs_rpm > 1000 && right_ref_abs_rpm > 1000 &&
        left_abs_rpm >= (int16_t)(left_ref_abs_rpm * RELEASE_DETECTOR_MIN_SPEED_FRACTION) &&
        right_abs_rpm >= (int16_t)(right_ref_abs_rpm * RELEASE_DETECTOR_MIN_SPEED_FRACTION);
    if (!speed_ready) {
        dbg_release_detector_stable_ms = 0U;
        peak_left_abs_rpm = left_abs_rpm;
        peak_right_abs_rpm = right_abs_rpm;
        previous_left_drop_rpm = 0;
        previous_right_drop_rpm = 0;
    } else {
        if (dbg_release_detector_stable_ms < RELEASE_DETECTOR_ARM_MS)
            dbg_release_detector_stable_ms++;
        if (peak_left_abs_rpm > left_abs_rpm)
            peak_left_abs_rpm -= RELEASE_DETECTOR_PEAK_DECAY_RPM_PER_MS;
        if (peak_right_abs_rpm > right_abs_rpm)
            peak_right_abs_rpm -= RELEASE_DETECTOR_PEAK_DECAY_RPM_PER_MS;
        if (left_abs_rpm > peak_left_abs_rpm) peak_left_abs_rpm = left_abs_rpm;
        if (right_abs_rpm > peak_right_abs_rpm) peak_right_abs_rpm = right_abs_rpm;
        dbg_release_detector_left_drop_rpm = peak_left_abs_rpm - left_abs_rpm;
        dbg_release_detector_right_drop_rpm = peak_right_abs_rpm - right_abs_rpm;
        const uint16_t arm_ms = last_release_event_us == 0U
            ? RELEASE_DETECTOR_ARM_MS : RELEASE_DETECTOR_REARM_MS;
        int16_t left_drop_threshold = (int16_t)(
            left_ref_abs_rpm * RELEASE_DETECTOR_DROP_FRACTION);
        int16_t right_drop_threshold = (int16_t)(
            right_ref_abs_rpm * RELEASE_DETECTOR_DROP_FRACTION);
        if (left_drop_threshold < RELEASE_DETECTOR_MIN_DROP_RPM)
            left_drop_threshold = RELEASE_DETECTOR_MIN_DROP_RPM;
        if (right_drop_threshold < RELEASE_DETECTOR_MIN_DROP_RPM)
            right_drop_threshold = RELEASE_DETECTOR_MIN_DROP_RPM;
        const uint8_t crossed_synchronous_drop =
            dbg_release_detector_left_drop_rpm >= left_drop_threshold &&
            dbg_release_detector_right_drop_rpm >= right_drop_threshold &&
            (previous_left_drop_rpm < left_drop_threshold ||
             previous_right_drop_rpm < right_drop_threshold);
        /* A wheel-speed sag while the feeder is stopped is not a projectile
         * release.  Keep the inexpensive speed detector, but only count it
         * while a load command is active; otherwise spin regulation or an
         * external wheel disturbance can create a false bullet event. */
        const uint8_t feeder_active = shoot_cmd_recv.load_mode != LOAD_STOP;
        if (feeder_active && dbg_release_detector_stable_ms >= arm_ms && crossed_synchronous_drop &&
            (uint32_t)(now_us - last_release_event_us) >= RELEASE_DETECTOR_REFRACTORY_US) {
            dbg_estimated_release_count++;
            last_release_event_us = now_us;
            dbg_release_detector_stable_ms = 0U;
            peak_left_abs_rpm = left_abs_rpm;
            peak_right_abs_rpm = right_abs_rpm;
        }
        previous_left_drop_rpm = dbg_release_detector_left_drop_rpm;
        previous_right_drop_rpm = dbg_release_detector_right_drop_rpm;
    }

    if (dbg_muzzle_trace_state == 1U && dbg_muzzle_trace_freeze_on_event) {
        uint8_t trigger_source = 0U;
        if (referee_shoot_event_generation != previous_referee_generation)
            trigger_source = RELEASE_OBSERVATION_REFEREE;
        else if (shoot_cmd_recv.friction_mode == FRICTION_ON &&
                 left_abs_rpm > 1000 && right_abs_rpm > 1000 &&
                 previous_left_abs_rpm - left_abs_rpm >= dbg_muzzle_dip_threshold_rpm &&
                 previous_right_abs_rpm - right_abs_rpm >= dbg_muzzle_dip_threshold_rpm)
            trigger_source = RELEASE_OBSERVATION_FRICTION_DECEL;
        if (trigger_source != 0U) {
            dbg_muzzle_trace_trigger_source = trigger_source;
            dbg_muzzle_trace_trigger_time_us = now_us;
            dbg_muzzle_trace_post_remaining = MUZZLE_TRACE_POST_SAMPLES;
            dbg_muzzle_trace_state = 2U;
        }
    } else if (dbg_muzzle_trace_state == 2U) {
        if (dbg_muzzle_trace_post_remaining > 0U) dbg_muzzle_trace_post_remaining--;
        if (dbg_muzzle_trace_post_remaining == 0U) dbg_muzzle_trace_state = 3U;
    }
    previous_left_abs_rpm = left_abs_rpm;
    previous_right_abs_rpm = right_abs_rpm;
    previous_referee_generation = referee_shoot_event_generation;
}

void ShootInit()
{
    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan2,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 8, // 20
                .Ki = 0.5, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 2;
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 3;  // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_r = DJIMotorInit(&friction_config);

        CANComm_Init_Config_s shoot_comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x314,
            .rx_id = 0x313,
        },
        .recv_data_len = 0,
        .send_data_len = sizeof(LoaderPacket),
    };
    shoot_can_comm = CANCommInit(&shoot_comm_conf);


    

    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    //对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
    }
    else // 恢复运行
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
    }

    // 如果上一次触发单发或3发指令的时间加上不应期仍然大于当前时间(尚未休眠完毕),直接返回即可
    // 单发模式主要提供给能量机关激活使用(以及英雄的射击大部分处于单发)
   


    const LoaderPacket request = {
        .rate_hz = shoot_cmd_recv.shoot_rate,
        .mode = shoot_cmd_recv.shoot_mode == SHOOT_OFF
                    ? GIMBAL_LOADER_DISABLED
                    : shoot_cmd_recv.load_mode,
        .fire_request_sequence = shoot_cmd_recv.fire_request_sequence,
    };
    CANCommSend(shoot_can_comm, (uint8_t *)&request);

   


    // // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开启)
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        // 根据收到的弹速设置设定摩擦轮电机参考值,需实测后填入
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            SetFrictionSpeedReference(FRICTION_SPEED_REF_15);
            break;
        case SMALL_AMU_18:
            SetFrictionSpeedReference(FRICTION_SPEED_REF_18);
            break;
        case SMALL_AMU_30:
            SetFrictionSpeedReference(FRICTION_SPEED_REF_30);
            break;
        default: // 注释修正: 未接入裁判系统弹速时, 摩擦轮按 30m/s 档高速预转(40000 deg/s, 与 FRICTION_SPEED_REF_30 一致; 原注释'4000'有误, 不改转速逻辑)
            SetFrictionSpeedReference(FRICTION_SPEED_REF_30);
            break;
        }
    }
    else // 关闭摩擦轮
    {
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
    }

    // 开关弹舱盖
    if (shoot_cmd_recv.lid_mode == LID_CLOSE)
    {
        //...
    }
    else if (shoot_cmd_recv.lid_mode == LID_OPEN)
    {
        //...
    }

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    friction_l_speed = friction_l->measure.speed_aps;

    // VarScope 观测变量赋值(摩擦轮反馈已在 dji_motor.c 低通滤波, loader 为底盘回传值)
    dbg_fric_l_speed = friction_l->measure.speed_aps;
    dbg_fric_r_speed = -friction_r->measure.speed_aps;
    dbg_fric_l_ref = friction_l->motor_controller.speed_PID.Ref;
    dbg_fric_r_ref = friction_r->motor_controller.speed_PID.Ref;
    dbg_fric_l_cur = (float)friction_l->measure.real_current;
    dbg_fric_r_cur = (float)friction_r->measure.real_current;
    dbg_fric_l_out = friction_l->motor_controller.current_PID.Output;
    dbg_fric_r_out = friction_r->motor_controller.current_PID.Output;
    dbg_loader_speed = shoot_feedback_data.loader_speed;
    dbg_loader_cur = shoot_feedback_data.loader_current;
    dbg_loader_cur_ref = shoot_feedback_data.loader_current_ref;
}
