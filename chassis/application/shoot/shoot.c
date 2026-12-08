#include "shoot.h"
#include "motor_def.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "can_comm.h"
#include "gimbal_link.h"
#include "single_shot_contract.h"

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *loader; // 拨盘电机
// static servo_instance *lid; 需要增加弹舱盖
static CANCommInstance *shoot_can_comm;
static float loader_target;
static SingleShotSequenceState fire_sequence_state;
static uint8_t single_shot_hold_active;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自云台板的发射控制信息
static Shoot_Upload_Data_s shoot_feedback_data;

/* Frozen diagnostics: they never participate in control. */
volatile uint32_t dbg_single_requests_accepted;
volatile uint32_t dbg_single_requests_suppressed;
volatile uint32_t dbg_single_sequence_resyncs;
volatile uint8_t dbg_single_last_delta;
volatile float dbg_single_loader_target;

/* Local 1 kHz loader trace. The pocket crossing is an early mechanical marker,
 * not muzzle truth; it is aligned later against the paired friction-wheel
 * transient and referee report. State: 1=armed, 2=post-trigger, 3=frozen. */
#define LOADER_TRACE_CAPACITY 512U
#define LOADER_TRACE_POST_SAMPLES 100U
typedef struct {
    uint32_t time_us;
    float total_angle;
    int16_t raw_rpm, filtered_rpm;
    int16_t raw_current, filtered_current;
    int16_t current_ref, current_out;
    int16_t speed_ref_rpm;
    uint8_t load_mode, shoot_mode;
} LoaderTraceSample_t;
volatile LoaderTraceSample_t dbg_loader_trace[LOADER_TRACE_CAPACITY];
volatile uint16_t dbg_loader_trace_write;
volatile uint16_t dbg_loader_trace_count;
volatile uint16_t dbg_loader_trace_post_remaining;
volatile uint8_t dbg_loader_trace_state = 1U;
volatile uint8_t dbg_loader_trace_freeze_on_event = 1U;
volatile uint8_t dbg_loader_trace_decimation = 1U;
volatile uint32_t dbg_loader_trace_trigger_time_us;

void ShootFastTraceTask(void)
{
    static float last_pocket_angle;
    static uint8_t was_burst;
    static uint8_t trace_decimation_phase;
    if (loader == NULL || dbg_loader_trace_state == 0U ||
        dbg_loader_trace_state == 3U) return;

    const uint32_t now_us = (uint32_t)DWT_GetTimeline_us();
    uint8_t decimation = dbg_loader_trace_decimation;
    if (decimation == 0U) decimation = 1U;
    trace_decimation_phase++;
    const uint8_t record_trace = trace_decimation_phase >= decimation;
    if (record_trace) {
        trace_decimation_phase = 0U;
        const uint16_t index = dbg_loader_trace_write;
        volatile LoaderTraceSample_t *sample = &dbg_loader_trace[index];
        sample->time_us = now_us;
        sample->total_angle = loader->measure.total_angle;
        sample->raw_rpm = loader->measure.raw_rpm;
        sample->filtered_rpm = (int16_t)(loader->measure.speed_aps / 6.0f);
        sample->raw_current = loader->measure.raw_current;
        sample->filtered_current = loader->measure.real_current;
        sample->current_ref = (int16_t)loader->motor_controller.current_PID.Ref;
        sample->current_out = (int16_t)loader->motor_controller.current_PID.Output;
        sample->speed_ref_rpm = (int16_t)(loader->motor_controller.speed_PID.Ref / 6.0f);
        sample->load_mode = (uint8_t)shoot_cmd_recv.load_mode;
        sample->shoot_mode = (uint8_t)shoot_cmd_recv.shoot_mode;
        __DMB();
        dbg_loader_trace_write = (uint16_t)((index + 1U) % LOADER_TRACE_CAPACITY);
        if (dbg_loader_trace_count < LOADER_TRACE_CAPACITY) dbg_loader_trace_count++;
    }

    const uint8_t is_burst = shoot_cmd_recv.load_mode == LOAD_BURSTFIRE &&
                             shoot_cmd_recv.shoot_mode != SHOOT_OFF;
    if (is_burst && !was_burst) last_pocket_angle = loader->measure.total_angle;
    if (dbg_loader_trace_state == 1U && is_burst &&
        dbg_loader_trace_freeze_on_event) {
        float delta = loader->measure.total_angle - last_pocket_angle;
        if (delta < 0.0f) delta = -delta;
        if (delta >= ONE_BULLET_DELTA_ANGLE) {
            last_pocket_angle = loader->measure.total_angle;
            dbg_loader_trace_trigger_time_us = now_us;
            dbg_loader_trace_post_remaining = LOADER_TRACE_POST_SAMPLES;
            dbg_loader_trace_state = 2U;
        }
    } else if (dbg_loader_trace_state == 2U) {
        if (dbg_loader_trace_post_remaining > 0U) dbg_loader_trace_post_remaining--;
        if (dbg_loader_trace_post_remaining == 0U) dbg_loader_trace_state = 3U;
    }
    was_burst = is_burst;
}

void ShootInit()
{
    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp = 5, // 10
                .Ki = 0,
                .Kd = 0.5,
                .MaxOut = 200,
            },
            .speed_PID = {
                .Kp = 10, // 10
                .Ki = 0.5, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 6000,
                .MaxOut = 10000,
            },
            .current_PID = {
                .Kp = 0.5, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 5000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M3508 // 英雄使用m3508
    };
    loader = DJIMotorInit(&loader_config);
    CANComm_Init_Config_s shoot_comm_conf = 
    {

        .can_config = 
        {
            .can_handle = &hcan1,
            .tx_id = 0x313,
            .rx_id = 0x314,
        },
        .recv_data_len = sizeof(LoaderPacket),
        .send_data_len = 0,
    };
    shoot_can_comm = CANCommInit(&shoot_comm_conf);


}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    if (CANCommIsOnline(shoot_can_comm))
    {
        LoaderPacket request;
        uint32_t first_us, complete_us;
        CANCommSnapshot(shoot_can_comm, &request, &first_us, &complete_us);
        const uint32_t packet_age_us=(uint32_t)DWT_GetTimeline_us()-complete_us;
        if(request.mode==GIMBAL_LOADER_DISABLED || request.mode==LOAD_STOP ||
           request.mode==LOAD_1_BULLET || request.mode==LOAD_3_BULLET ||
           request.mode==LOAD_BURSTFIRE || request.mode==LOAD_REVERSE) {
            const uint8_t continuous_fresh=request.mode==LOAD_BURSTFIRE &&
                packet_age_us<=CONTINUOUS_FIRE_COMMAND_TIMEOUT_US;
            shoot_cmd_recv.load_mode = request.mode==GIMBAL_LOADER_DISABLED ||
                (request.mode==LOAD_BURSTFIRE && !continuous_fresh)
                    ? LOAD_STOP:request.mode;
            shoot_cmd_recv.shoot_rate = request.rate_hz;
            shoot_cmd_recv.shoot_mode = request.mode == GIMBAL_LOADER_DISABLED ||
                (request.mode==LOAD_BURSTFIRE && !continuous_fresh)
                    ? SHOOT_OFF:SHOOT_ON;

            uint8_t resynchronized;
            const uint8_t delta = SingleShotSequenceConsume(
                &fire_sequence_state, request.fire_request_sequence,
                request.mode == GIMBAL_LOADER_DISABLED, 16U,
                &resynchronized);
            if (request.mode == GIMBAL_LOADER_DISABLED)
                single_shot_hold_active = 0U;
            if (resynchronized)
                ++dbg_single_sequence_resyncs;
            if (delta != 0U)
            {
#if SINGLE_SHOT_EXECUTION_ENABLED
                if (!single_shot_hold_active)
                    loader_target = loader->measure.total_angle;
                loader_target += (float)delta * ONE_BULLET_DELTA_ANGLE;
                single_shot_hold_active = 1U;
                dbg_single_requests_accepted += delta;
                dbg_single_last_delta = delta;
#else
                /* Consume while disabled so old requests cannot replay when
                 * the launcher is deliberately enabled in a later session. */
                dbg_single_requests_suppressed += delta;
                dbg_single_last_delta = delta;
#endif
            }
        }
    }
    else
    {
        shoot_cmd_recv.shoot_mode = SHOOT_OFF;
        shoot_cmd_recv.load_mode = LOAD_STOP;
    }

#if !SINGLE_SHOT_EXECUTION_ENABLED && !CONTINUOUS_FIRE_EXECUTION_ENABLED
    /* Current deployment contract: keep the complete request/queue logic
     * alive for diagnostics, but suppress every legacy and new loader mode at
     * the only actuator owner. This also covers keyboard single/three/burst
     * modes and prevents an old caller from bypassing the vision-side gate. */
    shoot_cmd_recv.shoot_mode = SHOOT_OFF;
    shoot_cmd_recv.load_mode = LOAD_STOP;
    single_shot_hold_active = 0U;
#endif

#if !SINGLE_SHOT_EXECUTION_ENABLED && CONTINUOUS_FIRE_EXECUTION_ENABLED
    /* Keep the untuned single-shot actuator disabled without suppressing the
     * separately requested sustained-fire mode. */
    if(shoot_cmd_recv.load_mode!=LOAD_BURSTFIRE) {
        shoot_cmd_recv.shoot_mode=SHOOT_OFF;
        shoot_cmd_recv.load_mode=LOAD_STOP;
        single_shot_hold_active=0U;
    }
#endif


    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(loader);
    }
    else // 恢复运行
    {
        DJIMotorEnable(loader);
    }

    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    switch (shoot_cmd_recv.load_mode)
    {
    // 停止拨盘
    case LOAD_STOP:
        if (single_shot_hold_active)
        {
            /* Keep the exact accumulated pocket target after the request
             * pulse returns to LOAD_STOP. Speed-zero alone can creep. */
            DJIMotorOuterLoop(loader, ANGLE_LOOP);
            DJIMotorSetRef(loader, loader_target);
        }
        else
        {
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, 0);
        }
        break;
    // 单发模式,根据鼠标按下的时间,触发一次之后需要进入不响应输入的状态(否则按下的时间内可能多次进入,导致多次发射)
    case LOAD_1_BULLET:                                                                     // 激活能量机关/干扰对方用,英雄用.
        if (single_shot_hold_active)
        {
            DJIMotorOuterLoop(loader, ANGLE_LOOP);
            DJIMotorSetRef(loader, loader_target);
        }
        break;
    // 三连发,如果不需要后续可能删除
    case LOAD_3_BULLET:
        DJIMotorOuterLoop(loader, ANGLE_LOOP);                                                  // 切换到速度环
        DJIMotorSetRef(loader, loader->measure.total_angle + 3 * ONE_BULLET_DELTA_ANGLE); // 增加3发
        break;
    // 连发模式：速度闭环，射频由上游显式下发；当前测试基准为8Hz。
    case LOAD_BURSTFIRE:
        single_shot_hold_active = 0U;
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8);
        // x颗/秒换算成速度: 已知一圈的载弹量,由此计算出1s需要转的角度,注意换算角速度(DJIMotor的速度单位是angle per second)
        break;
    // 拨盘反转,对速度闭环,后续增加卡弹检测(通过裁判系统剩余热量反馈和电机电流)
    // 也有可能需要从switch-case中独立出来
    case LOAD_REVERSE:
        single_shot_hold_active = 0U;
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        // ...
        break;
    default:
        break; /* Keep the last command; a later valid packet can recover. */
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
    shoot_feedback_data.loader_angle = loader->measure.total_angle;
    shoot_feedback_data.loader_speed = loader->measure.speed_aps;
    shoot_feedback_data.loader_current = loader->measure.real_current;
    // 拨盘给定电流 ref: 速度环输出经 DJIMotorControl 写入 current_PID.Ref
    shoot_feedback_data.loader_current_ref = loader->motor_controller.current_PID.Ref;
    dbg_single_loader_target = loader_target;



    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
}
