// app
#include "robot_def.h"

// Temporary yaw step test. Set to 0 to remove this test behavior.
#define YAW_STEP_TEST_ENABLE 0 // 改动清单B: 关闭云台 yaw 扫描测试(自走), 恢复视觉正常交回控制权
#define YAW_STEP_TEST_ANGLE 90.0f

#if YAW_STEP_TEST_ENABLE
volatile float yaw_test_key_rise;
volatile float yaw_test_target;
static uint8_t yaw_test_last_key_count;
#endif

#include "robot_cmd.h"
#include "gimbal.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "sp_protocol.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
#include "gimbal_local_control.h"
#include "shoot.h"
#include "shoot_gate_logic.h"
#include "single_shot_contract.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
// module(遥控转发帧组帧用)
#include "crc8.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>

/* Initial commissioning limits, shared with FF temporary navigation. These
 * constrain operator input, not the external vision PVA. */
#define CHASSIS_MANUAL_MAX_MM_S 400.0f
#define CHASSIS_NAV_MAX_M_S 0.4f
#define CHASSIS_NAV_MAX_WZ_RAD_S 1.0f
#define CHASSIS_NAV_TIMEOUT_MS 100U

static void LimitPlanarSpeed(float *vx, float *vy, float limit)
{
    const float magnitude = sqrtf((*vx) * (*vx) + (*vy) * (*vy));
    if (magnitude > limit) {
        const float factor = limit / magnitude;
        *vx *= factor; *vy *= factor;
    }
}

// 裁判系统真实弹速反馈(m/s), 定义于 referee_task.c, 取值自裁判 0x0207 ShootData.bullet_speed
extern volatile float dbg_bullet_speed;

// VarScope 观测变量: 视觉SP下发 yaw 命令(deg) / 实际写入云台 yaw 目标(deg)
volatile float dbg_vision_yaw_cmd = 0.0f;
volatile float dbg_gimbal_yaw_ref = 0.0f;
// 视觉SP下发 yaw 目标全局变量(robot_def.h extern 声明):
//   视觉分支每周期写入, gimbal 任务优先引用; 非视觉/掉帧时置 invalid, 回退遥控链路
volatile float vision_yaw_target_deg = 0.0f;
volatile uint8_t vision_yaw_target_valid = 0;
/* Manual-stick shaping is separate from external vision PVA. */
static float manual_yaw_velocity_deg_s;
static uint8_t manual_pva_subtick;
// VarScope 观测变量: 视觉SP下发 pitch 原始值(rad) / 取反转deg后的命令(deg)
volatile float dbg_vision_pitch = 0.0f;
volatile float dbg_vision_pitch_cmd = 0.0f;

// VarScope 观测变量: 遥控器摇杆/拨轮原始值(桥接 rc_data[TEMP].rc.*, 用于验证中位残留)
volatile float dbg_rc_rocker_l_ = 0.0f; // 左水平
volatile float dbg_rc_rocker_l1 = 0.0f; // 左竖直
volatile float dbg_rc_rocker_r_ = 0.0f; // 右水平
volatile float dbg_rc_rocker_r1 = 0.0f; // 右竖直
volatile float dbg_rc_dial      = 0.0f; // 拨轮
volatile float dbg_shoot_gate_error_rad = NAN;
volatile uint8_t dbg_shoot_gate_armed = 0;
volatile uint8_t dbg_shoot_gate_aligned = 0;
volatile uint8_t dbg_shoot_gate_generation_match = 0;
/* Runtime-only launcher calibration parameter.  It is intentionally local to
 * the gimbal command producer and is forwarded in the existing compact loader
 * packet; changing it does not add CAN traffic or alter the PVA contract. */
volatile float dbg_continuous_fire_rate_hz = CONTINUOUS_FIRE_RATE_HZ;

static float ContinuousFireRateHz(void)
{
    const float rate = dbg_continuous_fire_rate_hz;
    return isfinite(rate) && rate >= 1.0f && rate <= 16.0f
               ? rate
               : CONTINUOUS_FIRE_RATE_HZ;
}

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

static float LimitPitchTarget(float pitch_target)
{
    if (pitch_target > PITCH_MAX_ANGLE)
        return PITCH_MAX_ANGLE;
    if (pitch_target < PITCH_MIN_ANGLE)
        return PITCH_MIN_ANGLE;
    return pitch_target;
}

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
#include "gimbal_link.h"
#include "gimbal_geometry_config.h"
static CANCommInstance *cmd_can_comm; // 双板通信

uint32_t RobotCMDChassisWheel(ChassisWheelPacket *wheel, uint32_t *sample_us)
{
    uint32_t first_us, complete_us;
    if (!cmd_can_comm || !CANCommIsOnline(cmd_can_comm)) return 0U;
    const uint32_t generation=CANCommSnapshot(cmd_can_comm,wheel,&first_us,&complete_us);
    if (!generation || !wheel->valid || wheel->sample_age_us > 20000U) return 0U;
    *sample_us=first_us-wheel->sample_age_us;
    return generation;
}
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关

static RC_ctrl_t rc_snapshot[2];
static RC_ctrl_t *rc_data=rc_snapshot;              // 遥控器数据,初始化时返回
static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
/* SP mode=2 is an event pulse, not a level-controlled burst. Process each
 * received SP generation once and carry a compact monotonic count over CAN. */
static uint32_t fire_request_last_generation;
static uint8_t fire_request_last_sp_mode;
static uint8_t fire_request_sequence;

static Robot_Status_e robot_state; // 机器人整体工作状态
static gimbal_mode_e previous_gimbal_mode = GIMBAL_ZERO_FORCE;
static uint8_t previous_left_switch;

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;
static uint8_t keyboard_shoot_allowed;
static uint8_t keyboard_shoot_last_key_count;
volatile uint8_t keyboard_shoot_fire_active;
#if YAW_STEP_TEST_ENABLE
static void YawStepTestSet(uint8_t keyboard_mode)
{
    uint8_t key_count = rc_data[TEMP].key_count[KEY_PRESS][Key_X];

    yaw_test_key_rise = 0.0f;
    if (keyboard_mode && key_count != yaw_test_last_key_count)
    {
        gimbal_cmd_send.yaw += YAW_STEP_TEST_ANGLE;
        yaw_test_key_rise = 1.0f;
    }

    yaw_test_last_key_count = key_count;
    yaw_test_target = gimbal_cmd_send.yaw;
}
#endif

void RobotCMDInit()
{
    // BMI088_Init_Config_s bmi088_config = {
    //     .cali_mode = BMI088_CALIBRATE_ONLINE_MODE,
    //     .work_mode = BMI088_BLOCK_TRIGGER_MODE,
    //     .spi_acc_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOA,
    //         .cs_pin = GPIO_PIN_4,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .acc_int_config = {
    //         .GPIOx = GPIOC,
    //         .GPIO_Pin = GPIO_PIN_4,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .spi_gyro_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOB,
    //         .cs_pin = GPIO_PIN_0,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .gyro_int_config = {
    //         .GPIO_Pin = GPIO_PIN_5,
    //         .GPIOx = GPIOC,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .heat_pwm_config = {
    //         .htim = &htim10,
    //         .channel = TIM_CHANNEL_1,
    //         .period = 1,
    //     },
    //     .heat_pid_config = {
    //         .Kp = 0.5,
    //         .Ki = 0,
    //         .Kd = 0,
    //         .DeadBand = 0.1,
    //         .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    //         .IntegralLimit = 100,
    //         .MaxOut = 100,
    //     },
    // };
    //bmi088_test = BMI088Register(&bmi088_config);
   RemoteControlInit(&huart3);   // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(ChassisWheelPacket),
        .send_data_len = sizeof(ChassisDrivePacket),
    };
    cmd_can_comm = CANCommInit(&comm_conf);

#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch =
        (PITCH_MAX_ANGLE + PITCH_MIN_ANGLE) * 0.5f;

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    static float angle;
    angle = gimbal_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度
#if YAW_ECD_GREATER_THAN_4096                               // 如果大于180度
    if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle > 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
#else // 小于180度
    if (angle > YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
#endif
    /* The chassis receives gun-frame RC translation and rotates it to wheel
     * axes using -offset_angle.  Independent LiDAR displacement shows the
     * physical travel axis +28 deg from the old gun-frame estimate, so add
     * the measured correction here.  Navigation body-frame commands bypass
     * this offset and remain unchanged. */
    chassis_cmd_send.offset_angle = remainderf(
        chassis_cmd_send.offset_angle + CHASSIS_GUN_YAW_CALIBRATION_DEG, 360.0f);
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{
    // 云台参数,确定云台控制数据
    if (switch_is_mid(rc_data[TEMP].rc.switch_left)) // 左侧开关状态为[中],视觉模式
    {
        // 待添加,视觉会发来和目标的误差,同样将其转化为total angle的增量进行控制
        // ...
    }
    // 左侧开关状态为[下],纯遥控器拨杆控制(视觉模式左[中]已由VisionAimSet独占, 此处不再引用vision_recv_data避免空指针)
    if (switch_is_down(rc_data[TEMP].rc.switch_left))
    { // 按照摇杆的输出大小进行角度增量,增益系数需调整
        /* Manual control submits the same 20 ms PVA segments as the host
         * path.  The 1 kHz gimbal task expands each segment; RobotCMDTask must
         * not replace the reference every 5 ms with a different time base. */
        if(manual_pva_subtick==0U) {
            const float segment_s=.020f;
            const float old_velocity_deg_s=manual_yaw_velocity_deg_s;
            const float yaw_target_velocity_deg_s=abs(rc_data[TEMP].rc.rocker_l_)>20?
                .2f*(float)rc_data[TEMP].rc.rocker_l_:0.0f;
            /* Bound only the manual reference acceleration.  External vision
             * PVA and the 1 kHz LQR/ESO controller remain unchanged. */
            const float max_velocity_step_deg_s=20.0f*RAD_2_DEGREE*segment_s;
            float velocity_step_deg_s=yaw_target_velocity_deg_s-old_velocity_deg_s;
            if(velocity_step_deg_s>max_velocity_step_deg_s)
                velocity_step_deg_s=max_velocity_step_deg_s;
            else if(velocity_step_deg_s< -max_velocity_step_deg_s)
                velocity_step_deg_s= -max_velocity_step_deg_s;
            manual_yaw_velocity_deg_s=old_velocity_deg_s+velocity_step_deg_s;
            if(gimbal_cmd_send.manual_origin_ready)
                gimbal_cmd_send.yaw+=old_velocity_deg_s*segment_s;
            gimbal_cmd_send.yaw_vel=manual_yaw_velocity_deg_s;
            gimbal_cmd_send.yaw_acc=0.0f;
            if (abs(rc_data[TEMP].rc.rocker_l1) > 20)
                gimbal_cmd_send.pitch += 0.004f * (float)rc_data[TEMP].rc.rocker_l1;
            gimbal_cmd_send.pitch_vel=0.0f;
            gimbal_cmd_send.pitch_acc=0.0f;
        }
        manual_pva_subtick=(uint8_t)((manual_pva_subtick+1U)&3U);
    }
    // 云台软件限位

    // 底盘参数,目前没有加入小陀螺(调试似乎暂时没有必要),系数需要调整
    chassis_cmd_send.vx = abs(rc_data[TEMP].rc.rocker_r_) > 20 ?
        CHASSIS_MANUAL_MAX_MM_S * (float)rc_data[TEMP].rc.rocker_r_ / 660.0f : 0.0f;
    chassis_cmd_send.vy = abs(rc_data[TEMP].rc.rocker_r1) > 20 ?
        CHASSIS_MANUAL_MAX_MM_S * (float)rc_data[TEMP].rc.rocker_r1 / 660.0f : 0.0f;
    LimitPlanarSpeed(&chassis_cmd_send.vx, &chassis_cmd_send.vy,
                     CHASSIS_MANUAL_MAX_MM_S);

    // 发射参数
    if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[上],弹舱打开
        ;                                            // 弹舱舵机控制,待添加servo_motor模块,开启
    else
        ; // 弹舱舵机控制,待添加servo_motor模块,关闭

    // 摩擦轮控制,拨轮向上打为负,向下为正
    if (rc_data[TEMP].rc.dial < -100) // 向上超过100,打开摩擦轮
        shoot_cmd_send.friction_mode = FRICTION_ON;
    else
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    // 拨弹控制,遥控器固定为一种拨弹模式,可自行选择
    if (rc_data[TEMP].rc.dial < -500)
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    else
        shoot_cmd_send.load_mode = LOAD_STOP;
    // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,
    shoot_cmd_send.shoot_rate = ContinuousFireRateHz();

    // VarScope 桥接: 摇杆/拨轮原始值(中位残留验证), rc_data 由 RemoteControlInit 赋值, 进入本函数前已判空
    dbg_rc_rocker_l_ = (float)rc_data[TEMP].rc.rocker_l_;
    dbg_rc_rocker_l1 = (float)rc_data[TEMP].rc.rocker_l1;
    dbg_rc_rocker_r_ = (float)rc_data[TEMP].rc.rocker_r_;
    dbg_rc_rocker_r1 = (float)rc_data[TEMP].rc.rocker_r1;
    dbg_rc_dial      = (float)rc_data[TEMP].rc.dial;
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{
    uint8_t key_count;
    float keyboard_speed;

    gimbal_cmd_send.yaw += (float)rc_data[TEMP].mouse.x / 660 * 10; // 系数待测
    gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 10;

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
        shoot_cmd_send.bullet_speed = 15;
        break;
    case 1:
        shoot_cmd_send.bullet_speed = 18;
        break;
    default:
        shoot_cmd_send.bullet_speed = 30;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置发射模式
    {
    case 0:
        shoot_cmd_send.load_mode = LOAD_STOP;
        break;
    case 1:
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
        break;
    case 2:
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
        break;
    default:
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键开关弹舱
    {
    case 0:
        shoot_cmd_send.lid_mode = LID_OPEN;
        break;
    default:
        shoot_cmd_send.lid_mode = LID_CLOSE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
    case 0:
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        break;
    default:
        shoot_cmd_send.friction_mode = FRICTION_ON;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
    {
    case 0:
        chassis_cmd_send.chassis_speed_buff = 40;
        break;
    case 1:
        chassis_cmd_send.chassis_speed_buff = 60;
        break;
    case 2:
        chassis_cmd_send.chassis_speed_buff = 80;
        break;
    default:
        chassis_cmd_send.chassis_speed_buff = 100;
        break;
    }
    switch (rc_data[TEMP].key[KEY_PRESS].shift) // 待添加 按shift允许超功率 消耗缓冲能量
    {
    case 1:

        break;

    default:

        break;
    }

    key_count = rc_data[TEMP].key_count[KEY_PRESS][Key_G]; // 切换发弹许可模式，上电后默认关闭发弹，按G后解锁发弹。

    keyboard_speed = KEYBOARD_CHASSIS_BASE_SPEED *
                     (float)chassis_cmd_send.chassis_speed_buff * 0.01f;
    if (rc_data[TEMP].key[KEY_PRESS].shift)
        keyboard_speed *= KEYBOARD_SHIFT_SPEED_SCALE;

    chassis_cmd_send.vx = rc_data[TEMP].key[KEY_PRESS].d * keyboard_speed -
                          rc_data[TEMP].key[KEY_PRESS].a * keyboard_speed;
    chassis_cmd_send.vy = rc_data[TEMP].key[KEY_PRESS].w * keyboard_speed -
                          rc_data[TEMP].key[KEY_PRESS].s * keyboard_speed;

    if (key_count != keyboard_shoot_last_key_count)
        keyboard_shoot_allowed = !keyboard_shoot_allowed;
    keyboard_shoot_last_key_count = key_count;

    keyboard_shoot_fire_active = 0;
    if (!keyboard_shoot_allowed)
    {
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    else if (rc_data[TEMP].mouse.press_l)
    {
        // The left mouse button reuses the friction-wheel start action and adds feeding.
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        shoot_cmd_send.shoot_rate = ContinuousFireRateHz();
        keyboard_shoot_fire_active = 1;
    }
    else
    {
        // F controls pre-spin; feeding is only enabled by the left mouse button.
        shoot_cmd_send.shoot_mode = shoot_cmd_send.friction_mode == FRICTION_ON
                                         ? SHOOT_ON
                                         : SHOOT_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
}

/**
 * @brief 左开关[中]视觉自瞄(改动清单C-绝对角直导). 视觉端(tongjiceshi)经 SP 下发
 *        yaw/pitch 为【世界系绝对角度】(含目标角与机械偏差补偿, 视觉端已用云台四元数
 *        旋转融合当前姿态), 故直接作为云台/底盘目标下发, 禁止再叠加自身 INS 基准
 *        (绝对角 + INS 会双倍偏). 符号仍在消费口取反(见 VISION_YAW_SIGN).
 *        yaw 得到云台绝对目标后经 CAN1 0x350 发底盘板执行(底盘 yaw 环跟随该角度);
 *        pitch 云台板本地闭环(经 gimbal_cmd_send.pitch 送至云台角度环).
 *        外部视觉PVA的坐标合同固定为世界系。右开关仍可决定底盘行为和是否使能，
 *        但不得选择或改变视觉PVA的坐标系；关节系仅供遥控器/本地调试输入使用。
 */
/* The 1 kHz gimbal task owns PVA consumption. This task only mirrors
 * legacy diagnostic fields and retains the approved SP firing compatibility. */
static void VisionAimSet(void)
{
    SP_VisionToGimbal_t sp;
    uint64_t epoch;
    const uint32_t generation=SPProtocolSnapshot(&sp,&epoch);
    const uint32_t age=(uint32_t)DWT_GetTimeline_us()-(uint32_t)epoch;
    const uint8_t fresh=generation && age<GIMBAL_EXTERNAL_COMMAND_TIMEOUT_US;
    gimbal_cmd_send.yaw_vel=gimbal_cmd_send.yaw_acc=0;
    gimbal_cmd_send.pitch_vel=gimbal_cmd_send.pitch_acc=0;
    shoot_cmd_send.shoot_mode=SHOOT_OFF;
    shoot_cmd_send.friction_mode=FRICTION_OFF;
    shoot_cmd_send.load_mode=LOAD_STOP;
    if(fresh && generation!=fire_request_last_generation) {
        if(sp.mode==2U && fire_request_last_sp_mode!=2U)
            ++fire_request_sequence;
        fire_request_last_sp_mode=sp.mode;
        fire_request_last_generation=generation;
    }
    shoot_cmd_send.fire_request_sequence=fire_request_sequence;
    dbg_shoot_gate_error_rad=NAN;
    dbg_shoot_gate_armed=ShootGateArmed(rc_data[TEMP].rc.switch_left,
                                       rc_data[TEMP].rc.switch_right);
    dbg_shoot_gate_aligned=0;
    dbg_shoot_gate_generation_match=0;

    /* Left-middle + right-middle is the no-feed pre-spin position.  Moving
     * only the right switch down must start feeding with wheels already at
     * speed; starting the loader and both wheels together launches the first
     * rounds while one wheel is still accelerating. */
    const uint8_t friction_prearmed =
        rc_data[TEMP].rc.switch_left == SHOOT_GATE_ARMED_LEFT_SWITCH &&
        (switch_is_mid(rc_data[TEMP].rc.switch_right) || dbg_shoot_gate_armed);
    if(friction_prearmed) {
        shoot_cmd_send.shoot_mode=SHOOT_ON;
        shoot_cmd_send.friction_mode=FRICTION_ON;
        shoot_cmd_send.bullet_speed=(Bullet_Speed_e)SHOOT_GATE_BULLET_SPEED_M_S;
    }
    /* Temporary field-debug contract.  Keep this before every SP-dependent
     * early return: left-middle/right-down must feed at 8 Hz even when the
     * upper computer is absent, stale, or publishing a non-fire mode. */
    if(dbg_shoot_gate_armed && REMOTE_ONLY_DEBUG_CONTINUOUS_FIRE &&
       CONTINUOUS_FIRE_EXECUTION_ENABLED) {
        shoot_cmd_send.shoot_mode=SHOOT_ON;
        shoot_cmd_send.friction_mode=FRICTION_ON;
        shoot_cmd_send.load_mode=LOAD_BURSTFIRE;
        shoot_cmd_send.shoot_rate=ContinuousFireRateHz();
        shoot_cmd_send.bullet_speed=(Bullet_Speed_e)SHOOT_GATE_BULLET_SPEED_M_S;
    }

    /* Bench-only pitch tuning frames. They update controller parameters but
     * never become a motion reference and can never request firing. Keeping
     * the three modes explicit prevents an unsupported mode from accidentally
     * entering the production motion path. */
    if(fresh && sp.mode==126U) {
        PitchLqiSetPrimaryParams(sp.yaw,sp.yaw_vel,sp.yaw_acc,
                                 sp.pitch,sp.pitch_vel,sp.pitch_acc);
        vision_yaw_target_valid=0;
        return;
    }
    if(fresh && sp.mode==125U) {
        PitchLqiSetFeedforwardParams(sp.yaw,sp.yaw_vel,sp.yaw_acc,
                                     sp.pitch,sp.pitch_vel,sp.pitch_acc);
        vision_yaw_target_valid=0;
        return;
    }
    if(fresh && sp.mode==124U) {
        PitchLqiSetLowSpeedParams(sp.yaw,sp.yaw_vel,sp.yaw_acc,
                                  sp.pitch,sp.pitch_vel,sp.pitch_acc);
        vision_yaw_target_valid=0;
        return;
    }
    if(fresh && sp.mode==123U) {
        PitchLqiSetLoadMap01(sp.yaw,sp.yaw_vel,sp.yaw_acc,
                             sp.pitch,sp.pitch_vel,sp.pitch_acc);
        vision_yaw_target_valid=0;
        return;
    }
    if(fresh && sp.mode==122U) {
        PitchLqiSetLoadMap2(sp.yaw,sp.yaw_vel,sp.yaw_acc,
                            sp.pitch,sp.pitch_vel,sp.pitch_acc);
        vision_yaw_target_valid=0;
        return;
    }

    vision_yaw_target_valid=fresh && (sp.mode==1 || sp.mode==2 || sp.mode==3);
    if(!vision_yaw_target_valid)return;
    gimbal_cmd_send.yaw=-sp.yaw*RAD_2_DEGREE;
    gimbal_cmd_send.pitch=-sp.pitch*RAD_2_DEGREE;
    gimbal_cmd_send.yaw_vel=-sp.yaw_vel*RAD_2_DEGREE;
    gimbal_cmd_send.yaw_acc=-sp.yaw_acc;
    gimbal_cmd_send.pitch_vel=-sp.pitch_vel;
    gimbal_cmd_send.pitch_acc=-sp.pitch_acc;
    gimbal_cmd_send.pva_generation=generation;
    gimbal_cmd_send.pva_rx_time_us=epoch;
    vision_yaw_target_deg=dbg_vision_yaw_cmd=gimbal_cmd_send.yaw;
    dbg_vision_pitch=sp.pitch;dbg_vision_pitch_cmd=gimbal_cmd_send.pitch;
    /* The upper computer proposes PVA; the 1 kHz gimbal controller owns the
     * exact expanded reference and IMU-derived actual direction.  Fire only
     * after that same SP generation has reached the controller and the 2-D
     * angular error matches Tongji's FeedbackFireGate definition. */
    uint32_t tracked_generation=0;
    float yaw_error=0.0f,pitch_error=0.0f;
    if(dbg_shoot_gate_armed &&
       GimbalGetWorldAimError(&tracked_generation,&yaw_error,&pitch_error)) {
        dbg_shoot_gate_error_rad=ShootGateAlignmentError(yaw_error,pitch_error);
        dbg_shoot_gate_generation_match=tracked_generation==generation;
        dbg_shoot_gate_aligned=ShootGateMayFeed(
            dbg_shoot_gate_armed,sp.mode==2U,
            SHOOT_GATE_ALIGNMENT_ENABLED,
            dbg_shoot_gate_generation_match,yaw_error,pitch_error);
    }
    /* With the optional MCU alignment gate disabled, preserve the original
     * mode=2 burst semantics even before a local error sample is available. */
    if(dbg_shoot_gate_armed && sp.mode==2U && !SHOOT_GATE_ALIGNMENT_ENABLED)
        dbg_shoot_gate_aligned=1;
    if(dbg_shoot_gate_aligned && SINGLE_SHOT_EXECUTION_ENABLED) {
        shoot_cmd_send.load_mode=LOAD_1_BULLET;
    }
    /* Mode 3 is a refreshed level, not a sequence-counted pulse.  Motion may
     * retain the last reference longer, but feeding stops unless a complete
     * SP frame has refreshed the level within 30 ms. */
    if(dbg_shoot_gate_armed && sp.mode==3U &&
       generation && age<CONTINUOUS_FIRE_COMMAND_TIMEOUT_US &&
       CONTINUOUS_FIRE_EXECUTION_ENABLED) {
        shoot_cmd_send.load_mode=LOAD_BURSTFIRE;
        shoot_cmd_send.shoot_rate=ContinuousFireRateHz();
    }
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
    /* Emergency stop is a level, never a latched state.  The former
     * `robot_state == ROBOT_STOP` condition made one transient dial sample
     * suppress every later friction/load command until the right switch was
     * moved through UP.  That conflicts with the right-middle pre-spin /
     * right-down continuous-fire contract. */
    if (rc_data[TEMP].rc.dial > 300)
    {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    else
    {
        robot_state = ROBOT_READY;
    }
    if(gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE) {
        shoot_cmd_send.shoot_mode=SHOOT_OFF;
        shoot_cmd_send.friction_mode=FRICTION_OFF;
        shoot_cmd_send.load_mode=LOAD_STOP;
    }
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
/* A chassis restart/feedback outage invalidates the manual hold origin.
 * Resynchronize once on fresh feedback; external PVA remains untouched. */
static void SyncManualJointReference(uint8_t source_changed,uint8_t from_zero,
                                     uint8_t mode_changed)
{
    static uint8_t was_ready;
    float yaw=0,pitch=0;
    uint8_t ready=0;
    if(source_changed || from_zero || mode_changed)gimbal_cmd_send.manual_origin_ready=0;
    if(!switch_is_mid(rc_data[TEMP].rc.switch_left)) {
        if(gimbal_cmd_send.gimbal_mode==GIMBAL_FREE_MODE)
            ready=GimbalGetJointPose(&yaw,&pitch);
        else if(gimbal_cmd_send.gimbal_mode==GIMBAL_GYRO_MODE) {
            float q[4],yv,pv;
            ready=GimbalGetWorldFeedback(q,&yaw,&yv,&pitch,&pv,0);
        }
    }
    if(ready && (source_changed || from_zero || mode_changed || !was_ready)) {
        gimbal_cmd_send.yaw=-yaw*RAD_2_DEGREE;
        gimbal_cmd_send.pitch=pitch*RAD_2_DEGREE;
        gimbal_cmd_send.yaw_vel=gimbal_cmd_send.yaw_acc=0;
        gimbal_cmd_send.pitch_vel=gimbal_cmd_send.pitch_acc=0;
        gimbal_cmd_send.manual_origin_ready=1;
    }
    was_ready=ready;
}

void RobotCMDTask()
{
    RemoteControlSnapshot(&rc_snapshot[TEMP]);
    chassis_cmd_send.vx=chassis_cmd_send.vy=0;
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    /* No unused heat/color/bullet-speed telemetry on the inter-board link. */
#endif // GIMBAL_BOARD
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();
    // 右开关决定底盘行为和是否使能；它只在人工输入时选择反馈模式。
    // 左中视觉输入始终是世界系，右开关不得重新解释外部PVA。
    // 原实现把这段逻辑放在手动/键鼠分支内，导致上电即处于视觉挡时永远保持零力。
    if (!INS.ready)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    }
    else if (switch_is_down(rc_data[TEMP].rc.switch_right))
    {
        /* Independent chassis spin has been removed. Right-down keeps the
         * gimbal world loop but cannot request a chassis angular velocity. */
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        chassis_cmd_send.wz = 0.0f;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right) ||
             (switch_is_mid(rc_data[TEMP].rc.switch_left) &&
              switch_is_up(rc_data[TEMP].rc.switch_right)))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        /* Manual control uses the same IMU/world feedback in both enabled
         * right-switch positions. Joint/encoder feedback is not selectable.
         * In visual mode only, right-up is an energy-saving aim position:
         * keep the exact same world-PVA loop as right-middle while
         * VisionAimSet leaves both friction wheels and the loader stopped. */
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else
    {
        /* Right switch up is the explicit no-control position.  Leaving this
         * branch unwritten retained the previous mode, so a later SP frame
         * could re-enable both axes after the operator selected no control. */
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    }
    /* A source change must start at measured pose.  Otherwise visual-off to
     * manual re-enables the loop with a stale target and creates a yaw step. */
    const uint8_t left_switch=rc_data[TEMP].rc.switch_left;
    const uint8_t source_changed=left_switch!=previous_left_switch;
    SyncManualJointReference(source_changed,
        previous_gimbal_mode==GIMBAL_ZERO_FORCE && gimbal_cmd_send.gimbal_mode!=GIMBAL_ZERO_FORCE,
        previous_gimbal_mode!=gimbal_cmd_send.gimbal_mode);
    if(source_changed && switch_is_down(left_switch)) {
        manual_yaw_velocity_deg_s=0.0f;
        manual_pva_subtick=0U;
    }
    previous_left_switch=left_switch;

    // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试/键鼠/视觉
    if (switch_is_down(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[下],遥控器控制
    {
        vision_yaw_target_valid = 0; // 非视觉模式: 视觉目标无效, gimbal 回退遥控链路
        RemoteControlSet();
    }
    else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[上],键盘控制
    {
        vision_yaw_target_valid = 0; // 非视觉模式: 视觉目标无效, gimbal 回退遥控链路
        MouseKeySet();
    }
    else if(switch_is_mid(rc_data[TEMP].rc.switch_left))
    {
        VisionAimSet();
        /* All three enabled visual switch positions may consume the same
         * body-frame navigation command. Right-up keeps the friction wheels
         * and loader stopped in VisionAimSet, but does not disable driving. */
        if (chassis_cmd_send.chassis_mode != CHASSIS_ZERO_FORCE)
        {
            float vx, vy, wz;
            uint32_t age_ms;
            chassis_cmd_send.chassis_mode = CHASSIS_NAV_BODY;
            chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0.0f;
            if (SPProtocolNavigationSnapshot(&vx, &vy, &wz, &age_ms) &&
                age_ms <= CHASSIS_NAV_TIMEOUT_MS &&
                isfinite(vx) && isfinite(vy) && isfinite(wz))
            {
                LimitPlanarSpeed(&vx, &vy, CHASSIS_NAV_MAX_M_S);
                if (wz > CHASSIS_NAV_MAX_WZ_RAD_S) wz = CHASSIS_NAV_MAX_WZ_RAD_S;
                if (wz < -CHASSIS_NAV_MAX_WZ_RAD_S) wz = -CHASSIS_NAV_MAX_WZ_RAD_S;
                chassis_cmd_send.vx = vx * 1000.0f;
                chassis_cmd_send.vy = vy * 1000.0f;
                chassis_cmd_send.wz = wz * RAD_2_DEGREE;
                chassis_cmd_send.offset_angle = 0.0f;
            }
        }
    }
    else vision_yaw_target_valid=0;
    if(!switch_is_down(rc_data[TEMP].rc.switch_left)) {
        manual_yaw_velocity_deg_s=0.0f;
        manual_pva_subtick=0U;
    }

#if YAW_STEP_TEST_ENABLE
    YawStepTestSet(switch_is_up(rc_data[TEMP].rc.switch_left));
#endif

    gimbal_cmd_send.pitch = LimitPitchTarget(gimbal_cmd_send.pitch);

    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    /* Keep keyboard and manual paths inside the same commissioning envelope;
     * a mode switch cannot carry an excessive old translational command. */
    if (chassis_cmd_send.chassis_mode == CHASSIS_NO_FOLLOW)
        LimitPlanarSpeed(&chassis_cmd_send.vx, &chassis_cmd_send.vy,
                         CHASSIS_MANUAL_MAX_MM_S);

    previous_gimbal_mode = gimbal_cmd_send.gimbal_mode;

    // VarScope: 实际写入云台的 yaw 目标(deg), 每周期末端锁存最终值
    dbg_gimbal_yaw_ref = -gimbal_cmd_send.yaw;

    /* Feedback mode is a lower-controller readiness state, not merely the
     * selected input source.  The host uses mode=0 to stop advancing its ideal
     * trajectory and reinitializes from measured feedback after mode=1
     * returns.  Reporting 1 while the right switch selected zero-force made
     * the two sides disagree about whether the PVA was actually executed. */
    SPProtocolSetMode(switch_is_mid(rc_data[TEMP].rc.switch_left) &&
                      gimbal_cmd_send.gimbal_mode!=GIMBAL_ZERO_FORCE ? 1U : 0U);
    // 弹速上报: 裁判系统已反馈真实弹速(>0.5 m/s)时上报真实值, 否则维持占位 15
    if (dbg_bullet_speed > 0.5f)
        SPProtocolSetBullet(dbg_bullet_speed, ShootEstimatedReleaseCount());
    else
        SPProtocolSetBullet(15.0f, ShootEstimatedReleaseCount());

    // 设置视觉发送数据,还需增加加速度和角速度数据
    // VisionSetFlag(chassis_fetch_data.enemy_color,,chassis_fetch_data.bullet_speed)

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    const ChassisDrivePacket drive={chassis_cmd_send.vx*.001f,chassis_cmd_send.vy*.001f,
        chassis_cmd_send.wz*DEGREE_2_RAD,chassis_cmd_send.offset_angle*DEGREE_2_RAD,
        chassis_cmd_send.chassis_mode};
    SPProtocolSetManualDriveDiagnostic(
        rc_data[TEMP].rc.rocker_r_, rc_data[TEMP].rc.rocker_r1,
        (int16_t)chassis_cmd_send.vx, (int16_t)chassis_cmd_send.vy,
        rc_data[TEMP].rc.switch_left, rc_data[TEMP].rc.switch_right,
        (uint8_t)chassis_cmd_send.chassis_mode);
    CANCommSend(cmd_can_comm,(uint8_t *)&drive);

    // 遥控原始值转发: 串口回调持续刷新 rc_data[TEMP].rc.*, 每周期打包经 0x352 发底盘板供 dbg_rc_* 观测

#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    gimbal_cmd_send.external_pva=switch_is_mid(rc_data[TEMP].rc.switch_left);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
