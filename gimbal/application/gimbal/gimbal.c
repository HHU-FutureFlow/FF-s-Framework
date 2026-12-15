#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "can_comm.h"
#include <math.h>

/* ======================= Pitch 重力补偿前馈 ==========================
 * 物理模型: 负载质心偏离转轴,重力矩随俯仰角呈余弦规律
 *      tau_gravity(theta) = m * g * L * cos(theta - phi)
 *    theta : IMU 解算的 pitch 角(度, 水平为 0, 抬头为正)
 *    phi   : 质心-转轴连线相对水平方向的相位偏置(度), 即配重/安装角偏差
 * 工程实现: 用一阶余弦模型拟合"角度 - 稳态控制量"数据, 直接前馈到串级末端
 *      u_ff(theta) = PITCH_GRAVITY_K * cos(theta - PITCH_COG_ANGLE_OFFSET)
 *   其中 K 为折算到 DJI 控制量的等效系数(单位: 控制量计数),
 *   由 MATLAB 脚本 fit_gravity_K.m 对 Ozone 采样数据做最小二乘拟合得到。
 *
 * 标定流程:
 *   1) 理论初值: theory_K.m 按 m(kg)、L(m) 与 GM6020 转矩系数估算 K, 作为起调点;
 *      双向匀速扫角法 或 稳态静差法, 用 Ozone 采样 (角度, 稳态控制量),
 *      导出 CSV 后由 fit_gravity_K.m 拟合出 K 与 offset, 写回下方两个宏。
 * 量级参考: 设 m ~ 1.0kg、L ~ 0.10m, 则 tau ~ 1.0*9.8*0.10 = 0.98 N.m;
 *   GM6020 额定转矩 1.2 N.m 对应控制量约 16384, 则 K 的理论量级约
 *   0.98/1.2*16384 ~ 1.3e4。实际受配重、摩擦与力矩系数标定影响会有较大出入,
 *   务必以实测拟合为准。保守做法: 先用理论值的 30% 左右小步试探, 确认
 *   补偿方向正确后再整定。
 *
 * 安全提示: 本前馈叠加在串级末端(pitch 未启用电流环时为最终下发量),
 *   受 GM6020 +-16384 限幅保护(dji_motor.c)。若 K 符号错误, 表现为
 *   重力方向抖动/低头加剧, 须立即将 K 置 0 并复核拟合符号与角度正方向。
 * ==================================================================== */
#define PITCH_GRAVITY_K 0.0f         // 重力补偿等效系数(控制量), 北理纯前馈法标定 K=8000
#define PITCH_COG_ANGLE_OFFSET -120.0f   // 质心相位偏置 phi(度), 北理纯前馈法标定 offset=-93

/* ======================= Pitch 换目标 kick 补偿 ========================
 * 目标角从静止跃迁瞬间, 注入一次短时输出(200), 克服静摩擦/启动粘滞:
 *   - 仅检测"静止 -> 运动"边沿(边沿触发), 触发一次后不再注入,
 *     直到目标重新静止并确认足够久, 下次跃迁才再次触发;
 *   - "静止"须连续 PITCH_KICK_STILL_MS 拍 Δref < 阈值才算数,
 *     避免长跃迁过程中单拍速率波动被误判为静止而重复触发;
 *   - 触发后进入 PITCH_KICK_LOCK_MS 拍冷却, 双保险保证一次跃迁最多注入一次;
 *   - 注入方向跟随目标变化方向(sign(Δref)), 若实车换向时先反冲,
 *     说明符号与电机方向约定相反, 将 copysignf 改为 -copysignf 即可。
 * 实现: kick 量临时叠加进 pitch_gravity_ff, 经 current_feedforward_ptr
 *   注入串级末端(速度环输出之后), 下一拍重力前馈重算后 kick 自动消失,
 *   等效"只注入一拍"。受 GM6020 +-16384 限幅保护。
 * ==================================================================== */
#define PITCH_KICK_THRESHOLD 0.1f   // 运动判定阈值(deg/拍)
#define PITCH_KICK_STILL_MS  0     // 静止确认时长(拍)
#define PITCH_KICK_LOCK_MS   0    // 触发后冷却(拍)
#define PITCH_KICK_OUT       300.0f // 注入输出量(控制量)

/* ======================= Yaw 速度+加速度前馈 ==========================
 * 视觉端(SP)下发 yaw 角速度/角加速度, VisionAimSet 消费后写入
 * gimbal_cmd_send(Gimbal_Ctrl_Cmd_s), 经消息中心透传本任务, 组帧 0x350 发底盘:
 *   yaw_vel(deg/s)  -> 底盘 yaw 速度环前馈(SPEED_FEEDFORWARD);
 *   yaw_acc(rad/s^2) -> 底盘 yaw 电流前馈(CURRENT_FEEDFORWARD, 底盘侧乘 K_ACC_YAW).
 * 方向符号已在 VisionAimSet 消费口取反(VISION_YAW_SIGN), 此处仅做纯透传.
 * yaw 速度前馈增益已移至底盘侧(底盘 gimbal.c K_FF_YAW), 云台板不再缩放,
 *   仅负责把视觉下发的 yaw_vel 原样组帧转发底盘, 由底盘注入速度环前馈.
 * ==================================================================== */

/* ======================= Pitch 速度+加速度前馈 ========================
 * 仿 yaw 的双前馈结构, 但消费点不同 —— 这是本任务最容易踩坑的地方:
 *   yaw : 云台板只做透传(经 0x350 组帧发底盘), 速度环/电流前馈都在底盘侧执行;
 *   pitch: 云台板本地闭环, 速度前馈直接注入 pitch 速度环(SPEED_FEEDFORWARD),
 *          加速度前馈乘增益后注入串级末端电流前馈(CURRENT_FEEDFORWARD)。
 * 数据链路:
 *   视觉 SP(pitch_vel/pitch_acc, rad/s、rad/s^2)
 *     -> VisionAimSet 乘 VISION_PITCH_SIGN 写入 Gimbal_Ctrl_Cmd_s
 *     -> 消息中心透传本任务 -> 本文件每个 200Hz 周期计算注入量。
 *
 * 单位约定(必须严格遵守, 不得 rad/deg 混用):
 *   pitch_vel : rad/s, 注入速度环给定, 必须与速度环反馈同域;
 *               速度环反馈 other_speed_feedback_ptr = IMU Gyro[0](rad/s)。
 *               ⚠ 若实车观感"前馈几乎没作用", 先怀疑单位域不符: 若该速度环实际按
 *               deg/s 整定(反馈为度域), 需把 PITCH_SPEED_FF_VISION_GAIN 改成 57.3f
 *               (=180/pi) 做 rad->deg 换算, 而不是去加 PID 增益。
 *   pitch_acc : rad/s^2, 乘 PITCH_FF_ACC_GAIN(控制量/(rad/s^2)) 后成为电流前馈。
 *
 * ⚠ 轴一致性疑点(实车前必须确认前馈符号!):
 *   本工程 pitch 速度环反馈取 Gyro[0], 而 SP 上报视觉的 pitch 角速度取自 Gyro[1];
 *   即"控制用的速度轴"与"告知视觉的速度轴"不是同一个下标。若二者物理轴不一致,
 *   速度前馈会以错误轴向注入, 表现为前馈把云台往一边推(而不是削减跟随滞后)。
 *   首次上电务必: 手动缓慢俯仰, 在 VarScope 同时看 dbg_pitch_speed_loop_fb(反馈轴)
 *   与 dbg_pitch_ff_v_ref(视觉速度前馈)是否同号同量级; 不同号则把下面
 *   PITCH_SPEED_FF_VISION_GAIN 取负, 或修正 other_speed_feedback_ptr 的轴选择。
 *
 * 门控(v/a 联合, 带滞回):
 *   加速度与速度相位差 90 度 —— 速度过零处恰是加速度峰值处(反向加速起点/制动终点)。
 *   若只按速度门控, 会在 v 过零时切断补偿, 正好丢掉最需要加速度前馈的那一段;
 *   故采用 v/a 并联门控: 任一超"进"阈值即开, 两者同时低于"退"阈值才关。
 *   关闭时按 PITCH_FF_ACC_DECAY 逐拍衰减到 0(不硬切), 避免电流前馈阶跃激励振荡。
 *
 * 安全: 加速度前馈经 PITCH_FF_ACC_MAX 限幅, 再与重力/kick 合成后仍受
 *   GM6020 +-16384 限幅(dji_motor.c 浮点域限幅)保护。
 * ==================================================================== */
#define PITCH_SPEED_FF_VISION_GAIN 1.0f  // 速度前馈增益(rad/s -> rad/s), 首版纯透传=1.0f; 若速度环实为 deg/s 域则改 57.3f
#define PITCH_FF_ACC_GAIN 4.0f           // 加速度前馈增益(控制量/(rad/s^2))
#define PITCH_FF_ACC_MAX 8000.0f         // 加速度前馈限幅(控制量), 留出重力/kick 余量, 远低于 16384
#define PITCH_FF_V_ENTER_THRESH 0.5f     // 速度门控"进"阈值(rad/s, ~28.6deg/s)
#define PITCH_FF_V_EXIT_THRESH 0.2f      // 速度门控"退"阈值(rad/s, ~11.5deg/s), 滞回防抖
#define PITCH_FF_ACC_ENTER_THRESH 100.0f // 加速度门控"进"阈值(rad/s^2, 视觉域), 捕捉 v 过零处
#define PITCH_FF_ACC_EXIT_THRESH 50.0f   // 加速度门控"退"阈值(rad/s^2)
#define PITCH_FF_ACC_DECAY 0.85f         // 门控关闭后加速度前馈每拍衰减系数(200Hz 下 ~30ms 归零)

#ifndef DEG2RAD
#define DEG2RAD(deg) ((deg) * DEGREE_2_RAD) // 度 -> 弧度(复用 general_def.h 的 DEGREE_2_RAD)
#endif

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DJIMotorInstance *pitch_motor;
static CANCommInstance *yaw_can_comm;

//板间通信内容的缓存
static Yaw_Ctrl_Cmd_s yaw_cmd_send;
static Yaw_Upload_Data_s yaw_feedback_recv;
static uint16_t yaw_motor_single_round_angle;


static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

static BMI088Instance *bmi088; // 云台IMU

// pitch 重力补偿前馈量(控制量计数), 由 GimbalTask 每周期更新,
// 经 pitch_motor 的 current_feedforward_ptr 叠加到串级末端
static float pitch_gravity_ff = 0.0f;

// ---- pitch 视觉前馈注入量(均由 GimbalTask 每周期重算, 不得残留上一拍值) ----
// 速度前馈: 注入 pitch 速度环给定(SPEED_FEEDFORWARD), 单位 rad/s, 与速度反馈同域
static float pitch_speed_ff = 0.0f;
// 加速度前馈(已乘增益、已门控、已限幅): 单独留存仅用于诊断/合成, 单位 控制量
static float pitch_acc_ff = 0.0f;
// 末端电流前馈合成量: 重力 + 换目标 kick + 加速度前馈, 挂到 current_feedforward_ptr
static float pitch_current_ff = 0.0f;
// 加速度前馈门控状态: 0=关闭(衰减中), 1=开启(v/a 联合门控, 见宏块注释)
static uint8_t pitch_ff_acc_gate = 0;

// ---- 换目标 kick 补偿状态(仅 GimbalTask 使用) ----
static float last_pitch_ref = 0.0f;       // 上一拍 pitch 参考(限幅后)
static uint16_t pitch_kick_still_cnt = 0; // 连续静止拍数
static uint16_t pitch_kick_lock = 0;      // 触发后冷却拍数

// ------------------- VarScope 调试观测变量 -------------------
// VarScope 不支持观察指针与结构体成员, 故用独立全局变量桥接,
// 供重力补偿 K 标定采样(角度-稳态控制量)使用; 标定结束后可整段删除。
volatile float dbg_pitch_angle = 0.0f; // IMU 解算的 pitch 角(度, 抬头为正)
volatile float dbg_pitch_gyro = 0.0f;  // pitch 轴角速度(deg/s, 与速度环反馈同源)
volatile float dbg_pitch_out = 0.0f;   // pitch 串级末端输出(控制量计数, 限幅前)
volatile float dbg_yaw_angle = 0.0f;   // yaw 相对角(底盘回传 yaw_feedback_recv.yaw_angle, 度)
volatile float dbg_pitch_ref = 0.0f;   // pitch 参考角(限幅后 gimbal_cmd_recv.pitch, 度)
// ---- pitch 视觉前馈诊断(VarScope 不支持观察指针/结构体成员, 故逐个桥接) ----
volatile float dbg_pitch_ff_v_ref = 0.0f;     // 视觉下发的 pitch 速度前馈原值(rad/s, 已含 VISION_PITCH_SIGN)
volatile float dbg_pitch_speed_ff = 0.0f;     // 实际注入速度环的速度前馈(rad/s, = 增益 * v_ref)
volatile float dbg_pitch_ff_acc = 0.0f;       // 视觉下发的 pitch 加速度前馈原值(rad/s^2)
volatile float dbg_pitch_ff_acc_i = 0.0f;     // 实际叠加进 pitch_current_ff 的加速度前馈分量(控制量, 含门控/限幅/衰减)
volatile float dbg_pitch_ff_acc_ratio = 0.0f; // 加速度前馈门控状态(0=关闭衰减中, 1=开启)
volatile float dbg_pitch_speed_loop_fb = 0.0f; // 速度环反馈同源值(IMU Gyro[0], rad/s), 用于核对前馈符号/轴一致性
// yaw 0x350 发送周期计数(200Hz 下应 ~200/s): 与底盘 yaw_can_rx_cnt 对照,
// 云台 tx_cnt 增长而底盘 rx_cnt 不增长 => 发送侧正常, 问题在总线/接收侧; 两侧都停 => 云台任务被阻塞
volatile uint32_t dbg_yaw350_tx_cnt = 0;

static float LimitPitchAngle(float pitch_ref)
{
    if (pitch_ref > PITCH_MAX_ANGLE)
        return PITCH_MAX_ANGLE;
    if (pitch_ref < PITCH_MIN_ANGLE)
        return PITCH_MIN_ANGLE;
    return pitch_ref;
}



void GimbalInit()
{   
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    
    // PITCH
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 60.0,
                .Ki = 30.0,
                .Kd = 0.0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 1000,
            },
            .speed_PID = {
                .Kp = 55.0,
                .Ki = 75.0,
                .Kd = 0,   // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3000,
                .MaxOut = 23000,
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->Pitch,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = (&gimba_IMU_data->Gyro[0]),
            // 速度前馈注入点: 叠加到角度环输出(即速度环给定)之前, 单位须与 Gyro 同域(rad/s)
            .speed_feedforward_ptr = &pitch_speed_ff,
            // 末端电流前馈注入点: 重力补偿 + 换目标 kick + 视觉加速度前馈的合成量(见 GimbalTask)
            .current_feedforward_ptr = &pitch_current_ff,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            // 同时使能速度前馈与末端电流前馈通道; 标志位与两个指针必须成对设置,
            // 只置标志位而不填指针会解引用 NULL 导致硬件错误
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
        },
        .motor_type = GM6020,
    };
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
   
    pitch_motor = DJIMotorInit(&pitch_config);


    CANComm_Init_Config_s yaw_comm_config = 
    {
    .can_config = 
    {
        .can_handle = &hcan1,
        .tx_id = 0x350,
        .rx_id = 0x351,
    },
    .send_data_len = sizeof(Yaw_Ctrl_Cmd_s),
    .recv_data_len = sizeof(Yaw_Upload_Data_s),
    .daemon_count = 10,
    };

    yaw_can_comm = CANCommInit(&yaw_comm_config);


    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    float yaw_cur_deg, yaw_diff_deg; // yaw_ref 最短弧归一化临时量(见下方注释)
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    gimbal_cmd_recv.pitch = LimitPitchAngle(gimbal_cmd_recv.pitch);
    // yaw_ref 最短弧归一化(防跨 ±180° 边界套圈):
    // 底盘 yaw 角度环反馈为 INS YawTotalAngle(累积角, 可多圈), 目标 yaw 来自视觉 SP
    // (单圈域 -180~180, VisionAimSet 绝对角直导)或遥控增量累积。若目标与当前反馈直接
    // 相减, 跨 ±180° 边界时 Err 取长弧(例: 当前 -178°, 目标 3°, Err=+181° 而非 -179°)。
    // 此处把目标换算为与当前累积反馈角最近的多圈等效角, 使底盘 PID 误差自然落在
    // [-180, 180] 最短弧。对遥控增量模式同样安全: 目标与当前差 < 180° 时换算结果不变。
    yaw_cur_deg = GYRO2GIMBAL_DIR_YAW * gimba_IMU_data->YawTotalAngle;
    yaw_diff_deg = gimbal_cmd_recv.yaw - yaw_cur_deg;
    yaw_diff_deg = fmodf(yaw_diff_deg + 180.0f, 360.0f);
    if (yaw_diff_deg < 0.0f)
        yaw_diff_deg += 360.0f;
    yaw_diff_deg -= 180.0f; // 归一化到 [-180, 180]
    yaw_cmd_send.yaw_ref = yaw_cur_deg + yaw_diff_deg;
    yaw_cmd_send.yaw_angle = GYRO2GIMBAL_DIR_YAW * gimba_IMU_data->YawTotalAngle;
    yaw_cmd_send.yaw_gyro = GYRO2GIMBAL_DIR_YAW * gimba_IMU_data->Gyro[2];
    yaw_cmd_send.mode = (uint8_t)gimbal_cmd_recv.gimbal_mode;
    yaw_cmd_send.enable =gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE;
    // yaw 速度/加速度前馈透传: 视觉下发经 cmd 写入 gimbal_cmd_recv, 组帧转发底盘
    //   yaw_vel(deg/s) 纯透传, 增益 K_FF_YAW 已迁移到底盘侧消费点统一缩放;
    //   yaw_acc(rad/s^2) 原样透传, 由底盘侧 K_ACC_YAW 缩放注入电流前馈
    // 非视觉分支(VisionAimSet 已清零)时此处自然为 0, 不产生前馈注入
    yaw_cmd_send.yaw_vel = gimbal_cmd_recv.yaw_vel;
    yaw_cmd_send.yaw_acc = gimbal_cmd_recv.yaw_acc;

    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        DJIMotorStop(pitch_motor);
        // 停止态清零全部 pitch 前馈: 速度前馈/加速度前馈/合成电流前馈一并归零,
        // 避免重新使能瞬间把停止前残留的前馈量注入电机(掉线/急停后尤其重要)
        pitch_speed_ff = 0.0f;
        pitch_acc_ff = 0.0f;
        pitch_current_ff = 0.0f;
        pitch_ff_acc_gate = 0;
        dbg_pitch_speed_ff = 0.0f;
        dbg_pitch_ff_acc_i = 0.0f;
        dbg_pitch_ff_acc_ratio = 0.0f;
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        DJIMotorEnable(pitch_motor);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
       
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
        DJIMotorEnable(pitch_motor);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;
    default:
        break;
    }


    dbg_yaw350_tx_cnt++;   // 0x350 发送周期计数(与底盘 yaw_can_rx_cnt 对照定位断点)
    CANCommSend(yaw_can_comm, (uint8_t *)&yaw_cmd_send);

    // pitch 重力补偿前馈力矩
    // 根据IMU姿态解算出当前配重下的重力矩, 用一阶余弦模型拟合(详见文件头注释):
    //   tau_gravity(theta) = m*g*L*cos(theta - phi)
    //   theta 取 IMU 解算的 Pitch(度), phi = PITCH_COG_ANGLE_OFFSET
    //   K、phi 由 MATLAB 标定脚本给出, 初值 0 时该前馈无输出(等效未启用)
    // 该值再与加速度前馈合成为 pitch_current_ff, 经 current_feedforward_ptr 叠加在串级末端,
    // 因 pitch 未启用电流环, 叠加后即为最终下发量(受 GM6020 +-16384 限幅)
    // 重力补偿按反馈角(IMU实测Pitch)计算: 重力矩只取决于真实姿态, 稳态/动态均与
    // 实际重力一致; 曾试目标角方案(切目标瞬间前馈提前到位)但到达目标附近出现过冲回摆,
    // 实车验证后回退反馈角方案
    pitch_gravity_ff = PITCH_GRAVITY_K * cosf(DEG2RAD(gimba_IMU_data->Pitch - PITCH_COG_ANGLE_OFFSET));

    // ---- 换目标 kick 补偿: 静止->跃迁边沿触发, 单次注入 ----
    // Δref 基于限幅后的 pitch 参考(gimbal_cmd_recv.pitch 已在本任务开头限幅)
    {
        float delta_ref = gimbal_cmd_recv.pitch - last_pitch_ref;
        last_pitch_ref  = gimbal_cmd_recv.pitch;

        uint8_t cur_moving = (fabsf(delta_ref) > PITCH_KICK_THRESHOLD) ? 1 : 0;

        if (cur_moving)
            pitch_kick_still_cnt = 0;                // 一有运动即清零
        else if (pitch_kick_still_cnt < 0xFFFF)
            pitch_kick_still_cnt++;                  // 连续静止累计

        // 触发: 正在运动 + 已连续静止确认 + 不在冷却期 -> 注入一次并锁定
        if (cur_moving && (pitch_kick_still_cnt >= PITCH_KICK_STILL_MS) && (pitch_kick_lock == 0))
        {
            pitch_gravity_ff -= copysignf(PITCH_KICK_OUT, delta_ref); // 方向跟随目标运动方向(实车验证: 原+号方向反, 表现为先偏移再回归, 已取反)
            pitch_kick_lock = PITCH_KICK_LOCK_MS;                     // 锁定, 长跃迁内不再触发
        }
        else if (pitch_kick_lock > 0)
        {
            pitch_kick_lock--;
        }
    }

    // ================== Pitch 视觉速度/加速度前馈(每拍 200Hz 重算) ==================
    // 说明: 上面重力前馈与换目标 kick 仍按原逻辑写 pitch_gravity_ff(kick 为"只注入一拍",
    //   临时叠加进 pitch_gravity_ff), 本段在其之后把三者合成为末端电流前馈 pitch_current_ff,
    //   因此每拍都必须完整重算, 不能沿用上一拍残值。
    // ZERO_FORCE 已在 switch 分支清零, 此处跳过重算, 保证停止态前馈保持为 0。
    if (gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE)
    {
        // 1) 速度前馈: rad/s 直接注入速度环给定(SPEED_FEEDFORWARD),
        //    增益用于标定"视觉速度 -> 速度环给定"的等效比例, 首版纯透传 1.0f
        dbg_pitch_ff_v_ref = gimbal_cmd_recv.pitch_vel; // 视觉下发原值(rad/s, 已含 VISION_PITCH_SIGN 变换)
        pitch_speed_ff = PITCH_SPEED_FF_VISION_GAIN * gimbal_cmd_recv.pitch_vel;

        // 2) 加速度前馈门控(v/a 联合, 带滞回, 见文件头宏块注释):
        //    速度过零处加速度才是峰值, 只按 v 门控会正好切掉该补偿段, 故 v/a 并联判断
        {
            float v_abs = fabsf(gimbal_cmd_recv.pitch_vel);
            float a_abs = fabsf(gimbal_cmd_recv.pitch_acc);

            if (pitch_ff_acc_gate == 0)
            {
                // 进: 速度或加速度任一超过"进"阈值即开启
                if ((v_abs > PITCH_FF_V_ENTER_THRESH) || (a_abs > PITCH_FF_ACC_ENTER_THRESH))
                    pitch_ff_acc_gate = 1;
            }
            else
            {
                // 退: 速度与加速度同时低于"退"阈值才关闭(滞回, 防阈值附近抖动)
                if ((v_abs < PITCH_FF_V_EXIT_THRESH) && (a_abs < PITCH_FF_ACC_EXIT_THRESH))
                    pitch_ff_acc_gate = 0;
            }
        }

        // 3) 加速度前馈: 开启时按增益换算成控制量并限幅; 关闭时逐拍衰减到 0(不硬切,
        //    避免电流前馈阶跃激励结构振荡/异响)
        if (pitch_ff_acc_gate)
        {
            pitch_acc_ff = PITCH_FF_ACC_GAIN * gimbal_cmd_recv.pitch_acc;
            if (pitch_acc_ff > PITCH_FF_ACC_MAX)
                pitch_acc_ff = PITCH_FF_ACC_MAX;
            else if (pitch_acc_ff < -PITCH_FF_ACC_MAX)
                pitch_acc_ff = -PITCH_FF_ACC_MAX;
        }
        else
        {
            pitch_acc_ff *= PITCH_FF_ACC_DECAY;
            if (fabsf(pitch_acc_ff) < 1.0f) // 控制量小于 1 无实际意义, 直接吸附到 0 防长期残值
                pitch_acc_ff = 0.0f;
        }

        // 4) 末端电流前馈合成: 重力补偿 + 换目标 kick(已在上面写入 pitch_gravity_ff) + 加速度前馈
        //    pitch_current_ff 挂在 pitch_motor 的 current_feedforward_ptr 上,
        //    在速度环输出之后叠加, 即 pitch 未启用电流环时的最终下发量
        pitch_current_ff = pitch_gravity_ff + pitch_acc_ff;

        // 5) VarScope 诊断: 便于分辨"前馈没发下来"还是"发下来但方向/增益不对"
        dbg_pitch_speed_ff = pitch_speed_ff;                  // rad/s, 实际注入速度环的速度前馈
        dbg_pitch_ff_acc = gimbal_cmd_recv.pitch_acc;          // rad/s^2, 视觉下发原值
        dbg_pitch_ff_acc_i = pitch_acc_ff;                     // 控制量, 实际并入 pitch_current_ff 的加速度分量
        dbg_pitch_ff_acc_ratio = (float)pitch_ff_acc_gate;     // 0/1, 门控状态
        dbg_pitch_speed_loop_fb = gimba_IMU_data->Gyro[0];     // rad/s, 速度环反馈同源值(核对轴与符号)
    }

    // VarScope 标定观测变量赋值
    //   dbg_pitch_out 取 speed_PID.Output: pitch 未启用电流环, 该值叠加前馈后
    //   即为最终下发量(K=0 空跑标定时, 即为纯 PID 输出, 可用于静差法拟合)
    dbg_pitch_angle = gimba_IMU_data->Pitch;
    dbg_pitch_gyro = gimba_IMU_data->Gyro[0];
    dbg_pitch_out = pitch_motor->motor_controller.speed_PID.Output;
    dbg_pitch_ref = gimbal_cmd_recv.pitch; // 限幅后的 pitch 参考角


    if (CANCommIsOnline(yaw_can_comm))
    {
        Yaw_Upload_Data_s *yaw_feedback = (Yaw_Upload_Data_s *)CANCommGet(yaw_can_comm);

        yaw_feedback_recv = *yaw_feedback;
        yaw_motor_single_round_angle = yaw_feedback_recv.yaw_motor_single_round_angle;
        dbg_yaw_angle = yaw_feedback_recv.yaw_angle; // VarScope 观测 yaw 相对角(仅在线时刷新)
    }


    // 设置反馈数据,主要是imu和yaw的ecd
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor_single_round_angle;
    gimbal_feedback_data.pitch_motor_single_round_angle = pitch_motor->measure.angle_single_round;

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
    
}
