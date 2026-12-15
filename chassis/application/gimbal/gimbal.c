#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "can_comm.h"
#include <math.h> // fabsf 等数学函数
static DJIMotorInstance *yaw_motor;
static CANCommInstance *yaw_can_comm;
static CANCommInstance *rc_can_comm;  // 遥控原始值转发接收(CAN 0x352, 云台→底盘)
static RC_Trans_Data_s rc_trans_recv; // 解包后的遥控原始值
static Yaw_Ctrl_Cmd_s yaw_cmd_recv;
static Yaw_Upload_Data_s yaw_feedback_send;
static float yaw_speed_feedback_deg_per_sec;
// ================= Yaw 速度环反馈通道: IMU 陀螺 / 编码器 raw 一阶低通 二选一 =================
// 选型依据(FFT 实测, 200Hz 采样 / 800 点, 数据源自 D:\rmdbg\*.bin):
//   1) ref 方波目标 99% 能量 <= 14Hz, > 15Hz 成分以噪声为主 -> 截止频率取 15Hz 可保留真信号、衰减噪声;
//   2) 编码器 raw >10Hz 能量占比达 31%~65%(p300/q300/q500 三档实测), 噪声大但更新连续、无阶梯保持,
//      对速度环是实时反馈; fc=15Hz 一阶滤波后 errRMS 改善 10%~25%, >15Hz 抖动降幅约 70%;
//   3) IMU 陀螺 >10Hz 能量仅 0.1%~10%, 本身很干净, 但为 16 拍阶梯保持(有效更新率约 12.5Hz),
//      高速换向相位滞后大; 对其再加低通实测 errRMS 恶化 1%~15%, 故 IMU 分支不加滤波, 直通.
// 结论: 速度环反馈默认走编码器 raw + fc=15Hz 一阶 IIR; IMU 分支保留(阶梯保持已自带平滑, 直通不加滤).
//
// 一阶 IIR: y[n] = (1-K)*y[n-1] + K*x[n],  K = dt/(tau+dt),  tau = 1000/(2*pi*fc) [ms]
//   fc=15Hz -> tau=10.61ms; 控制周期 dt=5ms(200Hz) -> K=0.320, 群延迟约 10.6ms
#define YAW_SPEED_FB_LPF_FC_HZ   26.0f  // 一阶低通截止频率, Hz(外环整定放宽: 15Hz->26Hz, 群延迟 10.6ms->5.1ms, 释放外环相位裕度)
#define YAW_SPEED_FB_CTRL_DT_MS  5.0f   // 控制周期, ms(GimbalTask 200Hz)
// 由 fc 与 dt 编译期推导 tau 与 K: 改 FC 时 K 自动跟随, 避免手工换算出错
#define YAW_SPEED_FB_LPF_PI      3.14159265f
#define YAW_SPEED_FB_LPF_TAU_MS  (1000.0f / (2.0f * YAW_SPEED_FB_LPF_PI * YAW_SPEED_FB_LPF_FC_HZ))
#define YAW_SPEED_FB_LPF_K       (YAW_SPEED_FB_CTRL_DT_MS / (YAW_SPEED_FB_LPF_TAU_MS + YAW_SPEED_FB_CTRL_DT_MS)) // fc=26Hz 时约 0.450
volatile float __attribute__((used)) yaw_speed_fb_lpf_k = YAW_SPEED_FB_LPF_K; // SWD 可在线改 K, 无需重编译(0,1) 之外的值回退宏默认
// [SWD 可见性] 加 used: 工程启用 -flto + --gc-sections, 不加会被 LTO 去名(SWD 按名找不到),
// 该变量同时被 other_speed_feedback_ptr 指向, 必须是独立可寻址对象, 禁止被折叠.
float __attribute__((used)) yaw_speed_loop_fb_dps = 0.0f; // 速度环实际反馈, deg/s; 由 other_speed_feedback_ptr 指向此处
volatile float __attribute__((used)) dbg_fb_enc_raw_dps;  // [观测] 编码器速度原始值(滤波前), deg/s
volatile float __attribute__((used)) dbg_fb_enc_filt_dps; // [观测] 编码器速度滤波后值, deg/s
volatile float __attribute__((used)) dbg_fb_loop_dps;     // [观测] 本拍实际进入速度环的反馈值, deg/s
// ---- Yaw 遥控角度控制状态: 已停用(不再本地接管左开关下档, 直接消费 0x350 yaw_ref 原始链路) ----
/* ======================= Yaw 视觉链路前馈(0x350) ==========================
 * 云台板经 0x350 下发视觉前馈字段(源: 视觉 SP yaw_vel/yaw_acc, VisionAimSet 消费),
 * 底盘侧注入末端电流前馈:
 *   yaw_speed_ff  (deg/s)  -> 速度环前馈 SPEED_FEEDFORWARD(与速度反馈同域, 视觉链路不注入, 恒 0);
 *   yaw_current_ff(控制量) -> 末端电流前馈 CURRENT_FEEDFORWARD(注入电流码, 见 GimbalTask 前馈块).
 * 电流前馈公式: I_ff = YAW_FF_ACC_GAIN * (yaw_acc * RAD_2_DEGREE),   (速度项已移除)
 *   v_ref = yaw_cmd_recv.yaw_vel(deg/s), yaw_acc = yaw_cmd_recv.yaw_acc(rad/s^2),
 *   限幅 ±12000, |v_ref|<=YAW_FF_V_THRESH 门控不注入.
 * 视觉符号已由 VISION_YAW_SIGN 在消费口取反.
 * ==================================================================== */
static float yaw_speed_ff;   // yaw 速度前馈量(deg/s, 注入速度环)
static float yaw_current_ff; // yaw 电流前馈量(控制量计数, 注入末端)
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
volatile float dbg_yaw_temperature; // yaw 电机温度(GM6020 反馈第7字节), 单位 ℃
volatile uint16_t yaw_debug_motor_ecd;
volatile float yaw_debug_motor_angle_single_round;
volatile float yaw_debug_motor_total_angle;
volatile float yaw_debug_gyro_deg_per_sec;
// ---- Yaw CAN(0x350) 通信自检变量: VarScope 观测 ----
// yaw_can_rx_cnt 在线期间每拍 +1, 持续匀速增长 = 0x350 正常收帧(200Hz 下应 ~200/s);
// yaw_can_rx_ok   1=在线(CANCommIsOnline), 0=离线;
// yaw_can_rx_lost 断链期间每拍 +1, 累计掉线拍数(观察掉线时长)
volatile uint32_t yaw_can_rx_cnt = 0;
volatile uint8_t  yaw_can_rx_ok  = 0;
volatile uint32_t yaw_can_rx_lost = 0;
// ---- yaw 0x350 断链滞回观测(区分瞬时丢帧与真实断链) ----
// yaw_can_off_ticks  当前连续离线拍数(在线即清零);
// yaw_can_off_max    历史最长连续离线拍数(1 拍 = 5ms), 远小于 20 说明只是瞬时丢帧;
// yaw_can_off_events 离线事件次数(每次进入离线计数 +1), 用于统计切换瞬间掉线频次.
volatile uint16_t yaw_can_off_ticks  = 0;
volatile uint16_t yaw_can_off_max    = 0;
volatile uint32_t yaw_can_off_events = 0;
// ---- yaw 链路中断保护: PID 冻结保持 + 恢复软回接(见 gimbal.h YAW_LINK_FREEZE_EN / YAW_RECON_SLEW_* ) ----
// 超调根因: DJIMotorControl() 1kHz 独立算三环, 0x350 丢帧时 IMU 角度/陀螺反馈被冻结成常数而目标不变,
//   速度环会持续积分到饱和; 恢复瞬间大电流阶跃 -> 曲线突跳超调. 对策: 中断即冻结 PID(保持末拍电流,
//   力矩不掉且积分不涨) -> 恢复瞬间清积分解冻 -> 恢复后若干拍对目标做斜率限幅软回接.
volatile uint32_t yaw_link_freeze_events = 0; // 进入 PID 冻结保持的次数(每次链路中断 +1)
volatile uint8_t  dbg_yaw_pid_freeze     = 0; // 1: 当前处于 PID 冻结保持(输出保持中断前末拍电流); 0: 正常三环
#if YAW_LINK_FREEZE_EN
static uint8_t  yaw_link_was_hold = 0;        // 上一拍是否处于中断保持(边沿检测: 恢复瞬间才清积分/启动软回接)
#endif
#if YAW_RECON_SLEW_EN
volatile uint8_t  dbg_yaw_recon_active   = 0; // 1: 当前处于恢复软回接斜率限幅期; 0: 未限幅(目标直通)
volatile uint16_t dbg_yaw_recon_ticks    = 0; // 软回接剩余拍数(200Hz, 归零后目标直通)
volatile float    dbg_yaw_recon_ref;          // 软回接当前基准目标角(deg), 逐步爬向真实 yaw_ref
static uint16_t yaw_recon_ticks   = 0;        // 软回接剩余拍数(内部计数)
static float    yaw_recon_ref     = 0.0f;     // 软回接基准角度(内部累加值)
#endif
// Yaw 电流观测(供 VarScope): 实际注入末端电流前馈与目标加速度
volatile float dbg_yaw_current_ff; // yaw 实际注入电流前馈(控制量), 单位与 yaw_current_ff 一致(视觉前馈注入电流码)
volatile float  dbg_yaw_ff_vision = 0.0f; // [视觉速度注入观测] 实际注入速度环给定值(deg/s)
volatile float  yaw_speed_ff_vision = 0.0f; // 视觉角速度注入中间量(deg/s, 已门控/限幅)
volatile float  yaw_speed_ff_vision_gain = YAW_SPEED_FF_VISION_GAIN; // 注入增益, SWD 可在线改
volatile uint8_t yaw_ff_vision_en = YAW_SPEED_FF_VISION_EN; // 注入开关, SWD 可在线改(0 回原行为)
static uint8_t  yaw_ff_vision_gate = 0;   // 迟滞门控状态(0 关门 / 1 开门)
// ---- [SWD 视觉链路注入] 无视觉/云台板不发 0x350 时, 用 SWD 值替代视觉输入, 台架验证整条前馈链路 ----
// 使能后: 绕过 0x350 断链门闸 + 强制 enable/mode 为控制态 + 用下方 SWD 值覆盖 yaw_vel/yaw_acc;
// yaw_swd_inject_en=0 时完全不介入原行为(原断链保护、原视觉数据源全部照旧).
// 注意: 使能且注入非零速度时, yaw 电机会按该速度给定闭环, 必须架空/空转台架!
volatile uint8_t yaw_swd_inject_en  = 0;     // [SWD 注入] 1: 启用 SWD 速度/加速度注入
volatile float   yaw_swd_inject_vel = 0.0f;  // [SWD 注入] yaw 速度给定(deg/s), 与 yaw_cmd_recv.yaw_vel 同域
volatile float   yaw_swd_inject_acc = 0.0f;  // [SWD 注入] yaw 加速度给定(rad/s^2), 与 yaw_cmd_recv.yaw_acc 同域
volatile float  dbg_yaw_ff_v_ref;    // 视觉下发 yaw 速度, 单位 deg/s(前馈门控输入)
volatile uint8_t dbg_yaw_ff_active;  // 1: 前馈注入激活(|v_ref|>YAW_FF_V_THRESH 且 enable); 0: 门控关闭
volatile float dbg_yaw_ff_acc;       // 视觉下发 yaw 加速度, 单位 rad/s^2(电流前馈加速度收入量)
volatile float dbg_yaw_ff_acc_deg;   // [acc 前馈诊断] 换算后加速度, deg/s^2(= yaw_acc * RAD_2_DEGREE)
volatile float dbg_yaw_ff_acc_i;     // [acc 前馈诊断] 未限幅的理论电流前馈, 电流码(= GAIN * a_deg)
volatile uint32_t dbg_yaw_ff_acc_sat_cnt; // [acc 前馈诊断] 电流前馈触限幅的累计拍数
volatile uint32_t dbg_yaw_ff_acc_on_cnt;  // [acc 前馈诊断] 加速度前馈实际参与注入的累计拍数
volatile float dbg_yaw_ff_acc_ratio; // [acc 前馈诊断] sat/on 比值, 越接近 1 说明前馈一直在饱和削顶
volatile float dbg_yaw_fb_angle;    // IMU 反馈角度, 单位 deg(拷贝 yaw_cmd_recv.yaw_angle)
volatile float dbg_yaw_angle_err;   // 命令-反馈误差, 单位 deg(= dbg_yaw_ref_cmd - dbg_yaw_fb_angle)
volatile float dbg_yaw_ref_cmd;     // 实际 SetRef 入参 yaw_ref_cmd(遥控/视觉 0x350 下发的最终目标)
// [统一参数自适应] 速度反馈源在线切换(由 YawSpeedLoopFbUpdate 统一分发, 不再切换 FEED 类型):
//   0 = 电机编码器 measure.speed_aps, 经 fc=YAW_SPEED_FB_LPF_FC_HZ 一阶低通后送入速度环(默认);
//   1 = IMU 陀螺 yaw_cmd_recv.yaw_gyro(0x350), 直通不加滤波.
// IMU gyro 为 16 拍阶梯保持, 高速换向相位滞后大; 编码器速度逐拍连续, 高速更跟手, 但量化噪声大, 故加 15Hz 低通.
// [2026-12-08 切换] 速度环反馈源改为 IMU 陀螺(1); 回编码器把 1 改 0 即可(0x350 yaw_gyro 断链时受 freeze/停机保护)
volatile uint8_t __attribute__((used)) yaw_speed_fb_src = 1;
// Yaw 速度环目标前馈观测(YAW_SPEED_FF_EN): 供 VarScope 核对注入量与等效目标
volatile float dbg_yaw_speed_ff;        // 本周期实际注入速度环目标的前馈量, deg/s(限幅后)
volatile float dbg_yaw_speed_ff_ref;    // 注入后的等效速度环目标, deg/s(= yaw_ref_cmd + dbg_yaw_speed_ff)
// Standalone debug symbols for VarScope: 遥控原始值由云台板经 CAN 0x352 每周期转发,
// 底盘板 GimbalTask 解包后赋值(底盘板 RobotCMDTask 未被链接, 原赋值点已失效)
volatile float dbg_rc_rocker_l_ = 0.0f; // 左水平
volatile float dbg_rc_rocker_l1 = 0.0f; // 左竖直
volatile float dbg_rc_rocker_r_ = 0.0f; // 右水平
volatile float dbg_rc_rocker_r1 = 0.0f; // 右竖直
volatile float dbg_rc_dial      = 0.0f; // 拨轮
/**
 * @brief yaw 速度环反馈刷新(每个控制周期 200Hz 调用一次, 必须在 DJIMotorSetRef 之前)
 *        统一把 yaw_speed_loop_fb_dps 刷新为本拍速度环反馈值, 该变量由 other_speed_feedback_ptr 指向,
 *        速度环因此恒定走 OTHER_FEED, 反馈内容由 yaw_speed_fb_src 选择:
 *          src=0: 编码器 measure.speed_aps 经 fc=YAW_SPEED_FB_LPF_FC_HZ 一阶 IIR(默认, 兼顾实时性与噪声);
 *          src=1: IMU 陀螺 yaw_speed_feedback_deg_per_sec 直通(阶梯保持本身已平滑, 再加低通只增相位滞后).
 *        滤波器状态即 yaw_speed_loop_fb_dps 自身, 切换源时用当前输出续接, 避免切换瞬间反馈跳变引起电流阶跃.
 */
static void YawSpeedLoopFbUpdate(void)
{
    // 编码器速度: dji_motor.c 已按 SPEED_SMOOTH_COEF=0.85 做过一次极轻平滑(tau 约 2.6ms, fc 约 60Hz),
    // 远不足以压制 >10Hz 噪声, 这里按控制周期再做一次 15Hz 一阶低通
    const float raw = yaw_motor->measure.speed_aps;
    static uint8_t lpf_first = 1; // 首次上电直接取原始值, 避免从 0 爬升的初始瞬态被积分放大
    float k = yaw_speed_fb_lpf_k;
    float filt;
    if (!(k > 0.0f && k < 1.0f))
        k = YAW_SPEED_FB_LPF_K; // SWD 写入越界值(0/负/>=1)时回退宏默认, 防止反馈冻结或完全直通
    if (lpf_first)
    {
        filt = raw;
        lpf_first = 0;
    }
    else
    {
        filt = (1.0f - k) * yaw_speed_loop_fb_dps + k * raw;
    }
    yaw_speed_loop_fb_dps = yaw_speed_fb_src ? yaw_speed_feedback_deg_per_sec : filt;
    dbg_fb_enc_raw_dps = raw;
    dbg_fb_enc_filt_dps = filt;
    dbg_fb_loop_dps = yaw_speed_loop_fb_dps;
}
/**
 * @brief yaw 目标软回接斜率限幅(链路中断恢复后使用)
 *        断链期间目标可能已跑远(视觉持续更新), 若恢复瞬间把大误差直接打进角度环,
 *        角度环 P 项立刻拉满 -> 电流阶跃 -> 超调. 这里按 YAW_RECON_SLEW_DPS 限速,
 *        从恢复瞬间的实际角度平滑爬到真实目标, 生效 YAW_RECON_SLEW_TICKS 拍后自动直通.
 *        角度差按 ±180 归一, 跨圈不会绕远路.
 * @param yaw_ref_target 本拍真实目标角(deg)
 * @return 限幅后的目标角(deg); 未处于软回接期或 YAW_RECON_SLEW_EN=0 时原样返回
 */
static float YawReconnectSlew(float yaw_ref_target)
{
#if YAW_RECON_SLEW_EN
    if (yaw_recon_ticks > 0)
    {
        const float step = YAW_RECON_SLEW_DPS * 0.005f; // 每拍(5ms)允许的最大角度增量, deg
        float diff = yaw_ref_target - yaw_recon_ref;
        while (diff > 180.0f)  diff -= 360.0f;          // 归一到 ±180, 保证沿最短方向爬升
        while (diff < -180.0f) diff += 360.0f;
        if (diff > step)
            diff = step;
        else if (diff < -step)
            diff = -step;
        yaw_recon_ref += diff;
        if (yaw_recon_ref > 180.0f)  yaw_recon_ref -= 360.0f; // 基准保持在 ±180 域内, 避免无限累加
        if (yaw_recon_ref < -180.0f) yaw_recon_ref += 360.0f;
        yaw_recon_ticks--;
        dbg_yaw_recon_active = 1;
        dbg_yaw_recon_ticks  = yaw_recon_ticks;
        dbg_yaw_recon_ref    = yaw_recon_ref;
        return yaw_recon_ref;
    }
    dbg_yaw_recon_active = 0;
    dbg_yaw_recon_ticks  = 0;
    yaw_recon_ref        = yaw_ref_target;
    dbg_yaw_recon_ref    = yaw_recon_ref;
#endif
    return yaw_ref_target;
}
static void UpdateYawDebugData()
{
    if (yaw_motor == NULL)
        return;
    yaw_debug_angle_pid_ref = yaw_motor->motor_controller.angle_PID.Ref;
    yaw_debug_angle_pid_measure = yaw_motor->motor_controller.angle_PID.Measure;
    yaw_debug_angle_pid_err = yaw_motor->motor_controller.angle_PID.Err;
    yaw_debug_angle_pid_pout = yaw_motor->motor_controller.angle_PID.Pout;
    yaw_debug_angle_pid_iout = yaw_motor->motor_controller.angle_PID.Iout;
    yaw_debug_angle_pid_dout = yaw_motor->motor_controller.angle_PID.Dout;
    yaw_debug_angle_pid_output = yaw_motor->motor_controller.angle_PID.Output;
    yaw_debug_speed_pid_ref = yaw_motor->motor_controller.speed_PID.Ref;
    yaw_debug_speed_pid_measure = yaw_motor->motor_controller.speed_PID.Measure;
    yaw_debug_speed_pid_err = yaw_motor->motor_controller.speed_PID.Err;
    yaw_debug_speed_pid_pout = yaw_motor->motor_controller.speed_PID.Pout;
    yaw_debug_speed_pid_iout = yaw_motor->motor_controller.speed_PID.Iout;
    yaw_debug_speed_pid_dout = yaw_motor->motor_controller.speed_PID.Dout;
    yaw_debug_speed_pid_output = yaw_motor->motor_controller.speed_PID.Output;
    yaw_debug_motor_speed_aps = yaw_motor->measure.speed_aps;
    yaw_debug_motor_current = yaw_motor->measure.real_current;
    dbg_yaw_temperature = (float)yaw_motor->measure.temperature;
    yaw_debug_motor_ecd = yaw_motor->measure.ecd;
    yaw_debug_motor_angle_single_round = yaw_motor->measure.angle_single_round;
    yaw_debug_motor_total_angle = yaw_motor->measure.total_angle;
    yaw_debug_gyro_deg_per_sec = yaw_speed_feedback_deg_per_sec;
    // Yaw 电流观测: 同步最终注入值(含离线/禁用清零分支后的真实状态)
    dbg_yaw_current_ff = yaw_current_ff;
}
static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
float yaw_rpm; // 云台yaw电机转速,单位rpm
static BMI088Instance *bmi088; // 云台IMU
void GimbalInit()
{   
    // YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            // yaw GM6020 走 CAN2(hcan2) 槽位7, 0x1FE 电流控制帧 ±16384↔±3A
            // 【前置条件】该电机已用 RoboMaster Assistant 打开"电流环"开关(固件>=1.0.11.2), 否则整帧被丢弃:
            //     表现为 yaw_ref/摇杆都变、帧照发, 但电机零转矩、speed_aps=0、real_current 仅 -40~-60
            .can_handle = &hcan2,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // [yaw 两阶段调参-外环整定后回填占位] 当前为现有参数, 待外环(角度环)整定完成后替换为最终
                // Kp/Ki/Kd/限幅
                .Kp = 28.0, // [外环整定 2026-12-06 收尾] ±5deg 方波实测: 超调 17.4%->6.0%, 上升 117ms->92ms, 进带 387ms->204ms
                .Ki = 4.0,
                .Kd = 1.6,  // 外环微分先行(On_Measurement), 主要作用: 抑制 Kp28 下的换板超调
                .DeadBand = 0.1,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 200,
                .MaxOut = 5000,
            },
            .speed_PID = {
                // [yaw 两阶段调参-内环整定后回填占位] 当前为现有参数, 待内环(速度环)整定完成后替换为最终
                // Kp/Ki/Kd/限幅
                // [内环(MOTOR_FEED)整定结果 2026-12-05] ±180deg/s 方波(300ms半周期)实测:
                //   Kp 12.5->稳态±27, 25->±65, 35->±100, 50->±120, 70->±138, 100->±155, 130->±158, 160->±165
                //   Ki 5/15 对稳态无增益反而放大换向毛刺; Kp>=130 换向尖峰激增(>250deg/s 点次 14->120)
                // [内环(IMU 0x350 gyro 反馈)整定结果 2026-12-05] ±180deg/s 方波(300ms半周期)实测:
                //   Kp 40 -> +180段稳态66~110, -180段稳态-98~-110, 无振荡但增益不足
                //   Kp 80 -> 稳态+145/-149, 误差约35dps, 超调小, 角度摆幅39.7°
                //   Kp 100-> 稳态+155/-155 但换向尖峰226/-239, 摆幅51.7°, 出现振荡倾向
                //   Ki 3 在方波换向时反向拖累, 稳态反而降到130, 维持 Ki=0
                //   选定 Kp=80/Ki=0/Kd=0: 跟踪约 81%, 无高频自激; 剩余约35dps 稳态偏差需靠速度前馈补偿
                // [内环(编码器 raw + 15Hz 一阶低通 反馈, yaw_speed_fb_src=0) 整定结果 2026-12-06] 50dps 方波实测:
                //   基线 Kp80/Ki140/Kff0.62 -> 稳态过冲 58~64dps, 换向持续低频摆动;
                //   Ki=0 -> 稳态仅 33dps(纯比例+前馈不足), 积分是补稳态的必要项;
                //   Ki=90/105 -> 稳态又回到 56~65dps, 该链路对 Ki 极敏感(阈值型);
                //   选定 Kp=55/Ki=75 + 视觉速度前馈(见 YAW_SPEED_FF_VISION_*):
                //   40°行程稳态误差约 5~10dps 且换向更快(136点), 80°行程稳态误差 4dps, 无自激.
                .Kp = 55.0,
                .Ki = 75.0,
                .Kd = 0.0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3000, // 积分限幅1000: 只补稳态微差, 不负责越静摩擦死区(死区由Yaw死区补偿偏置克服, 否则积分硬爬死区形成静止极限环摆荡)
                .MaxOut = 16384,
            },
            .other_angle_feedback_ptr = &yaw_cmd_recv.yaw_angle, // [IMU角度反馈] 云台板CAN下发IMU/EKF解算yaw角, 单位deg, 与电机total_angle同域
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &yaw_speed_loop_fb_dps, // [速度环反馈] 指向 yaw_speed_loop_fb_dps, 内容由 YawSpeedLoopFbUpdate 每周期刷新: 编码器 raw 经 15Hz 低通(src=0, 默认) 或 IMU 陀螺直通(src=1); 单元 deg/s, 与速度环目标同域. 原 &yaw_speed_feedback_deg_per_sec(IMU 遥测) 仍保留用于 CAN 遥测与辨识采样, 但不再直接作为速度环反馈
            // yaw 前馈注入点: 速度环前 yaw_speed_ff(deg/s, 与速度反馈同域),
            // 末端电流前馈 yaw_current_ff(控制量, 视觉链路前馈注入电流码)
            .speed_feedforward_ptr = &yaw_speed_ff,
            .current_feedforward_ptr = &yaw_current_ff,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED, // [IMU角度反馈] 取 other_angle_feedback_ptr(yaw_cmd_recv.yaw_angle, 单位deg, 与电机total_angle同域)
            // [速度环反馈源] 恒定 OTHER_FEED, 取 other_speed_feedback_ptr(yaw_speed_loop_fb_dps);
            // 反馈究竟来自编码器(经 15Hz 低通)还是 IMU 陀螺, 由 yaw_speed_fb_src 在 YawSpeedLoopFbUpdate 内决定,
            // 不再通过切换 FEED 类型区分 —— 否则编码器分支只能取 measure.speed_aps 原值, 无法插入滤波.
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP, // 角度环+速度环串级(双环): 角度环(outer=ANGLE_LOOP, IMU 角反馈)输出速度目标, 速度环(IMU 陀螺反馈)输出电流码
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            // 使能速度环+电流环前馈通道; 必须与 feedforward_ptr 成对设置,
            // 只置标志位而不填指针会解引用 NULL 导致硬件错误
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
        },
        .motor_type = GM6020};
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = DJIMotorInit(&yaw_config);
    // [上电回填] 速度环/角度环 PID 单一真源: DJIMotorInit 后立即覆盖为下列标定值
    // 速度环: Kp=55 Ki=75 Kd=0 (实测选定); 角度环: Kp=28 Ki=2 Kd=1.6, 输出上限 5000 deg/s
    yaw_motor->motor_controller.speed_PID.Kp = 55.0f;
    yaw_motor->motor_controller.speed_PID.Ki = 75.0f;
    yaw_motor->motor_controller.speed_PID.Kd = 0.0f;
    yaw_motor->motor_controller.angle_PID.Kp = 28.0f;
    yaw_motor->motor_controller.angle_PID.Ki = 2.0f;
    yaw_motor->motor_controller.angle_PID.Kd = 1.6f;
    yaw_motor->motor_controller.angle_PID.MaxOut = 5000.0f;
    CANComm_Init_Config_s yaw_comm_config = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x351,
            .rx_id = 0x350,
        },
        .send_data_len = sizeof(Yaw_Upload_Data_s),
        .recv_data_len = sizeof(Yaw_Ctrl_Cmd_s),
        // 20 拍(100Hz DaemonTask) = 200ms 才判离线: 0x350 每周期 4 分包, 切换瞬间偶发丢包
        // 若沿用 10(100ms) 容易把总线瞬时拥塞误判为断链, 进而在切换时停 yaw 电机
        .daemon_count = 20,
    };
    yaw_can_comm = CANCommInit(&yaw_comm_config);
    // 遥控原始值转发接收: 云台板经 0x352 每周期发送, 本板解包写入 dbg_rc_* 供 VarScope 观测
    CANComm_Init_Config_s rc_comm_config = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x353, // 本板不发送该帧, tx 仅占位(与 rx 0x352 区分)
            .rx_id = 0x352,
        },
        .send_data_len = sizeof(RC_Trans_Data_s),
        .recv_data_len = sizeof(RC_Trans_Data_s),
        .daemon_count = 10,
    };
    rc_can_comm = CANCommInit(&rc_comm_config);
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}
/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 遥控原始值: 云台板 0x352 每周期转发, 解包刷新 dbg_rc_* 供 VarScope 观测(与 yaw 链路在线与否无关)
    if (CANCommIsOnline(rc_can_comm))
    {
        rc_trans_recv = *(RC_Trans_Data_s *)CANCommGet(rc_can_comm);
        dbg_rc_rocker_l_ = (float)rc_trans_recv.rocker_l_;
        dbg_rc_rocker_l1 = (float)rc_trans_recv.rocker_l1;
        dbg_rc_rocker_r_ = (float)rc_trans_recv.rocker_r_;
        dbg_rc_rocker_r1 = (float)rc_trans_recv.rocker_r1;
        dbg_rc_dial      = (float)rc_trans_recv.dial;
    }
    // [速度环反馈刷新] 每个控制周期最先刷新, 保证任何分支(含下方链路离线保护 return)都不出现反馈冻结:
    // 编码器分支取自 1kHz 更新的 measure.speed_aps, 即使 0x350 断链也能持续给出真实速度反馈.
    // IMU 分支此处取的是上一拍 0x350 解出的 gyro(本拍值在其后更新), 5ms 差异对阶梯保持信号可忽略.
    YawSpeedLoopFbUpdate();
    // [IMU 反馈模式必须在线] YAW_SPEED_IMU_FEED_EN=1 时速度反馈来自 0x350 的 gyro,
    // 断链后若仍走在线分支, 会拿"冻结的 gyro 常数"当真实反馈持续积分, 速度环误差恒为
    // ref-constant, Iout 一路积到 MaxOut -> 恒定大电流堵转(实测 CURREF≈-5469 长期保持,
    // CURPEAK 打满 16384). 故断链必须走 freeze/停机保护, 不能让电机带电流保持.
    if (!CANCommIsOnline(yaw_can_comm) && !yaw_swd_inject_en)
    {
        yaw_can_rx_ok = 0;
        // 连续离线拍数统计: 用于区分瞬时丢帧(CAN 邮箱满 / 单包丢失 / 总线拥塞)与真实断链
        if (yaw_can_off_ticks < 0xFFFF) yaw_can_off_ticks++;
        if (yaw_can_off_ticks > yaw_can_off_max) yaw_can_off_max = yaw_can_off_ticks;
        if (yaw_can_off_ticks == 1) yaw_can_off_events++;
#if YAW_LINK_FREEZE_EN
        if (yaw_can_off_ticks < YAW_LINK_LOST_CONFIRM_TICKS)
        {
            // 1~2 拍瞬时抖动(<=10ms): 只保持上一拍输出, 不动 PID 状态.
            // 理由: 10ms 内速度环积分增量 = Ki*err*dt 极小, 不足以造成饱和; 若这种单拍抖动也冻结并清积分,
            //       高频抖动会让积分永远长不起来, 等于废掉 I 作用(稳态误差/摩擦补偿失效).
            UpdateYawDebugData();
            return;
        }
        // ================= 链路中断确认: PID 冻结保持 =================
        // 为什么必须冻结而不是"啥也不做 return":
        //   IMU 角度(ANGLE_LOOP OTHER_FEED)与陀螺速度(SPEED_LOOP OTHER_FEED)都来自 0x350,
        //   断链后这两个反馈被冻结成常数, 而目标仍在按最后一拍命令执行; DJIMotorControl() 由
        //   1kHz 定时器独立驱动, 完全不受本函数影响, 会拿着冻结反馈持续积分. 200ms 内速度环
        //   Iout 就能积到 MaxOut 饱和, 链路恢复瞬间输出大电流阶跃 -> 曲线突跳超调.
        //   冻结后输出固定为中断前最后一拍电流码: 力矩保持(不掉力, 比停机温和)、积分不增长
        //   (无饱和)、恢复第一拍无阶跃.
        yaw_speed_ff = 0.0f;      // 前馈清零: 断链期间不允许残留前馈继续注入
        yaw_current_ff = 0.0f;
        dbg_yaw_current_ff = 0.0f;
        if (!yaw_link_was_hold)
        {
            DJIMotorSetPidFreeze(yaw_motor, 1);
            yaw_link_was_hold = 1;
            yaw_link_freeze_events++;
        }
        dbg_yaw_pid_freeze = 1;
        yaw_can_rx_lost++;        // 断链累计(每拍 +1, 200Hz)
        if (yaw_can_off_ticks >= YAW_LINK_STOP_TICKS)
        {
            // 长时间断链(默认 2s): 反馈彻底不可信, 不能继续盲保持恒定力矩, 真停机并清积分,
            // 防电机持续单向漂移/发热; 恢复时由在线分支重新使能 + 软回接.
            DJIMotorSetPidFreeze(yaw_motor, 0);
            DJIMotorResetPidState(yaw_motor);
            DJIMotorStop(yaw_motor);
            yaw_feedback_send.online = 0;
        }
        else
        {
            // 保持期内力矩仍在, 反馈语义仍算在线(真正离线由云台板侧 0x351 daemon 自行判定)
            yaw_feedback_send.online = 1;
        }
        yaw_feedback_send.yaw_motor_single_round_angle =
            yaw_motor->measure.angle_single_round;
        yaw_feedback_send.yaw_angle = yaw_cmd_recv.yaw_angle;
        yaw_feedback_send.yaw_speed = yaw_motor->measure.speed_aps;
        UpdateYawDebugData();
        CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);
        return;
#else
        // ================= 旧行为(YAW_LINK_FREEZE_EN=0 时启用, 可随时回退) =================
        if (yaw_can_off_ticks < YAW_LINK_LOST_CONFIRM_TICKS)
        {
            // 瞬时丢帧(未达确认拍数): 保持上一拍控制输出, 不停电机 / 不清前馈, 避免切换瞬间 yaw 掉力
            UpdateYawDebugData();
            return;
        }
        yaw_can_rx_lost++;   // 断链累计(每拍 +1, 200Hz)
        DJIMotorStop(yaw_motor);
        // 通信离线: 清零前馈防残留注入
        yaw_speed_ff = 0.0f;
        yaw_current_ff = 0.0f;
        yaw_feedback_send.yaw_motor_single_round_angle =
            yaw_motor->measure.angle_single_round;
        yaw_feedback_send.yaw_angle = yaw_cmd_recv.yaw_angle;
        yaw_feedback_send.yaw_speed = yaw_motor->measure.speed_aps;
        yaw_feedback_send.online = 0;
        UpdateYawDebugData();
        CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);
        return;
#endif
    }
    yaw_can_rx_ok = 1;
    yaw_can_off_ticks = 0;   // 恢复在线: 清零连续离线计数(滞回观测口径)
    yaw_can_rx_cnt++;   // 收帧计数(在线期间每拍 +1, 200Hz 下应 ~200/s)
    yaw_cmd_recv = *(Yaw_Ctrl_Cmd_s *)CANCommGet(yaw_can_comm);
    yaw_speed_feedback_deg_per_sec = yaw_cmd_recv.yaw_gyro * RAD_2_DEGREE;
#if YAW_LINK_FREEZE_EN
    // ================= 链路恢复软回接(仅在中断->在线的边沿执行一次) =================
    // 1) 清三环积分/微分历史: 断链期间残留的 Iout 若带回来, 恢复第一拍就已是饱和输出;
    // 2) 解除 PID 冻结: 恢复三环计算;
    // 3) 启动斜率限幅: 断链期间视觉可能已把目标推远, 直接给大误差会瞬间拉满角度环 P 项,
    //    故以恢复瞬间实际角度为基准按 YAW_RECON_SLEW_DPS 爬到真实目标.
    if (yaw_link_was_hold)
    {
        DJIMotorResetPidState(yaw_motor);
        DJIMotorSetPidFreeze(yaw_motor, 0);
        yaw_link_was_hold = 0;
#if YAW_RECON_SLEW_EN
        yaw_recon_ref   = yaw_cmd_recv.yaw_angle;   // 基准 = 恢复瞬间实际角度, 保证电流无阶跃
        yaw_recon_ticks = YAW_RECON_SLEW_TICKS;
        dbg_yaw_recon_ref = yaw_recon_ref;
#endif
    }
    dbg_yaw_pid_freeze = 0;
#endif
    // ---- Yaw 视觉链路前馈(0x350): 仅加速度项(速度项已移除), 阈值门控 + 限幅 ±12000 ----
    // I_ff = YAW_FF_ACC_GAIN * (yaw_acc * RAD_2_DEGREE)
    //   v_ref = yaw_cmd_recv.yaw_vel(deg/s), 仅用于门控与速度环前馈, 不再进电流前馈;
    //   yaw_acc 乘 RAD_2_DEGREE 换算为 deg/s^2 后按系数线性补偿;
    // 阈值门控: |v_ref|<=YAW_FF_V_THRESH(静止/小信号/视觉噪声)一律不注入;
    // 速度环前馈通道(yaw_speed_ff): 视觉 yaw_vel 经迟滞门控后产出 yaw_speed_ff_vision,
    //   在下方 yaw_speed_ff 赋值处叠加; YAW_SPEED_FF_VISION_EN=0 时恒 0.
    // 本块位于 SetRef 链最早处, 是电流前馈与视觉速度前馈的唯一赋值点.
    // [SWD 视觉链路注入] 无视觉时用 SWD 写入的速度/加速度替代 0x350 视觉输入;
    //   必须放在 yaw_cmd_recv 从 CAN 缓冲整包赋值之后, 否则离线时会被缓冲里的 0 覆盖回零.
    //   仅覆盖 yaw_vel/yaw_acc 与 enable/mode(保证流程走到控制态), 不改动其它反馈量.
    if (yaw_swd_inject_en)
    {
        yaw_cmd_recv.enable  = 1;
        yaw_cmd_recv.mode    = GIMBAL_GYRO_MODE;
        yaw_cmd_recv.yaw_vel = yaw_swd_inject_vel;
        yaw_cmd_recv.yaw_acc = yaw_swd_inject_acc;
    }
    dbg_yaw_ff_v_ref = yaw_cmd_recv.yaw_vel;
    dbg_yaw_ff_acc = yaw_cmd_recv.yaw_acc;   // [yaw 前馈观测] 视觉下发加速度原值(rad/s^2), 门控前后均记录
    // [视觉速度门控] 迟滞死区: 进入用 YAW_FF_V_ENTER_THRESH, 退出用 YAW_FF_V_EXIT_THRESH;
    //   单向阈值会在 |v_ref| 贴着门限时反复开关, 每次开关都是转矩突跳, 故用迟滞.
    // [加速度门控修正] a 与 v 相位差 90deg, v 过零点正是 |a| 峰值处. 若只按 |v| 门控,
    //   会在 yaw 换向瞬间(a 最大)把加速度前馈整段掐掉 —— 既削掉惯量补偿效果,
    //   又在开门那一拍产生电流阶跃. 故改为 v/a 联合门控: 任一超进入阈值即开门,
    //   两者都低于退出阈值才关门. v 过零时 v_ref≈0, 速度环前馈自然≈0, 不会多注入.
    // [退出判定语义已改] YAW_FF_V_EXIT_THRESH 由"低速退出"改为"高速关断", 见块内首条判定.
    {
        const float a_dps2 = yaw_cmd_recv.yaw_acc * RAD_2_DEGREE;
        const float v_abs  = fabsf(yaw_cmd_recv.yaw_vel);
        const float a_abs  = fabsf(a_dps2);
        // [高速关断 - 最高优先级] |yaw_vel| 高于 YAW_FF_V_EXIT_THRESH 时无条件关门.
        //   该判定放在开/关门判定之前, 速度持续超限期间门保持关闭, 不会被下面的开门条件
        //   重新拉起, 避免 200Hz 反复翻转并连续注入电流阶跃.
        if (v_abs > YAW_FF_V_EXIT_THRESH)
        {
            yaw_ff_vision_gate = 0;
        }
        else if (yaw_ff_vision_gate == 0)
        {
            // 开门: |v| 超进入阈值, 或 |a| 超进入阈值(任一满足)
            if (v_abs > YAW_FF_V_ENTER_THRESH ||
                a_abs > YAW_FF_ACC_ENTER_THRESH)
                yaw_ff_vision_gate = 1;
        }
        else
        {
            // 低速静止关闭: |v| 与 |a| 都低于退出阈值才关门
            if (v_abs <= YAW_FF_V_ENTER_THRESH &&
                a_abs <= YAW_FF_ACC_EXIT_THRESH)
                yaw_ff_vision_gate = 0;
        }
    }
    if (yaw_ff_vision_gate)
    {
        const float v_ref = yaw_cmd_recv.yaw_vel;
        // [速度电流前馈已移除] 视觉 yaw_vel 已由 yaw_speed_ff_vision 叠加到
        //   速度环给定, 电流侧若再叠速度比例项即同一速度被补偿两次(重复/过驱),
        //   故电流前馈只保留加速度项.
        float yaw_ff_current =
            YAW_FF_ACC_GAIN * (yaw_cmd_recv.yaw_acc * RAD_2_DEGREE);
        // [acc 前馈诊断] 记录未限幅量与饱和占比: 如果 dbg_yaw_ff_acc_ratio 很高,
        //   说明前馈长期贴限幅, 波形被削成平顶, 补相位效果打折, 此时加增益无效,
        //   必须先提 YAW_FF_ACC_MAX 或降低视觉 a 的饱和.
        dbg_yaw_ff_acc_deg = yaw_cmd_recv.yaw_acc * RAD_2_DEGREE;
        dbg_yaw_ff_acc_i   = yaw_ff_current;
        dbg_yaw_ff_acc_on_cnt++;
        if (yaw_ff_current > YAW_FF_ACC_MAX)
        {
            yaw_ff_current = YAW_FF_ACC_MAX;
            dbg_yaw_ff_acc_sat_cnt++;
        }
        else if (yaw_ff_current < -YAW_FF_ACC_MAX)
        {
            yaw_ff_current = -YAW_FF_ACC_MAX;
            dbg_yaw_ff_acc_sat_cnt++;
        }
        dbg_yaw_ff_acc_ratio = (dbg_yaw_ff_acc_on_cnt > 0U)
                                   ? (float)dbg_yaw_ff_acc_sat_cnt / (float)dbg_yaw_ff_acc_on_cnt
                                   : 0.0f;
        dbg_yaw_ff_active = 1;
        yaw_speed_ff = 0.0f;   // 视觉链路不在此写速度环前馈(会被后续直通块覆盖), 改走 yaw_speed_ff_vision
        yaw_current_ff = yaw_ff_current;
        // [视觉角速度 -> 速度环给定] 量纲 deg/s, 与速度环目标/反馈同域, 可直接叠加;
        //   此处只产出中间量, 真正叠加在下方 yaw_speed_ff 赋值处
        if (yaw_ff_vision_en)
        {
            float v_ff = yaw_speed_ff_vision_gain * v_ref;
            if (v_ff > YAW_SPEED_FF_VISION_MAX)
                v_ff = YAW_SPEED_FF_VISION_MAX;
            else if (v_ff < -YAW_SPEED_FF_VISION_MAX)
                v_ff = -YAW_SPEED_FF_VISION_MAX;
            yaw_speed_ff_vision = v_ff;
        }
        else
        {
            yaw_speed_ff_vision = 0.0f;
        }
    }
    else
    {
        dbg_yaw_ff_active = 0;
        yaw_speed_ff = 0.0f;
        yaw_current_ff = 0.0f;
        yaw_speed_ff_vision = 0.0f;
    }
    dbg_yaw_ff_vision = yaw_speed_ff_vision;   // [yaw 前馈观测] 实际注入速度环给定值(deg/s)
    dbg_yaw_current_ff = yaw_current_ff;   // [yaw 电流观测] 记录实际注入电流前馈(控制量)
    if (!yaw_cmd_recv.enable ||
        yaw_cmd_recv.mode == GIMBAL_ZERO_FORCE)
    {
        DJIMotorStop(yaw_motor);
        // 使能/模式非控制态: 清零前馈防残留注入
        yaw_speed_ff = 0.0f;
        yaw_current_ff = 0.0f;
        yaw_speed_ff_vision = 0.0f;   // 视觉速度注入量同步清零
        yaw_ff_vision_gate = 0;
    }
    else
    {
        DJIMotorEnable(yaw_motor);
        // 每周期强制覆盖反馈源: 与 GimbalInit 初始化一致, 否则初始化被此处覆盖失效
        // ANGLE_LOOP 保持 OTHER_FEED(IMU 角度); SPEED_LOOP 亦固定 OTHER_FEED,
        // 其内容为 yaw_speed_loop_fb_dps(编码器经 15Hz 低通 / IMU 直通, 由 yaw_speed_fb_src 切换),
        // 故此处不再按反馈源改 FEED 类型, 否则编码器分支会绕过滤波直接取 measure.speed_aps.
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        float yaw_ref_cmd = yaw_cmd_recv.yaw_ref;
        // ---- Yaw 遥控角度控制: 左开关下档不再本地接管(原 YAW_RC_ANGLE_SW 分支已停用) ----
        // 下档恢复原始 0x350 角度目标链: yaw_ref_cmd = yaw_cmd_recv.yaw_ref,
        // 目标由云台板 RemoteControlSet 以左摇杆 rocker_l_ 积分后经 0x350 下发;
        // 角度反馈为 IMU(yaw_cmd_recv.yaw_angle), 速度反馈为 IMU 陀螺速度(见 YAW_SPEED_IMU_FEED_EN).
        // 角度环+速度环串级: pid_ref=0x350 角度目标(deg) -> 角度环(IMU 角反馈) -> 速度环(IMU 陀螺反馈) -> 电流码.
        // 链路中断恢复后的前 YAW_RECON_SLEW_TICKS 拍: 目标经斜率限幅软回接, 避免恢复瞬间大误差打进角度环
        // 造成电流阶跃超调; 未处于软回接期时该函数原样返回, 对正常控制零改动.
        yaw_ref_cmd = YawReconnectSlew(yaw_ref_cmd);
        // ---- Yaw 速度环目标前馈: 视觉角速度注入 ----
        // 视觉下发的 yaw_vel(0x350, deg/s) 经迟滞门控/限幅后写入 yaw_speed_ff,
        // dji_motor.c 在速度环 PIDCalculate 之前执行 pid_ref += *speed_feedforward_ptr,
        // 故与速度环目标/反馈同为 deg/s 量纲; 遥控模式下 yaw_vel=0, 门控不开, 本项自然为 0.
        // 与 yaw_current_ff 通路相互独立: 本条只动速度环目标, 不碰末端电流前馈.
#if YAW_SPEED_FF_EN
        yaw_speed_ff = yaw_speed_ff_vision;
        dbg_yaw_speed_ff = yaw_speed_ff;
        dbg_yaw_speed_ff_ref = yaw_ref_cmd + yaw_speed_ff;
#else
        yaw_speed_ff = 0.0f;
        dbg_yaw_speed_ff = 0.0f;
        dbg_yaw_speed_ff_ref = yaw_ref_cmd;
#endif
        DJIMotorSetRef(yaw_motor, yaw_ref_cmd);
        // [yaw 电流观测] 记录实际注入的电流前馈量(控制量), 供 VarScope 观察; 控制零改动
        dbg_yaw_current_ff = yaw_current_ff;
        // ---- Yaw 跟随观测(每周期更新, VarScope 只读, 控制零改动) ----
        dbg_yaw_ref_cmd = yaw_ref_cmd;
        dbg_yaw_fb_angle = yaw_cmd_recv.yaw_angle;
        dbg_yaw_angle_err = dbg_yaw_ref_cmd - dbg_yaw_fb_angle;
    }
    yaw_feedback_send.yaw_motor_single_round_angle =
        yaw_motor->measure.angle_single_round;
    yaw_feedback_send.yaw_angle = yaw_cmd_recv.yaw_angle;
    yaw_feedback_send.yaw_speed = yaw_motor->measure.speed_aps;
    yaw_feedback_send.online = 1;
    CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);
    yaw_rpm = (yaw_motor->measure.speed_aps)/6.0f;
    UpdateYawDebugData();
}