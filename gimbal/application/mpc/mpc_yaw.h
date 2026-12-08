/**
 ******************************************************************************
 * @file    mpc_yaw.h
 * @author  HNU YueLu EC
 * @brief   yaw 轴无约束解析 MPC(第一版: LQR 型滚动时域 + 稳态前馈)
 *          跑在云台板 RobotTask(200Hz), 消费视觉一步预测目标,
 *          输出角度参考经 0x350 下发, 底盘 yaw 角度环跟踪执行。
 *
 * 模型:  J * dω/dt = Kt * I - b * ω   (刚体 + 线性阻尼)
 *    J  = 0.066 kg·m²   (开环电流阶跃粗测)
 *    b  = 0.155 N·m·s/rad (稳态粗测, 1000/2000 码两组一致)
 *    Kt = 0.741 N·m/A   (GM6020 官方转矩常数 741mN·m/A)
 *    电流码值 16384 <-> 3A (官方电流给定范围)
 *
 * 第一版实现: 无约束离散 LQR-MPC(预测时域内参考零阶保持时,
 *   有限时域最优解收敛为 LQR 反馈 + 稳态前馈), 无在线 QP;
 *   后续升级方向: 在线 OSQP 加电流/角速度限幅约束。
 ******************************************************************************
 */
#ifndef MPC_YAW_H
#define MPC_YAW_H

#include <stdint.h>

typedef struct
{
    float theta_deg;      // 当前 yaw 反馈(IMU YawTotalAngle 累积角, deg)
    float omega_rads;     // 当前 yaw 角速度(IMU 陀螺 z 轴, rad/s, 云台系)
    float theta_ref_deg;  // 视觉一步目标(单圈域, deg)
    float omega_ref_rads; // 视觉参考角速度(rad/s)
    uint8_t reset;        // 1=强制复位(目标来源切换/首次使能)
} MpcYawIn_t;

typedef struct
{
    float theta_ref_out_deg; // 下发角度参考(累积域, deg)
    float current_a;         // 内部最优电流(A, 调试观测)
    float err_deg;           // 最短弧角度误差(deg, 调试观测)
} MpcYawOut_t;

/**
 * @brief 初始化 MPC(LQR 增益已按当前模型参数硬编码, 仅做状态复位)
 */
void MpcYawInit(void);

/**
 * @brief 每周期求解一步: 最短弧误差 -> LQR 反馈 + 稳态前馈 -> 限幅
 *        -> 模型一步仿真出期望角度, 供底盘角度环跟踪
 * @param in  当前状态与视觉一步参考
 * @param out 输出角度参考(累积域 deg)与调试量
 */
void MpcYawSolve(const MpcYawIn_t *in, MpcYawOut_t *out);

#endif // !MPC_YAW_H
