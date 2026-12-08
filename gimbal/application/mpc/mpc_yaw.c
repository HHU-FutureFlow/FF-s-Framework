/**
 ******************************************************************************
 * @file    mpc_yaw.c
 * @author  HNU YueLu EC
 * @brief   yaw 轴无约束解析 MPC 实现(详见 mpc_yaw.h)
 *
 * 求解: 离散模型
 *   θ(k+1) = θ(k) + Ts·ω(k)
 *   ω(k+1) = (1 - Ts·b/J)·ω(k) + (Ts·Kt/J)·I(k)
 * 代价 J = Σ [ q1·Δθ² + q2·Δω² + r·I² ]
 * 无约束最优 = LQR 状态反馈 + 稳态前馈:
 *   I*(k) = -K·[Δθ, Δω]ᵀ + (b/Kt)·ω_ref
 * 输出: 用 I* 模型一步仿真, 期望角度 θ*_1 = θ + Ts·ω_next(累积域)
 *   (MPC 规划角度轨迹, 底盘角度环跟踪)
 ******************************************************************************
 */
#include "mpc_yaw.h"
#include <math.h>

/* ---- 模型参数(开环辨识初值, 实车后可重标) ---- */
#define MPC_TS_S     0.005f   // 控制周期 200Hz(RobotTask)
#define MPC_J_KGM2   0.066f   // yaw 惯量
#define MPC_B_NMS    0.155f   // yaw 阻尼
#define MPC_KT_NMA   0.741f   // GM6020 转矩常数

/* ---- 权重(q1 角度 / q2 角速度 / r 电流) ---- */
#define MPC_Q1       1.0f
#define MPC_Q2       0.1f
#define MPC_R        0.05f

/* ---- LQR 反馈增益(Riccati 迭代解, 由模型参数+权重离线算出) ---- */
#define MPC_K1       4.28978445f
#define MPC_K2       1.42782346f

/* ---- 电流限幅(GM6020 电流给定 ±16384 <-> ±3A) ---- */
#define MPC_IMAX_A   3.0f

#define MPC_DEG2RAD 0.017453292519943295f
#define MPC_RAD2DEG 57.29577951308232f

static float last_theta_deg = 0.0f; // 复位锚点(防积分/参考跳变冲击)

void MpcYawInit(void)
{
    last_theta_deg = 0.0f;
}

void MpcYawSolve(const MpcYawIn_t *in, MpcYawOut_t *out)
{
    float theta = in->theta_deg;
    float omega = in->omega_rads;
    float theta_ref = in->theta_ref_deg;
    float omega_ref = in->omega_ref_rads;

    if (in->reset)
    {
        last_theta_deg = theta;
        out->theta_ref_out_deg = theta;
        out->current_a = 0.0f;
        out->err_deg = 0.0f;
        return;
    }

    /* 最短弧角度误差(目标单圈域 vs 反馈累积域, 归一到 [-180,180]) */
    float err_deg = theta_ref - theta;
    err_deg = fmodf(err_deg + 180.0f, 360.0f);
    if (err_deg < 0.0f)
        err_deg += 360.0f;
    err_deg -= 180.0f;

    float err_rad = err_deg * MPC_DEG2RAD;
    float domega = omega - omega_ref;

    /* LQR 反馈 + 稳态前馈电流 */
    float u = -(MPC_K1 * err_rad + MPC_K2 * domega) + (MPC_B_NMS / MPC_KT_NMA) * omega_ref;

    /* 电流限幅 */
    if (u > MPC_IMAX_A)
        u = MPC_IMAX_A;
    else if (u < -MPC_IMAX_A)
        u = -MPC_IMAX_A;

    /* 模型一步仿真: 下一拍角速度 -> 期望角度(累积域) */
    float omega_next = omega + MPC_TS_S * (MPC_KT_NMA * u - MPC_B_NMS * omega) / MPC_J_KGM2;
    float theta_next_deg = theta + MPC_TS_S * omega_next * MPC_RAD2DEG;

    out->theta_ref_out_deg = theta_next_deg;
    out->current_a = u;
    out->err_deg = err_deg;
}
