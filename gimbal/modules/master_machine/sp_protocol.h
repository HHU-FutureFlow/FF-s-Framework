/**
 ******************************************************************************
 * @file    sp_protocol.h
 * @author  HNU YueLu EC
 * @brief   同济视觉 SP 协议串口模块(经 MicroUSB 虚拟串口 VCP 与视觉端通信)
 *          按《FF步兵SP自瞄移植改动清单》从 HDRM 移植到 FF-s-Framework 云台板
 ******************************************************************************
 * @attention
 *  - 帧头 'S','P' + CRC16(查表法, init=0xffff, 与视觉端 tools/crc.cpp 完全一致)
 *  - 本模块使用 bsp_usb(VCP), 发送 GimbalToVision / 接收解析 VisionToGimbal
 *  - 同一时刻 USB VCP 的 rx_cbk 只能被一个模块占用, 启用本模块后需停用
 *    master_process 的 VISION_USE_VCP 分支(见 robot_def.h)
 ******************************************************************************
 */
#ifndef SP_PROTOCOL_H
#define SP_PROTOCOL_H

#include <stdint.h>

/* 下位机 -> 视觉: 云台姿态/弹道状态上报 (视觉端 io::GimbalToVision) */
#pragma pack(1)
typedef struct
{
    uint8_t head[2];    // 'S','P'
    uint8_t mode;       // 0:不可接管 1:世界系可接管 2:仅本地IMU采集(不可接管)
    float q[4];         // 四元数, wxyz 顺序
    float yaw;          // 云台 yaw 角
    float yaw_vel;      // yaw 角速度
    float pitch;        // 云台 pitch 角
    float pitch_vel;    // pitch 角速度
    float bullet_speed; // 弹速 m/s
    uint16_t bullet_count; // 累计发弹计数
    uint16_t crc16;     // 帧校验(小端, 计算范围=除本字段外全部)
} SP_GimbalToVision_t;

/* Optional timestamp prefix. It precedes the legacy SP frame in the same USB
 * transfer, so unmodified legacy vision programs keep finding the old frame. */
typedef struct
{
    uint8_t head[2];       // 'T','S'
    uint16_t sequence;
    uint32_t sample_time_us;
    uint16_t crc16;
} SP_FeedbackTiming_t;

/* 视觉 -> 下位机: 云台控制指令 (视觉端 io::VisionToGimbal) */
typedef struct
{
    uint8_t head[2];    // 'S','P'
    uint8_t mode;       // 0:不控制 1:控制 2:单发请求 3:连发电平
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    uint16_t crc16;     // 帧校验(小端)
} SP_VisionToGimbal_t;
#pragma pack()
_Static_assert(sizeof(SP_VisionToGimbal_t)==29,"SP command ABI");
_Static_assert(sizeof(SP_GimbalToVision_t)==43,"SP feedback ABI");
_Static_assert(sizeof(SP_FeedbackTiming_t)==10,"SP timing prefix ABI");

/**
 * @brief 初始化 SP 协议模块(注册 USB VCP 接收回调)
 * @note  在 StartINSTASK 中 INS_Init 之后调用; 与 master_process 的 VCP 分支互斥
 */
void SPProtocolInit(void);

/**
 * @brief 发送一帧云台姿态上报(由1 kHz电机任务每周期调用；忙时不排队旧姿态)
 * @note  姿态数据默认取自 INS(四元数 wxyz / Yaw/Pitch / Gyro),
 *        单位: 角度=rad, 角速度=rad/s; 反馈源全部来自云台 C 板
 */
void SPProtocolSend(void);

/**
 * @brief 设置上报接管状态(0:不可接管 1:可接收世界系自瞄指令)
 */
void SPProtocolSetMode(uint8_t mode);

/**
 * @brief 设置弹速与累计发弹数
 */
void SPProtocolSetBullet(float speed, uint16_t count);

/* 200 Hz manual-mode read-only diagnostic: raw RC sticks and the chassis command actually
 * sent over CAN. It never participates in control. */
void SPProtocolSetManualDriveDiagnostic(int16_t rc_x, int16_t rc_y,
                                        int16_t cmd_vx_mm_s, int16_t cmd_vy_mm_s,
                                        uint8_t left_switch, uint8_t right_switch,
                                        uint8_t drive_mode);

/**
 * @brief 获取最近一帧视觉控制指令(校验通过才更新)
 */
const SP_VisionToGimbal_t *SPProtocolGetRecv(void);

/**
 * @brief 视觉在线状态查询(在线返回非0)
 * @note  内部基于 sp_daemon 判断: 距上次有效帧 50ms 内视为在线;
 *        离线/未初始化时返回 0, 供消费口做视觉掉线保护(停止累加旧增量)
 */
uint8_t SPProtocolIsOnline(void);

uint32_t SPProtocolGetRxValidCount(void);
uint32_t SPProtocolGetRxAgeMs(void);
uint64_t SPProtocolGetRxTimeUs(void);

uint32_t SPProtocolSnapshot(SP_VisionToGimbal_t *, uint64_t *rx_time_us);
/* FF navigation A5 command, SI units, chassis body frame: forward, left, CCW.
 * Returns 0 until a checksum-valid frame has arrived; caller checks age. */
uint8_t SPProtocolNavigationSnapshot(float *vx_m_s, float *vy_m_s,
                                     float *wz_rad_s, uint32_t *age_ms);
#endif // !SP_PROTOCOL_H
