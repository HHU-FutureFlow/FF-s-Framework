#include "gimbal.h"
/**
 ******************************************************************************
 * @file    sp_protocol.c
 * @author  HNU YueLu EC
 * @brief   同济视觉 SP 协议串口模块实现(经 MicroUSB 虚拟串口 VCP)
 *          按《FF步兵SP自瞄移植改动清单》从 HDRM 移植到 FF-s-Framework 云台板
 * @attention
 *  - 帧结构/CRC16 与视觉端 tongjiceshi io::Gimbal 完全对齐(帧头'S''P'+crc16)
 *  - 接收在 USB 中断上下文(CDC_Receive_FS)触发, 回调内完成找帧头/凑帧/校验,
 *    避免数据被下一包覆盖; 帧可能被拆包/粘包, 采用逐字节状态机
 *  - 数据源由 HDRM 的 QEKF_INS 改为 FF 的 INS(ins_task.h 已开放 extern),
 *    反馈源全部来自云台 C 板; pitch 使用 INS.Pitch(FF 角度环反馈同源, 区别于
 *    HDRM 的 Roll 安装适配)
 ******************************************************************************
 */
#include "sp_protocol.h"

#include <stddef.h>
#include <math.h>
#include <string.h>

#include "bsp_usb.h"
#include "bsp_log.h"
#include "daemon.h"
#include "ins_task.h"
#include "bsp_dwt.h"
#include "robot_def.h"
#include "robot_cmd.h"
#include "stm32f4xx_hal.h"

_Static_assert(sizeof(SP_VisionToGimbal_t) == 29U, "SP command frame must be 29 bytes");
_Static_assert(sizeof(SP_GimbalToVision_t) == 43U, "SP feedback frame must be 43 bytes");
_Static_assert(sizeof(SP_FeedbackTiming_t) == 10U, "SP timing prefix must be 10 bytes");

/* ============================ CRC16(与视觉端一致) ============================ */
/* CRC16/MODBUS 查表法: init=0xffff, 字节流小端存放, 计算范围不含 crc16 字段 */
static const uint16_t SP_CRC16_TABLE[256] = {
  0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf, 0x8c48, 0x9dc1, 0xaf5a, 0xbed3,
  0xca6c, 0xdbe5, 0xe97e, 0xf8f7, 0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
  0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876, 0x2102, 0x308b, 0x0210, 0x1399,
  0x6726, 0x76af, 0x4434, 0x55bd, 0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
  0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c, 0xbdcb, 0xac42, 0x9ed9, 0x8f50,
  0xfbef, 0xea66, 0xd8fd, 0xc974, 0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
  0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3, 0x5285, 0x430c, 0x7197, 0x601e,
  0x14a1, 0x0528, 0x37b3, 0x263a, 0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
  0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9, 0xef4e, 0xfec7, 0xcc5c, 0xddd5,
  0xa96a, 0xb8e3, 0x8a78, 0x9bf1, 0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
  0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70, 0x8408, 0x9581, 0xa71a, 0xb693,
  0xc22c, 0xd3a5, 0xe13e, 0xf0b7, 0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
  0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036, 0x18c1, 0x0948, 0x3bd3, 0x2a5a,
  0x5ee5, 0x4f6c, 0x7df7, 0x6c7e, 0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
  0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd, 0xb58b, 0xa402, 0x9699, 0x8710,
  0xf3af, 0xe226, 0xd0bd, 0xc134, 0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
  0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3, 0x4a44, 0x5bcd, 0x6956, 0x78df,
  0x0c60, 0x1de9, 0x2f72, 0x3efb, 0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
  0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a, 0xe70e, 0xf687, 0xc41c, 0xd595,
  0xa12a, 0xb0a3, 0x8238, 0x93b1, 0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
  0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330, 0x7bc7, 0x6a4e, 0x58d5, 0x495c,
  0x3de3, 0x2c6a, 0x1ef1, 0x0f78};

static uint16_t SPGetCRC16(const uint8_t *data, uint32_t len)
{
    uint16_t crc16 = 0xffff;
    uint8_t byte, i;
    while (len--)
    {
        byte = *data++;
        i = (uint8_t)((crc16 ^ byte) & 0x00ff);
        crc16 = (uint16_t)((crc16 >> 8) ^ SP_CRC16_TABLE[i]);
    }
    return crc16;
}

/* 视觉端校验: 帧内 crc16 小端存放(低字节在前) */
static uint8_t SPCheckCRC16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = (uint16_t)((data[len - 1] << 8) | data[len - 2]);
    return SPGetCRC16(data, len - 2) == crc;
}

/* ============================ 发送(GimbalToVision) ============================ */
static uint8_t sp_send_mode = 0;       // 上报模式
static float sp_bullet_speed = 15.0f;  // 弹速 m/s
static uint16_t sp_bullet_count = 0;   // 累计发弹数
typedef struct __attribute__((packed)) {
    int16_t rc_x, rc_y, cmd_vx_mm_s, cmd_vy_mm_s;
    uint8_t left_switch, right_switch, drive_mode;
} SP_ManualDriveSnapshot_t;
static SP_ManualDriveSnapshot_t manual_drive_snapshot[2];
static volatile uint32_t manual_drive_generation;

void SPProtocolSetManualDriveDiagnostic(int16_t rc_x, int16_t rc_y,
                                        int16_t cmd_vx_mm_s, int16_t cmd_vy_mm_s,
                                        uint8_t left_switch, uint8_t right_switch,
                                        uint8_t drive_mode)
{
    const uint32_t next = manual_drive_generation + 1U;
    manual_drive_snapshot[next & 1U] = (SP_ManualDriveSnapshot_t){
        rc_x, rc_y, cmd_vx_mm_s, cmd_vy_mm_s, left_switch, right_switch,
        drive_mode};
    __DMB();
    manual_drive_generation = next;
}

volatile uint32_t dbg_sp_tx_ok_count;
volatile uint32_t dbg_sp_tx_busy_count;
volatile uint32_t dbg_sp_rx_byte_count;
volatile uint32_t dbg_sp_rx_valid_count;
volatile uint32_t dbg_sp_rx_crc_error_count;
volatile uint32_t dbg_sp_rx_value_error_count;
volatile uint32_t dbg_sp_rx_resync_count;
volatile uint32_t dbg_sp_rx_last_valid_tick_ms;
volatile uint64_t dbg_sp_rx_last_valid_time_us;
/* Calibration-only RAM evidence for host-write -> complete-command-RX delay.
 * It adds no USB/CAN traffic. Match crc16+generation against the host PVA
 * publish trace after the run; read only after control has finished. */
typedef struct {
    uint32_t receive_time_us;
    uint32_t generation;
    uint16_t crc16;
    uint8_t mode;
    uint8_t reserved;
} SP_CommandRxTrace_t;
#define SP_COMMAND_RX_TRACE_CAPACITY 128U
volatile SP_CommandRxTrace_t dbg_sp_command_rx_trace[SP_COMMAND_RX_TRACE_CAPACITY];
volatile uint32_t dbg_sp_command_rx_trace_write;

void SPProtocolSetMode(uint8_t mode) { sp_send_mode = mode; }
void SPProtocolSetBullet(float speed, uint16_t count)
{
    sp_bullet_speed = speed;
    sp_bullet_count = count;
}

void SPProtocolSend(void)
{
    /* NW is optional telemetry after the ordinary TS+SP frame.  It is
     * emitted at 50 Hz only when a fresh, valid chassis sample exists. */
    typedef struct __attribute__((packed)) {
        uint8_t head[2];
        uint16_t sequence;
        uint32_t wheel_sample_us,joint_sample_us;
        float vx_m_s,vy_m_s,wz_rad_s,residual_m2_s2;
        float joint_yaw_rad,joint_yaw_rate_rad_s;
        uint8_t valid;
        uint16_t crc16;
    } SP_NavigationTelemetry_t;
    _Static_assert(sizeof(SP_NavigationTelemetry_t)==39U,"navigation telemetry ABI");
    typedef struct __attribute__((packed)) {
        uint8_t head[2];
        uint16_t sequence;
        uint32_t sample_time_us;
        SP_ManualDriveSnapshot_t drive;
        uint16_t crc16;
    } SP_ManualDriveTelemetry_t;
    _Static_assert(sizeof(SP_ManualDriveTelemetry_t)==21U,"manual drive diagnostic ABI");
    // USB CDC异步发送期间不能覆盖正在使用的缓冲区。两个缓冲交替：忙时只
    // 重写未提交的候选缓冲，提交成功后才切换。
    typedef struct __attribute__((packed)) {
        SP_FeedbackTiming_t timing;
        SP_GimbalToVision_t feedback;
        SP_NavigationTelemetry_t navigation;
        SP_ManualDriveTelemetry_t manual_drive;
    } SP_TimedFeedback_t;
    _Static_assert(sizeof(SP_TimedFeedback_t)==113U,"timed feedback transfer ABI");
    static SP_TimedFeedback_t tx[2];
    static uint16_t sequence;
    static uint16_t nav_sequence;
    static uint32_t last_nav_generation;
    static uint32_t last_joint_us;
    static float last_joint_yaw;
    static uint8_t next = 0;
    static uint8_t nav_divider;
    static uint8_t manual_diag_divider;
    uint32_t nav_generation=0U;
    SP_TimedFeedback_t *packet=&tx[next];
    SP_GimbalToVision_t *frame = &packet->feedback;
    frame->head[0] = 'S';
    frame->head[1] = 'P';
    frame->mode = sp_send_mode;

    /* Same W as the chassis reference. Body gyro components are not Euler rates.
     * The legacy wire intentionally has pitch-down commands and pitch-up feedback. */
    uint32_t sample_time_us;
    const int pose_source=GimbalGetUploadFeedback(frame->q,&frame->yaw,&frame->yaw_vel,
                              &frame->pitch,&frame->pitch_vel,&sample_time_us);
    if(!pose_source)return;
    /* Feedback mode 2 identifies local INS capture data; it is deliberately
     * distinct from shared-W control availability (mode 1). Wire size and
     * cadence stay unchanged. This is not command-mode 2. */
    if(pose_source==2)frame->mode=2;

    frame->bullet_speed = sp_bullet_speed;
    frame->bullet_count = sp_bullet_count;

    frame->crc16 = SPGetCRC16((uint8_t *)frame, sizeof(*frame) - sizeof(frame->crc16));
    packet->timing.head[0]='T';packet->timing.head[1]='S';
    packet->timing.sequence=sequence++;
    packet->timing.sample_time_us=sample_time_us;
    packet->timing.crc16=SPGetCRC16((uint8_t *)&packet->timing,
        sizeof(packet->timing)-sizeof(packet->timing.crc16));
    uint16_t wire_size=sizeof(packet->timing)+sizeof(packet->feedback);
#ifdef GIMBAL_BOARD
    if (++nav_divider >= 20U) {
        nav_divider=0U;
        ChassisWheelPacket wheel;
        uint32_t wheel_us;
        const uint32_t generation=RobotCMDChassisWheel(&wheel,&wheel_us);
        float joint_yaw,joint_pitch;
        const uint32_t joint_us=(uint32_t)DWT_GetTimeline_us();
        if (generation && generation!=last_nav_generation &&
            GimbalGetJointPose(&joint_yaw,&joint_pitch) &&
            (uint32_t)(joint_us-wheel_us)<100000U) {
            SP_NavigationTelemetry_t *nav=&packet->navigation;
            nav->head[0]='N';nav->head[1]='W';nav->sequence=nav_sequence;
            nav->wheel_sample_us=wheel_us;nav->joint_sample_us=joint_us;
            nav->vx_m_s=wheel.vx_m_s;nav->vy_m_s=wheel.vy_m_s;
            nav->wz_rad_s=wheel.wz_rad_s;
            nav->residual_m2_s2=wheel.residual_m2_s2;
            /* Wheel-to-gun transform is R(-joint_yaw).  The same measured
             * mounting correction used for RC translation therefore enters
             * this telemetry with the opposite sign.  Do not alter the IMU
             * yaw or controller's joint feedback. */
            nav->joint_yaw_rad=remainderf(joint_yaw-
                CHASSIS_GUN_YAW_CALIBRATION_DEG*(3.14159265359f/180.0f),
                6.28318530718f);
            const uint32_t dt_us=joint_us-last_joint_us;
            nav->joint_yaw_rate_rad_s=(last_joint_us && dt_us>1000U && dt_us<100000U)
                ? remainderf(joint_yaw-last_joint_yaw,6.28318530718f)*1000000.0f/dt_us
                : 0.0f;
            nav->valid=(last_joint_us && dt_us>1000U && dt_us<100000U);
            nav->crc16=SPGetCRC16((uint8_t *)nav,sizeof(*nav)-2U);
            wire_size+=sizeof(*nav);
            nav_generation=generation;
            last_joint_yaw=joint_yaw;last_joint_us=joint_us;
        }
    }
    if (++manual_diag_divider >= 5U) {
        manual_diag_divider=0U;
        SP_ManualDriveTelemetry_t diag={0};
        uint32_t generation;
        do {
            generation=manual_drive_generation;
            __DMB();
            diag.drive=manual_drive_snapshot[generation & 1U];
            __DMB();
        } while (generation!=manual_drive_generation);
        if (diag.drive.left_switch == 2U) {
            diag.head[0]='R';diag.head[1]='D';
            diag.sequence=sequence;
            diag.sample_time_us=(uint32_t)DWT_GetTimeline_us();
            diag.crc16=SPGetCRC16((uint8_t *)&diag,sizeof(diag)-2U);
            memcpy((uint8_t *)packet+wire_size,&diag,sizeof(diag));
            wire_size+=sizeof(diag);
        }
    }
#endif
    if (USBTransmit((uint8_t *)packet, wire_size) == 0U)
    {
        dbg_sp_tx_ok_count++;
        if(nav_generation){last_nav_generation=nav_generation;nav_sequence++;}
        next ^= 1U;
    }
    else
        dbg_sp_tx_busy_count++;
}

/* ============================ 接收(VisionToGimbal) ============================ */
// USB RX runs in interrupt context while RobotCMDTask consumes commands at
// 200 Hz. Publish only a completely copied frame.
static SP_VisionToGimbal_t sp_rx[2];
static volatile uint8_t sp_rx_active = 0;
static volatile uint8_t sp_rx_valid = 0;
static DaemonInstance *sp_daemon;      // 视觉离线检测
static uint8_t *sp_usb_rx_buff_src;    // USB 接收缓冲指针(USBInit 返回)

static uint8_t sp_rx_buff[sizeof(SP_VisionToGimbal_t)]; // 帧拼装缓冲
static uint16_t sp_rx_idx = 0;                          // 已拼装字节数
static uint8_t nav_rx_buff[15];
static uint8_t nav_rx_idx;
static volatile uint32_t nav_rx_generation;
static volatile uint32_t nav_rx_tick_ms;
static float nav_rx_values[3];
volatile uint32_t dbg_nav_rx_valid_count;
volatile uint32_t dbg_nav_rx_crc_error_count;

/* USB 中断上下文调用: 逐字节找 'S','P' 帧头, 凑满整帧后校验 */
static void SPParseVision(uint16_t recv_len)
{
    uint8_t *src = sp_usb_rx_buff_src;
    uint16_t i, j;
    dbg_sp_rx_byte_count += recv_len;
    for (i = 0; i < recv_len; i++)
    {
        uint8_t b = src[i];
        /* A5 navigation and SP aim share one VCP receiver. A complete A5
         * packet is consumed before SP header scanning, so payload bytes
         * cannot masquerade as a partial vision frame. */
        if (nav_rx_idx != 0U || (sp_rx_idx == 0U && b == 0xA5U))
        {
            nav_rx_buff[nav_rx_idx++] = b;
            if (nav_rx_idx == sizeof(nav_rx_buff))
            {
                uint16_t sum = 0U;
                float values[3];
                for (j = 0; j < 13U; ++j) sum = (uint16_t)(sum + nav_rx_buff[j]);
                nav_rx_idx = 0U;
                memcpy(values, nav_rx_buff + 1, sizeof(values));
                if (sum == (uint16_t)(nav_rx_buff[13] | (nav_rx_buff[14] << 8)) &&
                    isfinite(values[0]) && isfinite(values[1]) && isfinite(values[2]))
                {
                    memcpy(nav_rx_values, values, sizeof(values));
                    nav_rx_tick_ms = HAL_GetTick();
                    __DMB();
                    ++nav_rx_generation;
                    ++dbg_nav_rx_valid_count;
                }
                else ++dbg_nav_rx_crc_error_count;
            }
            continue;
        }
        if (sp_rx_idx < 2)
        {
            /* 找帧头 */
            if (sp_rx_idx == 0)
            {
                if (b == 'S') sp_rx_buff[0] = b, sp_rx_idx = 1;
            }
            else /* sp_rx_idx == 1 */
            {
                if (b == 'P') sp_rx_buff[1] = b, sp_rx_idx = 2;
                else if (b == 'S')
                {
                    sp_rx_buff[0] = b;
                    sp_rx_idx = 1;
                    dbg_sp_rx_resync_count++;
                }
                else
                {
                    sp_rx_idx = 0;
                    dbg_sp_rx_resync_count++;
                }
            }
        }
        else
        {
            sp_rx_buff[sp_rx_idx++] = b;
            if (sp_rx_idx == sizeof(sp_rx_buff))
            {
                sp_rx_idx = 0;
                if (SPCheckCRC16(sp_rx_buff, sizeof(sp_rx_buff)))
                {
                    SP_VisionToGimbal_t candidate;
                    memcpy(&candidate,sp_rx_buff,sizeof(candidate));
                    /* Production command modes are 0=disabled, 1=control,
                     * 2=single-shot request and 3=continuous-fire level.
                     * Rejecting mode 3 here made every refreshed continuous
                     * command disappear before VisionAimSet could consume it. */
                    const uint8_t production_mode = candidate.mode <= 3U;
                    /* 122/123 carry the optional pitch load-map table; the
                     * older primary/feedforward/low-speed groups use
                     * 124..126.  Keep all five bench modes behind the same
                     * finite-value validation and outside production modes. */
                    const uint8_t pitch_tuning_mode = candidate.mode >= 122U && candidate.mode <= 126U;
                    if((!production_mode && !pitch_tuning_mode) || (candidate.mode!=0 && (!isfinite(candidate.yaw) || !isfinite(candidate.yaw_vel) ||
                       !isfinite(candidate.yaw_acc) || !isfinite(candidate.pitch) ||
                       !isfinite(candidate.pitch_vel) || !isfinite(candidate.pitch_acc)))) {
                        dbg_sp_rx_value_error_count++;
                        continue;
                    }
                    /* 先写非活动缓冲，完整复制后再发布索引。 */
                    uint8_t next = (uint8_t)(sp_rx_active ^ 1U);
                    for (j = 0; j < sizeof(SP_VisionToGimbal_t); j++)
                        ((uint8_t *)&sp_rx[next])[j] = sp_rx_buff[j];
                    sp_rx_active = next;
                    sp_rx_valid = 1;
                    dbg_sp_rx_valid_count++;
                    dbg_sp_rx_last_valid_tick_ms = HAL_GetTick();
                    dbg_sp_rx_last_valid_time_us = DWT_GetTimeline_us();
                    const uint32_t trace_index=dbg_sp_command_rx_trace_write&
                        (SP_COMMAND_RX_TRACE_CAPACITY-1U);
                    dbg_sp_command_rx_trace[trace_index]=(SP_CommandRxTrace_t){
                        (uint32_t)dbg_sp_rx_last_valid_time_us,
                        dbg_sp_rx_valid_count,candidate.crc16,candidate.mode,0U};
                    __DMB();
                    dbg_sp_command_rx_trace_write++;
                    DaemonReload(sp_daemon);
                }
                else
                    dbg_sp_rx_crc_error_count++;
            }
        }
    }
}

uint8_t SPProtocolNavigationSnapshot(float *vx_m_s, float *vy_m_s,
                                     float *wz_rad_s, uint32_t *age_ms)
{
    uint32_t before, after, tick;
    float values[3];
    do {
        before = nav_rx_generation;
        __DMB();
        memcpy(values, nav_rx_values, sizeof(values));
        tick = nav_rx_tick_ms;
        __DMB();
        after = nav_rx_generation;
    } while (before != after);
    if (after == 0U) return 0U;
    *vx_m_s = values[0]; *vy_m_s = values[1]; *wz_rad_s = values[2];
    *age_ms = HAL_GetTick() - tick;
    return 1U;
}

const SP_VisionToGimbal_t *SPProtocolGetRecv(void)
{
    return sp_rx_valid ? &sp_rx[sp_rx_active] : NULL;
}

/* 视觉在线状态查询: 距上次有效帧 50ms 内(sp_daemon reload_count=5, DaemonTask 10ms 递减)视为在线,
 * 供消费口(VisionAimSet)在视觉掉线后停止按旧帧增量累加.
 * Init 前 sp_daemon 为空指针时保守按"离线"处理, 避免异常时序下消费旧增量导致云台漂移. */
uint8_t SPProtocolIsOnline(void)
{
    return (sp_daemon != NULL) && DaemonIsOnline(sp_daemon);
}

uint32_t SPProtocolGetRxValidCount(void) { return dbg_sp_rx_valid_count; }

uint32_t SPProtocolGetRxAgeMs(void)
{
    if (sp_rx_valid == 0U)
        return UINT32_MAX;
    return HAL_GetTick() - dbg_sp_rx_last_valid_tick_ms;
}

uint64_t SPProtocolGetRxTimeUs(void)
{
    return dbg_sp_rx_last_valid_time_us;
}

void SPProtocolInit(void)
{
    USB_Init_Config_s conf = {.rx_cbk = SPParseVision};
    sp_usb_rx_buff_src = USBInit(conf); // 获取接收缓冲指针(USBInit 返回 UserRxBufferFS)

    Daemon_Init_Config_s daemon_conf = {
        .callback = NULL,      // USB 接收为硬件自动连续, 无需离线重启
        .owner_id = NULL,
        .reload_count = 20,    // 200ms无有效帧才离线；短丢帧由消费口限时外推
    };
    sp_daemon = DaemonRegister(&daemon_conf);
    LOGINFO("[SP] SP protocol init success");
}

uint32_t SPProtocolSnapshot(SP_VisionToGimbal_t *out,uint64_t *time_us) {
    uint32_t generation;
    do {
        generation=dbg_sp_rx_valid_count;
        __DMB();
        *out=sp_rx[sp_rx_active];
        *time_us=dbg_sp_rx_last_valid_time_us;
        __DMB();
    } while(generation!=dbg_sp_rx_valid_count);
    return generation;
}
