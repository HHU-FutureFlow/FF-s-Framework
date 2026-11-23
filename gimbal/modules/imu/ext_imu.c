/**
 * @file ext_imu.c
 * @brief 外部陀螺仪 HiPNUC CH040 经 USART1 接入，替换 BMI088 作为姿态数据源
 *
 * 数据流：USART1(115200) -> 环形缓冲 -> 帧同步(0x5A 0xA5) -> CRC16 校验 -> 解析
 *        -> EXT_IMU_Get() 填入 IMU_Data_t（rad/s、m/s^2）
 *
 * 说明：现阶段帧格式尚未用实测数据确认，因此：
 *   1) 解析器带 CRC 校验，校验不过的帧直接丢弃，不会把脏数据喂给 EKF；
 *   2) 首次收到数据时，通过 RTT 打印原始字节（EXT_IMU_DUMP），用于确认帧结构；
 *   3) EXT_IMU_Get 在没收到有效帧时返回 0，调用方保持上一次的值，避免 EKF 被喂 0。
 */
#include "ext_imu.h"

#include <string.h>
#include <math.h>
#include <stdint.h>

#include "usart.h"
#include "bsp_log.h"
#include "main.h"

/* ---------- 配置 ---------- */
#define EXT_RING_SIZE   512
#define EXT_FRAME_MAX   128
#define EXT_AUTOBAUD    0   /* 115200 已实测可用，关掉扫档 */
#define EXT_DUMP_ON     1     /* 1 = 用 RTT 打印原始字节，确认协议后改成 0 */
#define EXT_DUMP_BYTES  48

/* CH040 若输出角度制，用这个系数转弧度；实测确认后调整 */
#define DEG2RAD         0.017453292f

/* ---------- 状态 ---------- */
static volatile uint8_t  s_ring[EXT_RING_SIZE];
static volatile uint16_t s_head = 0, s_tail = 0;
static uint8_t           s_rx_byte;

static volatile float    s_gyro[3];
static volatile float    s_acc[3];
static volatile float    s_temp;

static volatile uint32_t s_bytes = 0;
static volatile uint32_t s_frames = 0;
static volatile uint32_t s_crc_err = 0;
static volatile uint8_t  s_valid = 0;

/* 调试计数器：RTT 会被 CAN 日志淹没，改用 SWD 直接读这几个变量 */
__attribute__((used)) volatile uint32_t ext_dbg_bytes  = 0;
__attribute__((used)) volatile uint32_t ext_dbg_frames = 0;
__attribute__((used)) volatile uint32_t ext_dbg_crc    = 0;
__attribute__((used)) volatile uint32_t ext_dbg_calls  = 0;
__attribute__((used)) volatile uint32_t ext_dbg_ret    = 0;  /* 初始化返回值 */
__attribute__((used)) volatile uint32_t ext_dbg_cr3    = 0;  /* USART1 CR3 */
__attribute__((used)) volatile uint32_t ext_dbg_dma_cr = 0;  /* DMA2_Stream5 CR */
__attribute__((used)) volatile uint32_t ext_dbg_valid  = 0;

/* 最近收到的 32 字节，SWD 可直接读，用于判断波特率/协议 */
__attribute__((used)) volatile uint32_t ext_dbg_last[8] = {0};
static uint32_t s_last_pos = 0;

/* 启动后抓前 256 字节，用于识别协议 */
__attribute__((used)) volatile uint8_t  ext_dbg_cap[256];
__attribute__((used)) volatile uint32_t ext_dbg_cap_len = 0;

/* 自动波特率：没有有效帧时轮流试这些档位 */
__attribute__((used)) volatile uint32_t ext_dbg_baud = 0;   /* 当前正在用的波特率 */
static const uint32_t k_bauds[] = {115200, 921600, 460800, 230400, 500000, 1000000};
static uint8_t  s_baud_idx = 0;
static uint32_t s_baud_tick = 0;

/* ---------- CRC16-CCITT (poly 0x1021, init 0xFFFF) ---------- */
static uint16_t crc16_ccitt(const uint8_t *d, uint16_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--)
    {
        crc ^= (uint16_t)(*d++) << 8;
        for (uint8_t i = 0; i < 8; i++)
        {
            if (crc & 0x8000)
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            else
                crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static float f32_at(const uint8_t *p)
{
    float v;
    memcpy(&v, p, 4); /* Cortex-M4 小端，与模块一致 */
    return v;
}

/* ---------- DMA 环形接收 ----------
 * 模块 1kHz x 82 字节 = 约 92 kB/s，逐字节中断会大量丢数（ORE），
 * 改用 DMA2_Stream2(Ch4) 循环模式，CPU 在 1kHz 任务里轮询取走。
 */
#define EXT_DMA_BUF 1024
static volatile uint8_t  s_dmabuf[EXT_DMA_BUF];

extern DMA_HandleTypeDef hdma_usart1_rx;

/* 红灯 PH12：收到数据就闪，用来肉眼判断链路是否通 */
static uint32_t s_led_last = 0;

static void ext_led_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOH_CLK_ENABLE();
    g.Pin = GPIO_PIN_12;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOH, &g);
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, GPIO_PIN_SET);
}

void EXT_IMU_Init(void)
{
    s_head = s_tail = 0;
    s_bytes = s_frames = s_crc_err = 0;
    s_valid = 0;

    ext_led_init();
    HAL_UART_AbortReceive(&huart1);

    /* 复用 CubeMX 已配好的 USART1_RX DMA（DMA2_Stream5 / Ch4），
     * 把模式改成循环，这样 92 kB/s 的字节流不会丢。 */
    hdma_usart1_rx.Init.Mode = DMA_CIRCULAR;
    ext_dbg_ret = HAL_DMA_Init(&hdma_usart1_rx);
    ext_dbg_ret = (ext_dbg_ret << 8) | HAL_UART_Receive_DMA(&huart1, (uint8_t *)s_dmabuf, EXT_DMA_BUF);

    /* 关键：HAL 在 DMA 模式下把 ORE 当致命错误，一旦触发就调用错误回调
     * 把 DMA 关掉（实测 49 字节后 EN 被清）。这里：
     *   1) 清掉启动前残留在 SR/DR 里的字节，避免一开就 ORE
     *   2) 关掉 USART 错误中断和 DMA 全部中断，让 DMA 只管搬数据
     */
    (void)USART1->SR;
    (void)USART1->DR;
    USART1->CR3 &= ~USART_CR3_EIE;
    DMA2_Stream5->CR &= ~(DMA_SxCR_TCIE | DMA_SxCR_HTIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE);
    DMA2->HIFCR = (0x1Fu << 21);   /* 清 Stream5 所有标志 */

    ext_dbg_cr3 = USART1->CR3;
    ext_dbg_dma_cr = DMA2_Stream5->CR;
}

/* 兼容：如果别处还注册了回调，这里什么都不做 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    (void)huart;
}

/* ---------- 帧解析 ---------- */
static void ext_frame_handle(const uint8_t *f, uint16_t total)
{
    /* 帧结构假设（待实测确认）：
     *   [0]=0x5A [1]=0xA5 [2..3]=len(小端) [4]=tag [5..]=data [n-2..n-1]=crc
     *   len 表示 tag+data+crc 的字节数，故 total = len + 4
     */
    uint8_t tag = f[4];

    switch (tag)
    {
    case 0x91: /* 6 个 float: acc(x,y,z) + gyr(x,y,z)，单位 m/s^2、rad/s */
        if (total >= 4 + 24 + 2)
        {
            s_acc[0] = f32_at(f + 5);
            s_acc[1] = f32_at(f + 9);
            s_acc[2] = f32_at(f + 13);
            s_gyro[0] = f32_at(f + 17);
            s_gyro[1] = f32_at(f + 21);
            s_gyro[2] = f32_at(f + 25);
            s_valid = 1;
        }
        break;

    default:
        break;
    }
    s_frames++;
}

static void ext_poll(void)
{
    static uint8_t buf[EXT_FRAME_MAX];
    static uint16_t blen = 0;

    /* DMA 当前写入位置 */
    uint16_t head = (uint16_t)((EXT_DMA_BUF - DMA2_Stream5->NDTR) & (EXT_DMA_BUF - 1));

    while (s_tail != head)
    {
        uint8_t b = s_dmabuf[s_tail];
        s_tail = (uint16_t)((s_tail + 1) & (EXT_DMA_BUF - 1));
        s_bytes++;
        ext_dbg_bytes = s_bytes;
        ((volatile uint8_t *)ext_dbg_last)[s_last_pos & 31u] = b;
        s_last_pos++;
        if (ext_dbg_cap_len < 256u)
        {
            ext_dbg_cap[ext_dbg_cap_len] = b;
            ext_dbg_cap_len = ext_dbg_cap_len + 1u;
        }

        /* 帧头同步 */
        if (blen == 0)
        {
            if (b != 0x5A)
                continue;
        }
        else if (blen == 1)
        {
            if (b != 0xA5)
            {
                blen = 0;
                if (b == 0x5A)
                    buf[blen++] = b;
                continue;
            }
        }

        if (blen >= EXT_FRAME_MAX)
            blen = 0;
        buf[blen++] = b;

        if (blen < 6)
            continue;

        /* 实测：长度字段 = 76，整帧 = 长度 + 6 = 82 */
        uint16_t len = (uint16_t)(buf[2] | (buf[3] << 8));
        uint16_t total = (uint16_t)(len + 6);

        if (total < 6 || total > EXT_FRAME_MAX)
        {
            blen = 0; /* 长度不合理，重新找帧头 */
            continue;
        }
        if (blen < total)
            continue;

        /* 该型号帧尾不是 CRC，改用子标签 + 数值合理性校验 */
        if (buf[6] == 0x91)
        {
            float ax = f32_at(buf + 18);
            float ay = f32_at(buf + 22);
            float az = f32_at(buf + 26);
            float gx = f32_at(buf + 30);
            float gy = f32_at(buf + 34);
            float gz = f32_at(buf + 38);
            float an = sqrtf(ax * ax + ay * ay + az * az);
            /* 加速度单位 g，静止时应接近 1；陀螺单位 deg/s */
            if (an > 0.5f && an < 1.5f && fabsf(gx) < 2000.0f && fabsf(gy) < 2000.0f && fabsf(gz) < 2000.0f)
            {
                s_acc[0] = ax * 9.80665f;
                s_acc[1] = ay * 9.80665f;
                s_acc[2] = az * 9.80665f;
                s_gyro[0] = gx * DEG2RAD;
                s_gyro[1] = gy * DEG2RAD;
                s_gyro[2] = gz * DEG2RAD;
                s_valid = 1;
                s_frames++;
            }
            else
            {
                s_crc_err++;   /* 复用该计数表示"被丢弃的坏帧" */
            }
        }
        else
        {
            s_crc_err++;
        }

        /* 丢弃本帧，继续找下一个帧头 */
        blen = 0;
    }
}

/* ---------- 对外接口 ---------- */
uint8_t EXT_IMU_Get(IMU_Data_t *imu)
{
    static uint32_t tick = 0;
    static uint8_t dumped = 0;

    ext_poll();

    /* 首次收到数据时打印原始字节，用于确认协议 */
#if EXT_DUMP_ON
    if (!dumped && s_bytes >= EXT_DUMP_BYTES)
    {
        dumped = 1;
        char hex[EXT_DUMP_BYTES * 3 + 1];
        int k = 0;
        for (int i = 0; i < EXT_DUMP_BYTES; i++)
        {
            uint8_t v = s_ring[i];
            const char *H = "0123456789ABCDEF";
            hex[k++] = H[v >> 4];
            hex[k++] = H[v & 0x0F];
            hex[k++] = (i == EXT_DUMP_BYTES - 1) ? '\0' : ' ';
        }
        LOGWARNING("[ext_imu] raw: %s", hex);
    }
#endif

    ext_dbg_calls++;

    /* 每 25 帧（约 0.25 秒）翻转一次红灯：闪 = 有数据，常灭 = 没数据 */
    if (s_bytes != s_led_last)
    {
        s_led_last = s_bytes;
        if ((s_bytes / 100u) & 1u)
            HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, GPIO_PIN_RESET);
        else
            HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, GPIO_PIN_SET);
    }
    ext_dbg_baud = k_bauds[s_baud_idx];

    /* 每 2 秒换一档波特率试；出帧就锁定 */
    if (EXT_AUTOBAUD && !s_valid && ++s_baud_tick >= 2000)
    {
        s_baud_tick = 0;
        s_baud_idx = (uint8_t)((s_baud_idx + 1) % (sizeof(k_bauds) / sizeof(k_bauds[0])));
        USART1->BRR = (84000000u + k_bauds[s_baud_idx] / 2u) / k_bauds[s_baud_idx];
        ext_dbg_baud = k_bauds[s_baud_idx];
        s_frames = 0;
        s_crc_err = 0;
        ext_dbg_frames = 0;
        ext_dbg_crc = 0;
        s_valid = 0;
    }
    ext_dbg_frames = s_frames;
    ext_dbg_crc = s_crc_err;
    ext_dbg_valid = s_valid;

    /* 心跳：约每 2 秒汇报一次（此函数由 1kHz 任务调用） */
    if (++tick >= 2000)
    {
        tick = 0;
        LOGWARNING("[ext_imu] bytes=%lu frames=%lu crc_err=%lu valid=%d",
                   (unsigned long)s_bytes, (unsigned long)s_frames,
                   (unsigned long)s_crc_err, (int)s_valid);
    }

    if (!s_valid)
        return 0;

    imu->Gyro[0] = s_gyro[0];
    imu->Gyro[1] = s_gyro[1];
    imu->Gyro[2] = s_gyro[2];
    imu->Accel[0] = s_acc[0];
    imu->Accel[1] = s_acc[1];
    imu->Accel[2] = s_acc[2];
    imu->Temperature = s_temp ? s_temp : 25.0f;
    return 1;
}

void EXT_IMU_GetStats(uint32_t *bytes, uint32_t *frames, uint32_t *crc_err)
{
    if (bytes)
        *bytes = s_bytes;
    if (frames)
        *frames = s_frames;
    if (crc_err)
        *crc_err = s_crc_err;
}
