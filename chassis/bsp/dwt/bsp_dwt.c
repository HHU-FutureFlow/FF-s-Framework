/**
 ******************************************************************************
 * @file	bsp_dwt.c
 * @author  Wang Hongxi
 * @author modified by Neo with annotation
 * @version V1.1.0
 * @date    2022/3/8
 * @brief
 */

#include "bsp_dwt.h"
#include "cmsis_os.h"

static DWT_Time_t SysTime;
static uint32_t CPU_FREQ_Hz, CPU_FREQ_Hz_ms, CPU_FREQ_Hz_us;
static uint32_t CYCCNT_RountCount;
static uint32_t CYCCNT_LAST;
static uint64_t CYCCNT64;

/**
 * @brief 私有函数,用于检查DWT CYCCNT寄存器是否溢出,并更新CYCCNT_RountCount
 * @attention 此函数假设两次调用之间的时间间隔不超过一次溢出
 *
 * @todo 更好的方案是为dwt的时间更新单独设置一个任务?
 *       不过,使用dwt的初衷是定时不被中断/任务等因素影响,因此该实现仍然有其存在的意义
 *
 */
static uint64_t DWT_CNT_Update(void)
{
    /* One atomic snapshot for task/ISR callers. No division or logging while
     * masked; a byte lock cannot protect an ISR preempting its owner. */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = DWT->CYCCNT;
    if (now < CYCCNT_LAST)
        ++CYCCNT_RountCount;
    CYCCNT_LAST = now;
    const uint32_t rounds = CYCCNT_RountCount;
    __set_PRIMASK(mask);
    return ((uint64_t)rounds << 32) | now;
}

void DWT_Init(uint32_t CPU_Freq_mHz)
{
    /* 使能DWT外设 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* DWT CYCCNT寄存器计数清0 */
    DWT->CYCCNT = (uint32_t)0u;

    /* 使能Cortex-M DWT CYCCNT寄存器 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    CPU_FREQ_Hz = CPU_Freq_mHz * 1000000;
    CPU_FREQ_Hz_ms = CPU_FREQ_Hz / 1000;
    CPU_FREQ_Hz_us = CPU_FREQ_Hz / 1000000;
    CYCCNT_RountCount = 0;
    CYCCNT_LAST = 0;

    DWT_CNT_Update();
}

float DWT_GetDeltaT(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    float dt = ((uint32_t)(cnt_now - *cnt_last)) / ((float)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    DWT_CNT_Update();

    return dt;
}

double DWT_GetDeltaT64(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    double dt = ((uint32_t)(cnt_now - *cnt_last)) / ((double)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    DWT_CNT_Update();

    return dt;
}

void DWT_SysTimeUpdate(void)
{
    const uint64_t cycles = DWT_CNT_Update();
    const uint64_t us = cycles / CPU_FREQ_Hz_us;
    CYCCNT64 = cycles;
    SysTime.s = us / 1000000U;
    SysTime.ms = (us / 1000U) % 1000U;
    SysTime.us = us % 1000U;
}

float DWT_GetTimeline_s(void)
{
    return (float)((double)DWT_CNT_Update() / CPU_FREQ_Hz);
}

float DWT_GetTimeline_ms(void)
{
    return (float)((double)DWT_CNT_Update() / CPU_FREQ_Hz_ms);
}

uint64_t DWT_GetTimeline_us(void)
{
    return DWT_CNT_Update() / CPU_FREQ_Hz_us;
}

void DWT_Delay(float Delay)
{
    uint32_t tickstart = DWT->CYCCNT;
    float wait = Delay;

    while ((DWT->CYCCNT - tickstart) < wait * (float)CPU_FREQ_Hz)
        ;
}
