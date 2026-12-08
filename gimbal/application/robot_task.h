/* 注意该文件应只用于任务初始化,只能被robot.c包含*/
#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include "robot.h"
#include "usb_device.h"
#include "shoot.h"
#include "ins_task.h"
#include "motor_task.h"
#include "referee_task.h"
#include "sp_protocol.h"
#include "daemon.h"
#include "HT04.h"
#include "buzzer.h"

#include "bsp_log.h"

osThreadId insTaskHandle;
osThreadId robotTaskHandle;
osThreadId motorTaskHandle;
osThreadId daemonTaskHandle;
osThreadId uiTaskHandle;

volatile uint32_t dbg_motor_task_entries = 0;
volatile uint32_t dbg_motor_task_returns = 0;

void StartINSTASK(void const *argument);
void StartMOTORTASK(void const *argument);
void StartDAEMONTASK(void const *argument);
void StartROBOTTASK(void const *argument);
void StartUITASK(void const *argument);

/**
 * @brief 初始化机器人任务,所有持续运行的任务都在这里初始化
 *
 */
void OSTaskInit()
{
    osThreadDef(instask, StartINSTASK, osPriorityAboveNormal, 0, 1024);
    insTaskHandle = osThreadCreate(osThread(instask), NULL); // 由于是阻塞读取传感器,为姿态解算设置较高优先级,确保以1khz的频率执行
    // // 后续修改为读取传感器数据准备好的中断处理,

    osThreadDef(motortask, StartMOTORTASK, osPriorityAboveNormal, 0, 1024);
    motorTaskHandle = osThreadCreate(osThread(motortask), NULL);

    /* Full USB/PCD reinitialization may run here after an enumeration fault. */
    osThreadDef(daemontask, StartDAEMONTASK, osPriorityNormal, 0, 512);
    daemonTaskHandle = osThreadCreate(osThread(daemontask), NULL);

    osThreadDef(robottask, StartROBOTTASK, osPriorityNormal, 0, 1024);
    robotTaskHandle = osThreadCreate(osThread(robottask), NULL);

    osThreadDef(uitask, StartUITASK, osPriorityNormal, 0, 512);
    uiTaskHandle = osThreadCreate(osThread(uitask), NULL);

    HTMotorControlInit(); // 没有注册HT电机则不会执行
}

__attribute__((noreturn)) void StartINSTASK(void const *argument)
{
    TickType_t next_wake = xTaskGetTickCount();
    static float ins_start;
    static float ins_dt;
    INS_Init(); // 确保BMI088被正确初始化.
    SPProtocolInit(); // 改动清单D: INS初始化完成后注册 SP 协议(USB VCP 由本模块独占)
    LOGINFO("[freeRTOS] INS Task Start");
    next_wake = xTaskGetTickCount();
    for (;;)
    {
        // 1kHz
        ins_start = DWT_GetTimeline_ms();
        INS_Task();
        ins_dt = DWT_GetTimeline_ms() - ins_start;
        (void)ins_dt; /* Readable timing remains available without hot-loop logging. */
        vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(1));
    }
}

/* Scalar RAM diagnostics only; never format/log in the 1 kHz loop. */
volatile uint32_t dbg_motor_period_us;
volatile uint32_t dbg_motor_max_period_us;
volatile uint32_t dbg_motor_max_execution_us;
volatile uint32_t dbg_motor_deadline_misses;

__attribute__((noreturn)) void StartMOTORTASK(void const *argument)
{
    TickType_t next_wake = xTaskGetTickCount();
    uint32_t previous = 0U;
    for (;;)
    {
        const uint32_t now = (uint32_t)DWT_GetTimeline_us();
        if (previous != 0U) {
            dbg_motor_period_us = now - previous;
            if (dbg_motor_period_us > dbg_motor_max_period_us)
                dbg_motor_max_period_us = dbg_motor_period_us;
            if (dbg_motor_period_us > 1500U)
                dbg_motor_deadline_misses++;
        }
        previous = now;
        dbg_motor_task_entries++;
        MotorControlTask();
        ShootFastTraceTask();
        dbg_motor_task_returns++;
        const uint32_t execution = (uint32_t)DWT_GetTimeline_us() - now;
        if (execution > dbg_motor_max_execution_us)
            dbg_motor_max_execution_us = execution;
        vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(1));
    }
}

__attribute__((noreturn)) void StartDAEMONTASK(void const *argument)
{
    static float daemon_dt;
    static float daemon_start;
    BuzzerInit();
    LOGINFO("[freeRTOS] Daemon Task Start");
    for (;;)
    {
        // 100Hz
        daemon_start = DWT_GetTimeline_ms();
        DaemonTask();
        BuzzerTask();
        /* USB peripheral reinitialization is deliberately outside the 1 kHz
         * motor loop. The service checks at 100 ms intervals. */
        USB_DEVICE_RecoveryService100ms();
        daemon_dt = DWT_GetTimeline_ms() - daemon_start;
        if (daemon_dt > 10)
            LOGERROR("[freeRTOS] Daemon Task is being DELAY! dt = [%f]", &daemon_dt);
        osDelay(10);
    }
}

__attribute__((noreturn)) void StartROBOTTASK(void const *argument)
{
    static float robot_dt;
    static float robot_start;
    TickType_t next_wake = xTaskGetTickCount();
    LOGINFO("[freeRTOS] ROBOT core Task Start");
    // 200Hz-500Hz,若有额外的控制任务如平衡步兵可能需要提升至1kHz
    for (;;)
    {
        robot_start = DWT_GetTimeline_ms();
        RobotTask();
        robot_dt = DWT_GetTimeline_ms() - robot_start;
        if (robot_dt > 5)
            LOGERROR("[freeRTOS] ROBOT core Task is being DELAY! dt = [%f]", &robot_dt);
        vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(5));
    }
}

__attribute__((noreturn)) void StartUITASK(void const *argument)
{
    LOGINFO("[freeRTOS] UI Task Start");
    MyUIInit();
    LOGINFO("[freeRTOS] UI Init Done, communication with ref has established");
    for (;;)
    {
        // 每给裁判系统发送一包数据会挂起一次,详见UITask函数的refereeSend()
        UITask();
        osDelay(1); // 即使没有任何UI需要刷新,也挂起一次,防止卡在UITask中无法切换
    }
}
