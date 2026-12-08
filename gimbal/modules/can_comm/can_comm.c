#include "can_comm.h"
#include "memory.h"
#include "stdlib.h"
#include "crc8.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
volatile uint32_t dbg_yaw_rx_segments;
volatile uint32_t dbg_yaw_rx_complete;
volatile uint32_t dbg_yaw_rx_crc_fail;
volatile uint32_t dbg_yaw_rx_length_fail;
volatile uint32_t dbg_yaw_rx_tail_fail;
volatile uint32_t dbg_yaw_rx_unframed;
volatile uint32_t dbg_yaw_rx_header_while_partial;
volatile uint32_t dbg_yaw_rx_last_time_us;
volatile uint32_t dbg_aim_tx_latency_us[256];
volatile uint32_t dbg_aim_tx_latency_write,dbg_aim_tx_latency_count;
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "gimbal_link.h"
#include "gimbal_geometry_config.h"
static CANCommInstance *links[MX_CAN_COMM_COUNT];
static unsigned link_count;
volatile CAAimTrace dbg_aim_live, dbg_aim_first_gap;
volatile uint32_t dbg_aim_gap_valid;

void CANCommTraceProducer(uint32_t mode, uint32_t external_pva)
{
    dbg_aim_live.producer_calls++;
    dbg_aim_live.producer_us=(uint32_t)DWT_GetTimeline_us();
    dbg_aim_live.mode=mode;
    dbg_aim_live.external_pva=external_pva;
}

/* Offline bench diagnostics; do not alter transmit scheduling or payloads. */
volatile uint32_t dbg_yaw_tx_commands;
volatile uint32_t dbg_yaw_tx_segments_ok;
volatile uint32_t dbg_yaw_tx_segments_failed;
volatile uint32_t dbg_yaw_tx_last_start_ms;
volatile uint32_t dbg_yaw_tx_max_start_gap_ms;

/**
 * @brief 重置CAN comm的接收状态和buffer
 *
 * @param ins 需要重置的实例
 */
static void CANCommResetRx(CANCommInstance *ins)
{
    // 当前已经收到的buffer清零
    memset(ins->raw_recvbuf, 0, ins->cur_recv_len);
    ins->recv_state = 0;   // 接收状态重置
    ins->cur_recv_len = 0; // 当前已经收到的长度重置
}

/**
 * @brief cancomm的接收回调函数
 *
 * @param _instance
 */
static void CANCommRxCallback(CANInstance *instance)
{
    CANCommInstance *comm=(CANCommInstance *)instance->id;
    const uint32_t now=(uint32_t)DWT_GetTimeline_us();
    const uint8_t first=instance->rx_len==CAN_COMM_FIRST_FRAGMENT_BYTES &&
        instance->rx_buff[0]==CAN_COMM_HEADER && instance->rx_buff[1]==comm->recv_data_len;
    const uint8_t diag=instance->rx_id==GIMBAL_AIM_ID;
    if(diag)dbg_yaw_rx_segments++;
    if(first) {
        CANCommResetRx(comm);
        comm->assembly_first_us=now;
    } else if(!comm->cur_recv_len ||
              (uint32_t)(now-comm->last_fragment_us)>=GIMBAL_LINK_PERIOD_US) {
        CANCommResetRx(comm);
        return;
    }
    const unsigned remaining=comm->recv_buf_len-comm->cur_recv_len;
    const unsigned expected=first?CAN_COMM_FIRST_FRAGMENT_BYTES:(remaining>8?8:remaining);
    if(instance->rx_len!=expected) { CANCommResetRx(comm); return; }
    memcpy(comm->raw_recvbuf+comm->cur_recv_len,instance->rx_buff,instance->rx_len);
    comm->cur_recv_len+=instance->rx_len;
    comm->last_fragment_us=now;
    if(comm->cur_recv_len!=comm->recv_buf_len)return;
    if(comm->raw_recvbuf[comm->recv_buf_len-1]==CAN_COMM_TAIL &&
       comm->raw_recvbuf[comm->recv_buf_len-2]==crc_8(comm->raw_recvbuf+2,comm->recv_data_len)) {
        memcpy(comm->unpacked_recv_data,comm->raw_recvbuf+2,comm->recv_data_len);
        comm->rx_first_us=comm->assembly_first_us;
        comm->last_valid_rx_us=now;
        __DMB();
        comm->rx_generation++;
        comm->has_valid_rx=comm->update_flag=1;
        if(diag) {dbg_yaw_rx_complete++;dbg_yaw_rx_last_time_us=now;}
    } else if(diag)dbg_yaw_rx_crc_fail++;
    CANCommResetRx(comm);
}

CANCommInstance *CANCommInit(CANComm_Init_Config_s *comm_config)
{
    CANCommInstance *ins = (CANCommInstance *)malloc(sizeof(CANCommInstance));
    memset(ins, 0, sizeof(CANCommInstance));
    ins->valid_timeout_us = GIMBAL_COMMAND_TIMEOUT_US;

    /* Registered schemas: aim31, pose20, drive21, loader9 envelope bytes.
     * Their continuation tails are 8/5/6/2, never the first DLC 7. */
    ins->recv_data_len = comm_config->recv_data_len;
    ins->recv_buf_len = comm_config->recv_data_len + CAN_COMM_OFFSET_BYTES; // head + datalen + crc8 + tail
    ins->send_data_len = comm_config->send_data_len;
    ins->send_buf_len = comm_config->send_data_len + CAN_COMM_OFFSET_BYTES;
    ins->raw_sendbuf[0] = CAN_COMM_HEADER;            // head,直接设置避免每次发送都要重新赋值,下面的tail同理
    ins->raw_sendbuf[1] = comm_config->send_data_len; // datalen
    ins->raw_sendbuf[comm_config->send_data_len + CAN_COMM_OFFSET_BYTES - 1] = CAN_COMM_TAIL;
    // can instance的设置
    comm_config->can_config.id = ins; // CANComm的实例指针作为CANInstance的id,回调函数中会用到
    comm_config->can_config.can_module_callback = CANCommRxCallback;
    ins->can_ins = CANRegister(&comm_config->can_config);

    links[link_count++] = ins;
    if(ins->can_ins->tx_id==GIMBAL_AIM_ID || ins->can_ins->tx_id==GIMBAL_POSE_ID) {
        /* Local ordering only: schedule the gimbal reference/pose before drive/loader. */
        links[link_count-1]=links[0];links[0]=ins;
    }
    return ins;
}

void CANCommSendStamped(CANCommInstance *ins, const void *data,
                        uint32_t sample_us, uint8_t age_offset)
{
    /* Task-to-task publication: scheduler lock only; CAN RX/motor IRQs keep running. */
    vTaskSuspendAll();
    memcpy(ins->pending_data, data, ins->send_data_len);
    ins->pending_sample_us = sample_us;
    ins->pending_publish_us=(uint32_t)DWT_GetTimeline_us();
    ins->age_offset = age_offset;
    ins->pending = 1U;
    if(ins->can_ins->tx_id==GIMBAL_AIM_ID) {
        if(!dbg_aim_live.published)dbg_aim_live.first_publish_us=(uint32_t)DWT_GetTimeline_us();
        dbg_aim_live.published++;
        dbg_aim_live.published_us=(uint32_t)DWT_GetTimeline_us();
    }
    xTaskResumeAll();
}

void CANCommSend(CANCommInstance *ins, uint8_t *data)
{
    CANCommSendStamped(ins, data, (uint32_t)DWT_GetTimeline_us(), 255U);
}

void CANCommService(void)
{
    const uint32_t now = (uint32_t)DWT_GetTimeline_us();
    for (unsigned n = 0; n < link_count; ++n) {
        CANCommInstance *ins = links[n];
        const uint8_t trace=ins->can_ins->tx_id==GIMBAL_AIM_ID;
        const uint32_t tx_generation=ins->can_ins->tx_generation;
        if(trace && tx_generation!=ins->tx_seen_generation) {
            ins->tx_seen_generation=tx_generation;
            const uint8_t length=ins->can_ins->tx_completed_len;
            if(length && ins->can_ins->tx_completed_data[length-1]==CAN_COMM_TAIL) {
                const uint32_t latency=ins->can_ins->tx_complete_us-ins->active_publish_us;
                dbg_aim_tx_latency_us[dbg_aim_tx_latency_write++&255U]=latency;
                if(dbg_aim_tx_latency_count<256U)dbg_aim_tx_latency_count++;
            }
        }
        if(trace) {
            dbg_aim_live.service_calls++;
            dbg_aim_live.service_us=now;
            dbg_aim_live.sample_us=ins->pending_sample_us;
            dbg_aim_live.pending=ins->pending;
            dbg_aim_live.tx_offset=ins->tx_offset;
            dbg_aim_live.tx_active=ins->tx_active;
            dbg_aim_live.esr=ins->can_ins->can_handle->Instance->ESR;
            dbg_aim_live.tsr=ins->can_ins->can_handle->Instance->TSR;
            /* Freeze first >100ms gap while the generated command is enabled.
             * The live counters continue; fault evidence survives recovery. */
            const uint32_t last=dbg_aim_live.completed?dbg_aim_live.completed_us:dbg_aim_live.first_publish_us;
            if(!dbg_aim_gap_valid && dbg_aim_live.mode && dbg_aim_live.published &&
               (uint32_t)(now-last)>100000U) {
                dbg_aim_first_gap=dbg_aim_live;
                __DMB();
                dbg_aim_gap_valid=1;
            }
        }
        /* An interrupted envelope is never continued after its publication period.
         * The new header/CRC resynchronizes the receiver, including after bus-off. */
        if (ins->tx_active && (uint32_t)(now-ins->tx_started_us) >= GIMBAL_LINK_PERIOD_US) {
            ins->tx_active = 0U;
            if(trace)dbg_aim_live.interrupted_envelopes++;
        }
        /* Nothing has entered a mailbox yet: replace with the latest sample,
         * rather than making recovery send a packet that waited behind congestion. */
        if(ins->tx_active && !ins->tx_offset && ins->pending) ins->tx_active=0;
        /* AIM already has a source-driven publisher. A second 20 ms admission
         * clock delays an on-time SP command by almost another full segment. */
        if (!ins->tx_active && ins->pending &&
            (trace || !ins->tx_started || (uint32_t)(now-ins->last_tx_us) >= GIMBAL_LINK_PERIOD_US)) {
            const uint32_t age = now-ins->pending_sample_us;
            /* Wire age has a finite range. Never silently wrap an old PVA into new data. */
            if (ins->age_offset != 255U && age > UINT16_MAX) {
                if(trace)dbg_aim_live.stale_drops++;
                ins->pending = 0U;
                continue;
            }
            memcpy(ins->raw_sendbuf+2, ins->pending_data, ins->send_data_len);
            if (ins->age_offset != 255U) {
                const uint16_t age_us = (uint16_t)age;
                memcpy(ins->raw_sendbuf+2+ins->age_offset, &age_us, sizeof(age_us));
            }
            ins->raw_sendbuf[2+ins->send_data_len] = crc_8(ins->raw_sendbuf+2, ins->send_data_len);
            ins->active_sample_us = ins->pending_sample_us;
            ins->active_publish_us=ins->pending_publish_us;
            ins->active_age_offset = ins->age_offset;
            ins->pending = 0U;
            ins->tx_offset = 0U;
            ins->tx_active = 1U;
            ins->tx_started_us = now;
            if(trace)dbg_aim_live.started++;
        }
        if(ins->tx_active && !ins->tx_offset && ins->active_age_offset!=255U) {
            const uint32_t age=now-ins->active_sample_us;
            if(age>UINT16_MAX) {
                if(trace)dbg_aim_live.stale_drops++;
                ins->tx_active=0; continue;
            }
            const uint16_t age_us=(uint16_t)age;
            memcpy(ins->raw_sendbuf+2+ins->active_age_offset,&age_us,sizeof(age_us));
            ins->raw_sendbuf[2+ins->send_data_len]=crc_8(ins->raw_sendbuf+2,ins->send_data_len);
        }
        while (ins->tx_active) {
            const uint8_t left = ins->send_buf_len-ins->tx_offset;
            const uint8_t count = !ins->tx_offset ? CAN_COMM_FIRST_FRAGMENT_BYTES : (left > 8U ? 8U : left);
            CANSetDLC(ins->can_ins, count);
            memcpy(ins->can_ins->tx_buff, ins->raw_sendbuf+ins->tx_offset, count);
            if (!CANTransmit(ins->can_ins, 0.0f)) {
                if(trace)dbg_aim_live.busy_returns++;
                break;
            }
            if(trace)dbg_aim_live.fragments_accepted++;
            if (!ins->tx_offset) {
                ins->last_tx_us = now;
                ins->tx_started = 1U;
            }
            ins->tx_offset += count;
            if (ins->tx_offset == ins->send_buf_len) {
                ins->tx_active = 0U;
                if(trace) {
                    dbg_aim_live.completed++;
                    dbg_aim_live.completed_us=now;
                }
            }
        }
    }
}

uint32_t CANCommSnapshot(CANCommInstance *ins, void *data,
                         uint32_t *first_us, uint32_t *complete_us)
{
    uint32_t generation;
    do {
        generation=ins->rx_generation;
        __DMB();
        memcpy(data,ins->unpacked_recv_data,ins->recv_data_len);
        *first_us=ins->rx_first_us;
        *complete_us=ins->last_valid_rx_us;
        __DMB();
    } while (generation != ins->rx_generation);
    return generation;
}

void *CANCommGet(CANCommInstance *instance)
{
    instance->update_flag = 0; // 读取后将更新flag置为0
    return instance->unpacked_recv_data;
}

uint8_t CANCommIsOnline(CANCommInstance *instance)
{
    if (!instance->has_valid_rx)
        return 0U;
    const uint32_t received = instance->last_valid_rx_us;
    return (uint32_t)((uint32_t)DWT_GetTimeline_us() - received) < instance->valid_timeout_us;
}
