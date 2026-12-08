volatile unsigned int dbg_can_tx_mailbox_timeout;
volatile unsigned int dbg_can_tx_enqueue_failure;
volatile unsigned int dbg_can_ext_rx_count;
volatile unsigned int dbg_can_tx_latest_busy;
volatile unsigned int dbg_can_tx_expired_mailboxes;
/* Per-bus evidence; index 0 is CAN1, index 1 is CAN2. These counters do not
 * change scheduling, transmit policy, or wire traffic. */
volatile unsigned int dbg_can_tx_complete_by_bus[2];
volatile unsigned int dbg_can_rx_frames_by_bus[2];
volatile unsigned int dbg_can_tx_timeout_by_bus[2];
volatile unsigned int dbg_can_tx_busy_by_bus[2];
volatile unsigned int dbg_can_tx_expired_by_bus[2];
volatile unsigned int dbg_can_tx_enqueue_failure_by_bus[2];
volatile unsigned int dbg_can_max_tec_by_bus[2];
volatile unsigned int dbg_can_max_rec_by_bus[2];
volatile unsigned int dbg_can_last_lec_by_bus[2];
volatile unsigned int dbg_can_error_passive_edges_by_bus[2];
volatile unsigned int dbg_can_bus_off_edges_by_bus[2];
#include "bsp_can.h"
#include "main.h"
#include "memory.h"
#include "stdlib.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

static CANInstance *can_instance[CAN_MX_REGISTER_CNT] = {NULL};
static uint8_t idx;

static uint32_t mailbox_started_us[2][3];
static uint8_t mailbox_tracked[2][3];
/* Diagnostic only: immutable bytes accepted into each hardware mailbox.
 * No extra CAN frames, waits, formatted logs or debugger traffic. */
static CANInstance *mailbox_owner[2][3];
static uint8_t mailbox_payload[2][3][8];
static uint32_t mailbox_submit_us[2][3];
static uint8_t can_error_state[2];

static void CANObserveError(CAN_HandleTypeDef *hcan)
{
    const unsigned bus=hcan==&hcan1?0U:1U;
    const uint32_t esr=hcan->Instance->ESR;
    const uint32_t tec=(esr>>16)&255U,rec=(esr>>24)&255U;
    if(tec>dbg_can_max_tec_by_bus[bus])dbg_can_max_tec_by_bus[bus]=tec;
    if(rec>dbg_can_max_rec_by_bus[bus])dbg_can_max_rec_by_bus[bus]=rec;
    dbg_can_last_lec_by_bus[bus]=(esr>>4)&7U;
    const uint8_t state=(uint8_t)(esr&6U);
    if((state&2U)&&!(can_error_state[bus]&2U))++dbg_can_error_passive_edges_by_bus[bus];
    if((state&4U)&&!(can_error_state[bus]&4U))++dbg_can_bus_off_edges_by_bus[bus];
    can_error_state[bus]=state;
}

/* CAN2 motor TX has one task producer. This is the HAL enqueue register
 * sequence, with diagnostic ownership published BEFORE setting TXRQ.
 * A completed slot awaits its ordinary HAL IRQ before reuse; no IRQ masking,
 * waiting, extra CAN traffic or changes to the outgoing frame are required. */
static uint8_t CANEnqueueRecorded(CANInstance *p,uint32_t submitted)
{
    CAN_HandleTypeDef *hcan=p->can_handle;
    const HAL_CAN_StateTypeDef state=hcan->State;
    const uint32_t tsr=hcan->Instance->TSR;
    if(state!=HAL_CAN_STATE_READY && state!=HAL_CAN_STATE_LISTENING)return 0;
    if(!(tsr&(CAN_TSR_TME0|CAN_TSR_TME1|CAN_TSR_TME2)))return 0;
    const unsigned slot=(tsr&CAN_TSR_CODE)>>CAN_TSR_CODE_Pos;
    if(slot>2 || (tsr&(CAN_TSR_RQCP0<<(slot*8U))))return 0;
    const unsigned bus=hcan==&hcan1?0U:1U;
    p->tx_mailbox=1U<<slot;
    mailbox_submit_us[bus][slot]=submitted;
    memcpy(mailbox_payload[bus][slot],p->tx_buff,8);
    mailbox_started_us[bus][slot]=(uint32_t)DWT_GetTimeline_us();
    mailbox_tracked[bus][slot]=1;
    __DMB();
    mailbox_owner[bus][slot]=p;
    hcan->Instance->sTxMailBox[slot].TIR=p->txconf.IDE==CAN_ID_STD?
        (p->txconf.StdId<<CAN_TI0R_STID_Pos)|p->txconf.RTR:
        (p->txconf.ExtId<<CAN_TI0R_EXID_Pos)|p->txconf.IDE|p->txconf.RTR;
    hcan->Instance->sTxMailBox[slot].TDTR=p->txconf.DLC|
        (p->txconf.TransmitGlobalTime==ENABLE?CAN_TDT0R_TGT:0U);
    hcan->Instance->sTxMailBox[slot].TDLR=(uint32_t)p->tx_buff[0]|
        (uint32_t)p->tx_buff[1]<<8|(uint32_t)p->tx_buff[2]<<16|(uint32_t)p->tx_buff[3]<<24;
    hcan->Instance->sTxMailBox[slot].TDHR=(uint32_t)p->tx_buff[4]|
        (uint32_t)p->tx_buff[5]<<8|(uint32_t)p->tx_buff[6]<<16|(uint32_t)p->tx_buff[7]<<24;
    __DMB();
    hcan->Instance->sTxMailBox[slot].TIR|=CAN_TI0R_TXRQ;
    return 1;
}

/* bxCAN can remain error-passive on missing ACK without entering bus-off.
 * Bound hardware retries too: expiring only the software envelope is not
 * enough when all three mailboxes still contain old fragments. No waiting. */
static void CANExpireMailboxes(CAN_HandleTypeDef *hcan,uint32_t now)
{
    const unsigned bus=hcan==&hcan1?0U:1U;
    CANObserveError(hcan);
    uint32_t expired=0;
    for(unsigned i=0;i<3;i++) {
        if(!(hcan->Instance->sTxMailBox[i].TIR & CAN_TI0R_TXRQ)) {
            mailbox_tracked[bus][i]=0;
        } else if(!mailbox_tracked[bus][i]) {
            mailbox_tracked[bus][i]=1;
            mailbox_started_us[bus][i]=now;
        } else if((uint32_t)(now-mailbox_started_us[bus][i])>=20000U) {
            expired|=1U<<i;
            mailbox_tracked[bus][i]=0;
            dbg_can_tx_expired_mailboxes++;
            dbg_can_tx_expired_by_bus[bus]++;
        }
    }
    if(expired)HAL_CAN_AbortTxRequest(hcan,expired);
}



static uint32_t CANPackFilterWord(uint32_t id, uint32_t id_type, uint32_t rtr)
{
    if (id_type == CAN_ID_EXT)
        return (id << 3) | CAN_ID_EXT | rtr;
    return (id << 21) | CAN_ID_STD | rtr;
}

static void CANAddFilter(CANInstance *_instance)
{
    CAN_FilterTypeDef can_filter_conf = {0};
    static uint8_t can1_filter_idx = 0;
    static uint8_t can2_filter_idx = 14;

#if CAN_FILTER_DEBUG_OPEN
    can_filter_conf.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_conf.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_conf.FilterFIFOAssignment = CAN_RX_FIFO0;
    can_filter_conf.SlaveStartFilterBank = 14;
    can_filter_conf.FilterBank = (_instance->can_handle == &hcan1) ? can1_filter_idx++ : can2_filter_idx++;
    can_filter_conf.FilterActivation = CAN_FILTER_ENABLE;
    can_filter_conf.FilterIdHigh = 0x0000U;
    can_filter_conf.FilterIdLow = 0x0000U;
    can_filter_conf.FilterMaskIdHigh = 0x0000U;
    can_filter_conf.FilterMaskIdLow = 0x0000U;
#else
    can_filter_conf.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_conf.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_conf.FilterFIFOAssignment = (_instance->tx_id & 1) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;
    can_filter_conf.SlaveStartFilterBank = 14;
    can_filter_conf.FilterBank = (_instance->can_handle == &hcan1) ? can1_filter_idx++ : can2_filter_idx++;
    can_filter_conf.FilterActivation = CAN_FILTER_ENABLE;
   if (_instance->id_type == CAN_ID_STD)
    {
        can_filter_conf.FilterIdHigh = (uint16_t)((_instance->rx_id & 0x7FFU) << 5);
        can_filter_conf.FilterIdLow = 0x0000U;
        can_filter_conf.FilterMaskIdHigh = 0xFFE0U;
        can_filter_conf.FilterMaskIdLow = 0x0000U;
    }
    else
    {
        uint32_t filter_word = CANPackFilterWord(_instance->rx_id, _instance->id_type, CAN_RTR_DATA);
        can_filter_conf.FilterIdHigh = (uint16_t)((filter_word & 0xFFFF0000U) >> 16);
        can_filter_conf.FilterIdLow = (uint16_t)(filter_word & 0x0000FFFFU);
        can_filter_conf.FilterMaskIdHigh = 0xFFFFU;
        can_filter_conf.FilterMaskIdLow = 0xFFFEU;
    }
#endif
    HAL_CAN_ConfigFilter(_instance->can_handle, &can_filter_conf);
}

static void CANServiceInit(void)
{
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
    HAL_NVIC_SetPriority(CAN2_TX_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN2_TX_IRQn);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_TX_MAILBOX_EMPTY);
}

CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    CANInstance *instance;

    if (!idx)
    {
        CANServiceInit();
        LOGINFO("[bsp_can] CAN Service Init");
    }

    if (idx >= CAN_MX_REGISTER_CNT)
    {
        while (1)
            LOGERROR("[bsp_can] CAN instance exceeded MAX num, consider balance the load of CAN bus");
    }

    for (size_t i = 0; i < idx; i++)
    {
        if (can_instance[i]->rx_id == config->rx_id &&
            can_instance[i]->can_handle == config->can_handle &&
            can_instance[i]->id_type == config->id_type)
        {
            while (1)
                LOGERROR("[bsp_can] CAN id crash, tx [%d] or rx [%d] already registered", &config->tx_id, &config->rx_id);
        }
    }

    /* Do not trust the legacy newlib heap start alignment.  Instances live for
     * the process lifetime, so retaining only the aligned address is enough. */
    void *const allocation = malloc(sizeof(CANInstance) + 7U);
    if (allocation == NULL)
        return NULL;
    instance = (CANInstance *)(((uintptr_t)allocation + 7U) & ~(uintptr_t)7U);
    memset(instance, 0, sizeof(CANInstance));

    instance->can_handle = config->can_handle;
    instance->tx_id = config->tx_id;
    instance->rx_id = config->rx_id;
    instance->can_module_callback = config->can_module_callback;
    instance->id = config->id;
    instance->id_type = config->id_type;

    instance->txconf.IDE = config->id_type;
    instance->txconf.RTR = CAN_RTR_DATA;
    instance->txconf.DLC = 0x08;
    if (config->id_type == CAN_ID_EXT)
        instance->txconf.ExtId = config->tx_id;
    else
        instance->txconf.StdId = config->tx_id;

    CANAddFilter(instance);
    can_instance[idx++] = instance;
    return instance;
}

uint8_t CANTransmit(CANInstance *_instance, float timeout)
{
    static uint32_t busy_count;
    static volatile float wait_time __attribute__((unused));
    float dwt_start;

    if (_instance == NULL)
        return 0;
    CANExpireMailboxes(_instance->can_handle,(uint32_t)DWT_GetTimeline_us());

    /* Periodic motor commands replace themselves next tick: never block the
     * 1 kHz task waiting to enqueue an already ageing motor command. */
    if (timeout <= 0.0f && HAL_CAN_GetTxMailboxesFreeLevel(_instance->can_handle) == 0) {
        dbg_can_tx_latest_busy++;
        dbg_can_tx_busy_by_bus[_instance->can_handle==&hcan1?0U:1U]++;
        return 0;
    }

    dwt_start = DWT_GetTimeline_ms();
    while (HAL_CAN_GetTxMailboxesFreeLevel(_instance->can_handle) == 0)
    {
        if (DWT_GetTimeline_ms() - dwt_start > timeout)
        {
            dbg_can_tx_mailbox_timeout++;
            dbg_can_tx_timeout_by_bus[_instance->can_handle==&hcan1?0U:1U]++;
            busy_count++;
            return 0;
        }
    }

    wait_time = DWT_GetTimeline_ms() - dwt_start;
    const uint32_t submitted=(uint32_t)DWT_GetTimeline_us();
    if(_instance->can_handle==&hcan2) {
        const uint8_t accepted=CANEnqueueRecorded(_instance,submitted);
        if(!accepted){dbg_can_tx_enqueue_failure++;dbg_can_tx_enqueue_failure_by_bus[1]++;busy_count++;}
        return accepted;
    }
    if (HAL_CAN_AddTxMessage(_instance->can_handle, &_instance->txconf, _instance->tx_buff, &_instance->tx_mailbox))
    {
        dbg_can_tx_enqueue_failure++;
        dbg_can_tx_enqueue_failure_by_bus[_instance->can_handle==&hcan1?0U:1U]++;
        busy_count++;
        return 0;
    }
    const unsigned bus=_instance->can_handle==&hcan1?0U:1U;
    const uint32_t accepted=(uint32_t)DWT_GetTimeline_us();
    for(unsigned i=0;i<3;i++)if(_instance->tx_mailbox & (1U<<i)) {
        mailbox_started_us[bus][i]=accepted;
        mailbox_tracked[bus][i]=1;
        mailbox_submit_us[bus][i]=submitted;
        memcpy(mailbox_payload[bus][i],_instance->tx_buff,8);
        __DMB();
        mailbox_owner[bus][i]=_instance;
    }
    return 1;
}

/* Periodic motor output is a sampled latest value, not a queue.  If an ACK
 * fault leaves the previous sample in a hardware mailbox, discard that old
 * sample before publishing the next one.  CANComm fragments keep using
 * CANTransmit() and are therefore never replaced here. */
uint8_t CANTransmitLatest(CANInstance *instance)
{
    if(instance==NULL)return 0;
    CAN_HandleTypeDef *hcan=instance->can_handle;
    const unsigned bus=hcan==&hcan1?0U:1U;
    uint32_t pending=0;
    for(unsigned i=0;i<3;i++) {
        if(mailbox_owner[bus][i]==instance &&
           (hcan->Instance->sTxMailBox[i].TIR&CAN_TI0R_TXRQ)) {
            mailbox_owner[bus][i]=NULL;
            mailbox_tracked[bus][i]=0;
            pending|=1U<<i;
        }
    }
    if(pending)HAL_CAN_AbortTxRequest(hcan,pending);
    return CANTransmit(instance,0.0f);
}

static void CANRecordTransmit(CAN_HandleTypeDef *hcan,unsigned slot)
{
    const unsigned bus=hcan==&hcan1?0U:1U;
    ++dbg_can_tx_complete_by_bus[bus];
    CANInstance *owner=mailbox_owner[bus][slot];
    mailbox_owner[bus][slot]=NULL;
    if(!owner)return;
    owner->tx_submit_us=mailbox_submit_us[bus][slot];
    owner->tx_complete_us=(uint32_t)DWT_GetTimeline_us();
    memcpy(owner->tx_completed_data,mailbox_payload[bus][slot],8);
    __DMB();
    owner->tx_generation++;
}
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan){CANRecordTransmit(hcan,0);}
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan){CANRecordTransmit(hcan,1);}
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan){CANRecordTransmit(hcan,2);}
void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan){mailbox_owner[hcan==&hcan1?0:1][0]=NULL;}
void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan){mailbox_owner[hcan==&hcan1?0:1][1]=NULL;}
void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan){mailbox_owner[hcan==&hcan1?0:1][2]=NULL;}

void CANSetDLC(CANInstance *_instance, uint8_t length)
{
    if (length > 8 || length == 0)
        while (1)
            LOGERROR("[bsp_can] CAN DLC error! check your code or wild pointer");
    _instance->txconf.DLC = length;
}

static void CANFIFOxCallback(CAN_HandleTypeDef *_hcan, uint32_t fifox)
{
    CAN_RxHeaderTypeDef rxconf;
    uint8_t can_rx_buff[8];

    while (HAL_CAN_GetRxFifoFillLevel(_hcan, fifox))
    {
        if(HAL_CAN_GetRxMessage(_hcan, fifox, &rxconf, can_rx_buff)!=HAL_OK)break;
        if(rxconf.RTR!=CAN_RTR_DATA || rxconf.DLC>sizeof(can_rx_buff))continue;
        ++dbg_can_rx_frames_by_bus[_hcan==&hcan1?0U:1U];

        if (_hcan == &hcan1 && rxconf.IDE == CAN_ID_EXT)
            dbg_can_ext_rx_count++; /* No formatted logging in RX interrupt. */

        for (size_t i = 0; i < idx; ++i)
        {
            if (_hcan == can_instance[i]->can_handle && rxconf.IDE == can_instance[i]->id_type)
            {
                if ((rxconf.IDE == CAN_ID_STD && rxconf.StdId == can_instance[i]->rx_id) ||
                    (rxconf.IDE == CAN_ID_EXT && rxconf.ExtId == can_instance[i]->rx_id))
                {
                    if (can_instance[i]->can_module_callback != NULL)
                    {
                        can_instance[i]->rx_len = rxconf.DLC;
                        memcpy(can_instance[i]->rx_buff, can_rx_buff, rxconf.DLC);
                        can_instance[i]->can_module_callback(can_instance[i]);
                    }
                    /* Drain remaining FIFO frames in this interrupt instead
                     * of paying another IRQ entry for each queued feedback. */
                    break;
                }
            }
        }
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO1);
}
