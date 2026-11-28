/* STM32H7 FDCAN 实现。F4 的 bxCAN 另写 bsp_can_bxcan.c，对上层接口相同。 */
#include "bsp/can/bsp_can.h"
#include <string.h>
#include "component/common/initcall.h"
#include "component/common/err.h"
#include "osal/osal.h"
#include "component/log/log.h"

typedef struct
{
    uint32_t    id_low;
    uint32_t    id_high;
    can_rx_cb_t callback;
    void       *context;
} can_subscription_t;

static can_subscription_t subscriptions[CAN_NUM][BSP_CAN_MAX_SUBS];
static uint8_t            subscription_counts[CAN_NUM];
static bsp_can_stats_t    can_stats[CAN_NUM];
static bool               can_filter_ready[CAN_NUM];
static bool               can_start_ready[CAN_NUM];

static int can_find(const FDCAN_HandleTypeDef *hfdcan)
{
    for (int bus_index = 0; bus_index < CAN_NUM; bus_index++)
    {
        if (board_can[bus_index] == hfdcan)
        {
            return bus_index;
        }
    }
    return -1;
}

int32_t bsp_can_subscribe(can_id_e bus, uint32_t id_low, uint32_t id_high, can_rx_cb_t callback, void *context)
{
    if ((unsigned)bus >= CAN_NUM || callback == NULL || id_low > id_high)
    {
        return ERR_INVAL;
    }
    uint32_t irq_key = os_irq_save();
    int32_t ret = ERR_NOMEM;

    if (subscription_counts[bus] < BSP_CAN_MAX_SUBS)
    {
        can_subscription_t *subscription = &subscriptions[bus][subscription_counts[bus]];

        subscription->id_low = id_low;
        subscription->id_high = id_high;
        subscription->callback = callback;
        subscription->context = context;
        subscription_counts[bus]++;
        ret = ERR_OK;
    }
    os_irq_restore(irq_key);
    return ret;
}

/* 订阅回调：把帧拷成 can_event_t 投递给事件任务（context 就是事件任务） */
static void post_to_event(can_id_e bus, const can_frame_t *frame, void *context)
{
    can_event_t event = {0};

    event.bus = (uint8_t)bus;
    event.len = frame->len;
    event.id = frame->id;
    for (uint8_t byte_index = 0; byte_index < frame->len; byte_index++)
    {
        event.data[byte_index] = frame->data[byte_index];
    }
    (void)event_post_isr((struct event_task *)context, &event, (uint16_t)sizeof event);
}

int32_t bsp_can_subscribe_event(can_id_e bus, uint32_t id_low, uint32_t id_high, struct event_task *task)
{
    return bsp_can_subscribe(bus, id_low, id_high, post_to_event, task);
}

static int32_t can_send(can_id_e bus, uint32_t id, uint8_t len, const uint8_t *data, bool extended, uint32_t format)
{
    if ((unsigned)bus >= CAN_NUM || data == NULL ||
        (len > 8u && (format != FDCAN_FD_CAN || len != 12u ||
                     board_can[bus]->Init.TxElmtSize < FDCAN_DATA_BYTES_12)) ||
        (extended ? id > 0x1FFFFFFFu : id > 0x7FFu))
    {
        return ERR_INVAL;
    }
    FDCAN_TxHeaderTypeDef tx_header =
    {
        .Identifier          = id,
        .IdType              = extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID,
        .TxFrameType         = FDCAN_DATA_FRAME,
        .DataLength          = len == 12u ? FDCAN_DLC_BYTES_12 : (uint32_t)len,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch       = FDCAN_BRS_OFF,
        .FDFormat            = format,
        .TxEventFifoControl  = FDCAN_NO_TX_EVENTS,
        .MessageMarker       = 0,
    };

    /* 读 TFQPI -> 写报文 RAM -> 置 TXBAR 不是原子的，同一条总线上的不同任务会互相覆盖邮箱：整体放进短临界区（HAL 内部不阻塞） */
    uint32_t irq_key = os_irq_save();

    if (HAL_FDCAN_AddMessageToTxFifoQ(board_can[bus], &tx_header, (uint8_t *)data) != HAL_OK)
    {
        can_stats[bus].tx_full++;
        os_irq_restore(irq_key);
        return ERR_BUSY;
    }
    can_stats[bus].tx++;
    os_irq_restore(irq_key);
    return ERR_OK;
}

int32_t bsp_can_send(can_id_e bus, const can_frame_t *frame)
{
    if (frame == NULL)
    {
        return ERR_INVAL;
    }
    return can_send(bus, frame->id, frame->len, frame->data, false, FDCAN_CLASSIC_CAN);
}

int32_t bsp_can_send_extended(can_id_e bus, uint32_t id, const uint8_t *data, uint8_t len)
{
    return can_send(bus, id, len, data, true, FDCAN_CLASSIC_CAN);
}

int32_t bsp_can_send_extended_fd_no_brs(can_id_e bus, uint32_t id, const uint8_t *data, uint8_t len)
{
    if ((unsigned)bus >= CAN_NUM || board_can[bus]->Init.FrameFormat == FDCAN_FRAME_CLASSIC)
    {
        return ERR_INVAL;
    }
    return can_send(bus, id, len, data, true, FDCAN_FD_CAN);
}

const bsp_can_stats_t *bsp_can_stats(can_id_e bus)
{
    return ((unsigned)bus < CAN_NUM) ? &can_stats[bus] : NULL;
}

/* ---- 中断回调（HAL 的弱函数，直接覆盖）---- */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t interrupt_flags)
{
    int bus = can_find(hfdcan);

    if (bus < 0 || (interrupt_flags & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0u)
    {
        return;
    }
    FDCAN_RxHeaderTypeDef rx_header;
    can_frame_t frame;
    uint8_t payload[64];

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0u)       /* 一次中断可能有多帧，取空为止 */
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, payload) != HAL_OK)
        {
            break;
        }
        frame.id  = rx_header.Identifier;
        /* DLC 9 对应 12 字节；更长的帧不投递给当前的 12 字节事件接口。 */
        if (rx_header.DataLength > FDCAN_DLC_BYTES_12)
        {
            can_stats[bus].rx++;
            can_stats[bus].rx_unrouted++;
            continue;
        }
        frame.len = rx_header.DataLength == FDCAN_DLC_BYTES_12 ? 12u : (uint8_t)rx_header.DataLength;
        memcpy(frame.data, payload, frame.len);
        can_stats[bus].rx++;
        bool routed = false;

        for (uint8_t sub_index = 0; sub_index < subscription_counts[bus]; sub_index++)
        {
            const can_subscription_t *subscription = &subscriptions[bus][sub_index];

            if (frame.id >= subscription->id_low && frame.id <= subscription->id_high)
            {
                subscription->callback((can_id_e)bus, &frame, subscription->context);
                routed = true;
            }
        }
        if (!routed)
        {
            can_stats[bus].rx_unrouted++;
        }
    }
}

/* 总线关闭（bus-off）：硬件置 INIT 停止收发。清 INIT 后，控制器检测到 129 x 11 个隐性位才重新入网 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t error_flags)
{
    int bus = can_find(hfdcan);

    if (bus < 0)
    {
        return;
    }
    if ((error_flags & FDCAN_IT_BUS_OFF) != 0u)
    {
        can_stats[bus].bus_off++;
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
    }
}

static int32_t bsp_can_init(void)
{
    int32_t ret = ERR_OK;

    for (int bus_index = 0; bus_index < CAN_NUM; bus_index++)
    {
        FDCAN_HandleTypeDef *hfdcan = board_can[bus_index];
        /* 标准帧：一条"全收"的范围滤波器 -> FIFO0。扩展帧没有硬件滤波器，不匹配的也收进 FIFO0，给 HI05R3 的 J1939。远程帧拒收。 */
        FDCAN_FilterTypeDef filter =
        {
            .IdType       = FDCAN_STANDARD_ID,
            .FilterIndex  = 0,
            .FilterType   = FDCAN_FILTER_RANGE,
            .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
            .FilterID1    = 0x000,
            .FilterID2    = 0x7FF,
        };

        /* CubeMX 里该实例的 RxFifo0 元素数为 0 时，硬件没有接收空间，不配滤波器 */
        can_stats[bus_index].rx_enabled = (hfdcan->Init.RxFifo0ElmtsNbr != 0u);
        if (can_stats[bus_index].rx_enabled)
        {
            if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK ||
                HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_ACCEPT_IN_RX_FIFO0,
                                             FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
                HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
            {
                ret = ERR_IO;
            }
            else
            {
                can_filter_ready[bus_index] = true;
            }
        }
        if (HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_BUS_OFF, 0) != HAL_OK ||
            HAL_FDCAN_Start(hfdcan) != HAL_OK)
        {
            ret = ERR_IO;
        }
        else
        {
            can_start_ready[bus_index] = true;
        }
    }
    return ret;
}
INIT_BSP_STAGE2(bsp_can_init);

static int32_t bsp_can_init_log(void)
{
    for (int bus_index = 0; bus_index < CAN_NUM; bus_index++)
    {
        if (can_start_ready[bus_index] &&
            (!can_stats[bus_index].rx_enabled || can_filter_ready[bus_index]))
        {
            LOGI("fdcan%d ready, rx=%s", bus_index + 1,
                 can_stats[bus_index].rx_enabled ? "enabled" : "disabled");
        }
        else
        {
            LOGE("fdcan%d init failed, filter=%s, start=%s", bus_index + 1,
                 can_stats[bus_index].rx_enabled && !can_filter_ready[bus_index] ? "failed" : "ok",
                 can_start_ready[bus_index] ? "ok" : "failed");
        }
    }
    return ERR_OK;
}
INIT_COMP_STAGE2(bsp_can_init_log);
