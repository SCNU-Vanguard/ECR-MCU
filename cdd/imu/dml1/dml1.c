#include <stddef.h>
#include <string.h>
#include "dml1.h"
#include "ins_config.h"
#include "osal/event.h"
#include "osal/period.h"
#include "component/common/initcall.h"
#include "component/common/err.h"
#include "bsp/tick/bsp_tick.h"

#if !defined(DML1_MODE) || ((DML1_MODE) != DML1_MODE_RS485_AUTO && \
    (DML1_MODE) != DML1_MODE_RS485_REQUEST && (DML1_MODE) != DML1_MODE_CAN_AUTO && \
    (DML1_MODE) != DML1_MODE_CAN_REQUEST)
#error "Select one DML1_MODE in ins_config.h"
#endif

/* 连续编号的按位组合也可能落在有效范围内，要求展开后是单个数字。 */
#define DML1_STRINGIFY_IMPL(value) #value
#define DML1_STRINGIFY(value) DML1_STRINGIFY_IMPL(value)
_Static_assert(sizeof(DML1_STRINGIFY(DML1_MODE)) == sizeof("0") && (DML1_MODE) >= 0,
               "Select one DML1_MODE in ins_config.h; do not combine modes");

#define DML1_REQUEST_MODE (DML1_MODE == DML1_MODE_RS485_REQUEST || DML1_MODE == DML1_MODE_CAN_REQUEST)
#define DML1_ALL_TYPES (DML1_DATA_ACCEL | DML1_DATA_GYRO | DML1_DATA_EULER | DML1_DATA_QUATERNION)
#if DML1_REQUEST_MODE
#if !defined(DML1_REQUEST_TYPES) || (DML1_REQUEST_TYPES) == 0 || ((DML1_REQUEST_TYPES) & ~DML1_ALL_TYPES)
#error "Select one or more valid DML1_REQUEST_TYPES in ins_config.h"
#endif
#define DML1_REQUIRED_TYPES DML1_REQUEST_TYPES
#else
#define DML1_REQUIRED_TYPES (DML1_DATA_ACCEL | DML1_DATA_GYRO | DML1_DATA_QUATERNION)
#endif

#define DML1_FRAME_TIMEOUT_US ((uint64_t)DML1_RX_TIMEOUT * 1000u)
#define DML1_RESTART_INTERVAL_MS 500u
#define DML1_REPEAT_LIMIT 100u  /* 连续相同的完整快照数，包含首帧 */

static bool dml1_restart(void);

_Static_assert(DML1_RX_TIMEOUT != OS_TIMEOUT_NONE, "DML1_RX_TIMEOUT must be nonzero");
_Static_assert(DML1_SLAVE_ID >= 0 && DML1_SLAVE_ID <= UINT8_MAX, "DML1_SLAVE_ID must fit in one byte");

/* 类型位的下标也是 RS485 寄存器号，CAN 类型号从 1 开始。 */
typedef enum
{
    DML1_REG_ACCEL,
    DML1_REG_GYRO,
    DML1_REG_EULER,
    DML1_REG_QUATERNION,
    DML1_REG_COUNT,
} dml1_register_e;

static dml1_frame_t received_frame;
static dml1_frame_t latest_frame;
static bool latest_frame_valid;
static uint32_t pending_types;
static uint64_t sample_time_us[DML1_REG_COUNT];
static uint32_t repeat_count;
static uint32_t last_restart_ms;

/* 调用方持有临界区，掉线和重复帧复位共用冷却时间。 */
static bool dml1_try_restart(void)
{
    const uint32_t now_ms = bsp_tick_ms();

    if (now_ms - last_restart_ms < DML1_RESTART_INTERVAL_MS || !dml1_restart())
    {
        return false;
    }
    last_restart_ms = now_ms;
    return true;
}

static bool dml1_sample_is_repeated(void)//由于该imu在掉电再上电后会发送数据全为0的完整帧，需要识别这种情况并主动重启
{
    const uint32_t types = DML1_REQUIRED_TYPES;

    return ((types & DML1_DATA_ACCEL) == 0u ||
            memcmp(received_frame.accel, latest_frame.accel, sizeof received_frame.accel) == 0) &&
           ((types & DML1_DATA_GYRO) == 0u ||
            memcmp(received_frame.angular, latest_frame.angular, sizeof received_frame.angular) == 0) &&
           ((types & DML1_DATA_EULER) == 0u ||
            memcmp(received_frame.euler, latest_frame.euler, sizeof received_frame.euler) == 0) &&
           ((types & DML1_DATA_QUATERNION) == 0u ||
            memcmp(received_frame.quaternion, latest_frame.quaternion, sizeof received_frame.quaternion) == 0);
}

bool dml1_get_frame(dml1_frame_t *frame)
{
    if (frame == NULL)
    {
        return false;
    }

    const uint32_t irq_key = os_irq_save();
    const bool available = latest_frame_valid && bsp_tick_us() - latest_frame.timestamp_us < DML1_FRAME_TIMEOUT_US;

    if (available)
    {
        *frame = latest_frame;
    }
    os_irq_restore(irq_key);
    return available;
}

static void dml1_on_rx_timeout(void)
{
    memset(&received_frame, 0, sizeof received_frame);

    const uint32_t irq_key = os_irq_save();

    pending_types = 0u;
    latest_frame_valid = false;
    repeat_count = 0u;
#if DML1_MODE != DML1_MODE_RS485_AUTO
    (void)dml1_try_restart();
#endif
    os_irq_restore(irq_key);
}

/* 每组只等待当前模式需要的报文，过期的组成报文必须重新接收。 */
static void dml1_collect_sample(dml1_register_e reg)
{
    const uint32_t irq_key = os_irq_save();
    const uint64_t now_us = bsp_tick_us();
    uint64_t first_us = now_us;

    sample_time_us[reg] = now_us;
    pending_types |= 1u << reg;
    for (uint32_t i = 0; i < DML1_REG_COUNT; i++)
    {
        const uint32_t type = 1u << i;

        if ((pending_types & type) != 0u)
        {
            if (now_us - sample_time_us[i] >= DML1_FRAME_TIMEOUT_US)
            {
                pending_types &= ~type;
            }
            else if (((DML1_REQUIRED_TYPES) & type) != 0u && sample_time_us[i] < first_us)
            {
                first_us = sample_time_us[i];
            }
        }
    }
    if ((pending_types & (DML1_REQUIRED_TYPES)) != (DML1_REQUIRED_TYPES))
    {
        os_irq_restore(irq_key);
        return;
    }

    if (latest_frame_valid && now_us - latest_frame.timestamp_us < DML1_FRAME_TIMEOUT_US &&
        dml1_sample_is_repeated())
    {
        if (repeat_count < DML1_REPEAT_LIMIT)
        {
            repeat_count++;
        }
    }
    else
    {
        repeat_count = 1u;
    }

    received_frame.sequence = latest_frame.sequence + 1u;
    received_frame.timestamp_us = now_us;
    received_frame.communication_time_us = (uint32_t)(now_us - first_us);
    received_frame.data_types = pending_types;
    latest_frame = received_frame;
    latest_frame_valid = true;
    os_irq_restore(irq_key);
    pending_types = 0u;
}

#if DML1_MODE == DML1_MODE_RS485_AUTO || DML1_MODE == DML1_MODE_RS485_REQUEST
#include "bsp/uart/bsp_uart.h"

#define DML1_RX_BLOCK_MAX  128u  /* 单次 UART 接收事件的最大字节数 */
#define DML1_FRAME_LENGTH  24u
#define DML1_CRC8_OFFSET   1u
#define DML1_CRC8_INDEX    22u
#define DML1_CRC8_LENGTH   (DML1_CRC8_INDEX - DML1_CRC8_OFFSET)
#define DML1_SOF           0xA5u
#define DML1_EOF           0x5Au

static uint8_t stream[DML1_RX_BLOCK_MAX + DML1_FRAME_LENGTH - 1u];
static uint32_t stream_count;

static uint8_t dml1_crc8_calculate(const uint8_t *data, uint32_t length)
{
    uint8_t crc = 0xFFu;

    for (uint32_t i = 0u; i < length; i++)
    {
        crc ^= data[i];
        for (uint32_t bit = 0u; bit < 8u; bit++)
        {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1u) ^ 0x1D) : (uint8_t)(crc << 1u);
        }
    }

    return (uint8_t)(crc ^ 0xFFu);
}

static bool dml1_send_rs485_command(uint8_t type, uint8_t reg, uint8_t operation)
{
    uint8_t cmd[DML1_FRAME_LENGTH] = {
        DML1_SOF, type, DML1_SLAVE_ID, reg, operation,
        [DML1_FRAME_LENGTH - 1u] = DML1_EOF,
    };

    cmd[DML1_CRC8_INDEX] = dml1_crc8_calculate(cmd + DML1_CRC8_OFFSET, DML1_CRC8_LENGTH);
    return bsp_uart_write(DML1_RS485_UART, cmd, sizeof cmd) == (int32_t)sizeof cmd;
}

#if DML1_REQUEST_MODE
static void dml1_send_request(uint8_t reg)
{
    (void)dml1_send_rs485_command(0x0Du, reg, 0x00u);
}
#endif

static bool dml1_restart(void)
{
    return dml1_send_rs485_command(0x0Cu, 0x00u, 0x01u);
}

static void dml1_decode_rs485(const uint8_t *frame)
{
    const uint8_t reg = frame[3];

    if (reg >= DML1_REG_COUNT)
    {
        return;
    }
#if DML1_REQUEST_MODE
    if (frame[2] != DML1_SLAVE_ID || ((DML1_REQUEST_TYPES) & (1u << reg)) == 0u)
    {
        return;
    }
#endif
    received_frame.id = frame[2];
    switch (reg)
    {
    case DML1_REG_ACCEL:
        memcpy(received_frame.accel, &frame[5], sizeof received_frame.accel);
        break;
    case DML1_REG_GYRO:
        memcpy(received_frame.angular, &frame[5], sizeof received_frame.angular);
        break;
    case DML1_REG_EULER:
        memcpy(received_frame.euler, &frame[5], sizeof received_frame.euler);
        break;
    case DML1_REG_QUATERNION:
        memcpy(received_frame.quaternion, &frame[5], sizeof received_frame.quaternion);
        break;
    }
    dml1_collect_sample((dml1_register_e)reg);
}

static void dml1_rx_run(void *argument, const uint8_t *data, uint16_t len)
{
    (void)argument;
    if (data == NULL)
    {
        stream_count = 0u;
        dml1_on_rx_timeout();
        return;
    }
    if (len > DML1_RX_BLOCK_MAX)
    {
        stream_count = 0u;
        return;
    }

    memcpy(stream + stream_count, data, len);
    stream_count += len;
    uint32_t consumed = 0u;

    while (stream_count - consumed >= DML1_FRAME_LENGTH)
    {
        const uint8_t *frame = stream + consumed;

        if (frame[0] == DML1_SOF && frame[DML1_FRAME_LENGTH - 1u] == DML1_EOF &&
            dml1_crc8_calculate(frame + DML1_CRC8_OFFSET, DML1_CRC8_LENGTH) == frame[DML1_CRC8_INDEX])
        {
            dml1_decode_rs485(frame);
            consumed += DML1_FRAME_LENGTH;
        }
        else
        {
            consumed++;
        }
    }
    stream_count -= consumed;
    memmove(stream, stream + consumed, stream_count);
}
EVENT_TASK_DEFINE(dml1_rx_task, OS_PRIORITY_MEDIUM, OS_STACK_MEDIUM, EVENT_QUEUE,
                  DML1_RX_BLOCK_MAX, OS_QUEUE_LEN_4, DML1_RX_TIMEOUT, dml1_rx_run, NULL);

static int32_t dml1_init(void)
{
    bsp_uart_bind_event(DML1_RS485_UART, &dml1_rx_task);
#if DML1_REQUEST_MODE
    /* 旧版本固件上电后需要重启一次才输出数据。 */
    dml1_restart();
#endif
    return ERR_OK;
}
INIT_CDD_STAGE1(dml1_init);
#else
#include "bsp/can/bsp_can.h"

#if DML1_REQUEST_MODE
static void dml1_send_request(uint8_t reg)
{
    const can_frame_t cmd = {
        .id = DML1_SLAVE_ID,
        .len = 8,
        .data = {0xCC, reg + 1u, 0x00, 0xDD},
    };

    bsp_can_send(DML1_CAN_BUS, &cmd);
}
#endif

static bool dml1_restart(void)
{
    const can_frame_t cmd = {
        .id = DML1_SLAVE_ID,
        .len = 8,
        .data = {0xCC, 0x00, 0x01, 0xDD},
    };

    return bsp_can_send(DML1_CAN_BUS, &cmd) == ERR_OK;
}

static float dml1_decode_u16(const uint8_t data[2], float limit)
{
    const uint16_t raw = (uint16_t)data[0] | ((uint16_t)data[1] << 8);

    return (float)raw / 65535.0f * (2.0f * limit) - limit;
}

static void dml1_rx_run(void *argument, const uint8_t *data, uint16_t len)
{
    can_event_t event;

    (void)argument;
    if (data == NULL)
    {
        dml1_on_rx_timeout();
        return;
    }
    if (len != sizeof event)
    {
        return;
    }
    memcpy(&event, data, sizeof event);
    if (event.bus != DML1_CAN_BUS || event.id != DML1_CAN_MST_ID || event.len != 8u ||
        event.data[0] == 0u || event.data[0] > DML1_REG_COUNT)
    {
        return;
    }

    const uint8_t *rx_data = event.data;
    const dml1_register_e reg = (dml1_register_e)(rx_data[0] - 1u);
#if DML1_REQUEST_MODE
    if (((DML1_REQUEST_TYPES) & (1u << reg)) == 0u)
    {
        return;
    }
#endif
    received_frame.id = (uint8_t)event.id;
    switch (reg)
    {
    case DML1_REG_ACCEL:
        for (uint32_t i = 0; i < 3u; i++)
        {
            received_frame.accel[i] = dml1_decode_u16(&rx_data[2u + 2u * i], 235.2f);
        }
        break;
    case DML1_REG_GYRO:
        for (uint32_t i = 0; i < 3u; i++)
        {
            received_frame.angular[i] = dml1_decode_u16(&rx_data[2u + 2u * i], 34.88f);
        }
        break;
    case DML1_REG_EULER:
        received_frame.euler[0] = dml1_decode_u16(&rx_data[2], 90.0f);
        received_frame.euler[1] = dml1_decode_u16(&rx_data[4], 180.0f);
        received_frame.euler[2] = dml1_decode_u16(&rx_data[6], 180.0f);
        break;
    case DML1_REG_QUATERNION:
    {
        const uint16_t raw[4] = {
            (uint16_t)rx_data[1] | ((uint16_t)rx_data[2] << 8),
            (rx_data[2] >> 6) | ((uint16_t)rx_data[3] << 2) | ((uint16_t)rx_data[4] << 10),
            (rx_data[4] >> 4) | ((uint16_t)rx_data[5] << 4) | ((uint16_t)rx_data[6] << 12),
            (rx_data[6] >> 2) | ((uint16_t)rx_data[7] << 6),
        };

        for (uint32_t i = 0; i < 4u; i++)
        {
            received_frame.quaternion[i] = (float)(raw[i] & 0x3FFFu) / 16383.0f * 2.0f - 1.0f;
        }
        break;
    }
    case DML1_REG_COUNT:
        return;
    }
    dml1_collect_sample(reg);
}
EVENT_TASK_DEFINE(dml1_rx_task, OS_PRIORITY_MEDIUM, OS_STACK_MEDIUM, EVENT_QUEUE,
                  sizeof(can_event_t), OS_QUEUE_LEN_16, DML1_RX_TIMEOUT, dml1_rx_run, NULL);

static int32_t dml1_init(void)
{
    return bsp_can_subscribe_event(DML1_CAN_BUS, DML1_CAN_MST_ID, DML1_CAN_MST_ID, &dml1_rx_task);
}
INIT_CDD_STAGE2(dml1_init);
#endif

static void dml1_watchdog_run(void *argument)
{
    (void)argument;
    const uint32_t irq_key = os_irq_save();

    if (repeat_count >= DML1_REPEAT_LIMIT && latest_frame_valid &&
        bsp_tick_us() - latest_frame.timestamp_us < DML1_FRAME_TIMEOUT_US && dml1_try_restart())
    {
        latest_frame_valid = false;
        pending_types = 0u;
        repeat_count = 0u;
    }
    os_irq_restore(irq_key);
}
PERIOD_TASK_DEFINE(dml1_watchdog_task, OS_FREQ_50HZ, OS_PRIORITY_LOW, OS_STACK_MEDIUM, dml1_watchdog_run, NULL);

#if DML1_REQUEST_MODE
static void dml1_request_run(void *argument)
{
    (void)argument;
    static uint32_t next_reg;

    while (((DML1_REQUEST_TYPES) & (1u << next_reg)) == 0u)
    {
        next_reg = (next_reg + 1u) % DML1_REG_COUNT;
    }
    dml1_send_request((uint8_t)next_reg);
    next_reg = (next_reg + 1u) % DML1_REG_COUNT;
}
PERIOD_TASK_DEFINE(dml1_request_task, DML1_REQUEST_FREQ_HZ, OS_PRIORITY_LOW, OS_STACK_MEDIUM, dml1_request_run, NULL);
#endif
