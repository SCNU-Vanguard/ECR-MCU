#include <math.h>
#include <string.h>
#include "cdd/motor/ht_motor/ht_motor.h"
#include "bsp/can/bsp_can.h"
#include "bsp/tick/bsp_tick.h"
#include "component/common/err.h"
#include "osal/osal.h"

/* 高擎电机地址 id 为 1～126。
 * 以下均为 CAN FD 扩展帧，仲裁速率 1 Mbit/s，BRS 关闭。普通命令 ID 为 0x18000 | id，多字节字段使用小端 int16。
 *
 * 普通命令的 Byte 0 为模式码，Byte 1 固定为状态查询码 0x0C。
 *   模式码  数据长度   Byte 2～3             Byte 4～5           Byte 6～7
 *   0x00    2 字节     无                    无                  无            只查询状态
 *   0x01    2 字节     无                    无                  无            停止输出，自由停转
 *   0x18    2 字节     无                    无                  无            刹车，阻尼制动
 *   0x1B    4 字节     目标力矩 × 100        无                  无
 *   0x1C    4 字节     目标速度 × 4000      无                  无
 *   0x1F    8 字节     目标位置 × 10000      速度限制 × 4000     力矩限制 × 100
 * 换算前位置用圈、速度用圈/s、力矩用 N·m。换算后限幅到有符号 int16，
 * 向零截断，再按低字节在前、高字节在后写入。
 * 电机 ID 1 的命令帧 ID 为 0x18001。以下数据均为十六进制
 *   1C 0C 7D 02              +1 rad/s，速度就近取整为 637
 *   1B 0C CE FF              目标力矩 -0.50 N·m，原始值 -50 (0xFFCE)
 *   1F 0C C4 09 D0 07 64 00  目标位置 0.25 圈、速度限制 0.5 圈/s、力矩限制 1 N·m
 *
 * MIT 模式码 0x21，12 字节，ID 同普通命令。Byte 0 为模式码，Byte 1 为查询码，
 * Byte 2～11 依次为目标位置、速度、前馈力矩、Kp、Kd，各占小端 int16。
 * 位置、速度和力矩的换算同上，Kp 和 Kd 按每圈单位换算后乘 10。
 * 电机输出力矩 = 位置误差 × Kp + 速度误差 × Kd + 前馈力矩。
 *
 * 状态反馈 ID 为 0x10000 | (id << 8)，数据为 0C [模式] [故障码] [温度] [位置] [速度] [力矩]。
 * 温度为小端 int16，0.1 °C/LSB。11 个有效字节经 FD DLC 9 传输，占 12 字节。
 * 普通命令和反馈的字段分辨率为 1/10000 圈、1/4000 圈/s、0.01 N·m。
 */
#define HT_MAX_ID          0x7Eu
#define HT_TINT16_ID       0x10000u
#define HT_COMMAND_ID      (HT_TINT16_ID | 0x8000u)
#define HT_QUERY_STATE     0x0Cu
#define HT_MODE_STOP       0x01u
#define HT_MODE_BRAKE      0x18u
#define HT_MODE_TORQUE     0x1Bu
#define HT_MODE_MIT        0x21u
#define HT_MODE_SPEED      0x1Cu
#define HT_MODE_POS_VEL    0x1Fu
#define HT_TWO_PI          6.283185307f
#define HT_POSITION_SCALE  10000.0f
#define HT_VELOCITY_SCALE  4000.0f
#define HT_TORQUE_SCALE    100.0f

static bool subscribed[CAN_NUM];

static bool is_ht_motor(motor_type_e type)
{
    switch (type)
    {
        case MOTOR_TYPE_3532:
        case MOTOR_TYPE_4438:
        case MOTOR_TYPE_5036:
        case MOTOR_TYPE_6036:
            return true;
        default:
            return false;
    }
}

static float clamp(float value, float low, float high)
{
    return fminf(fmaxf(value, low), high);
}

static int16_t read_i16(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static void write_i16(uint8_t *data, float counts)
{
    uint16_t raw = (uint16_t)(int16_t)clamp(counts, -32768.0f, 32767.0f);

    data[0] = (uint8_t)raw;
    data[1] = (uint8_t)(raw >> 8);
}

/* 处理 CAN 事件，按总线和反馈 ID 匹配电机，更新测量值、故障码和在线时间戳。 */
static void ht_motor_run(void *argument, const uint8_t *message, uint16_t len)
{
    can_event_t event;

    (void)argument;
    if (message == NULL || len != sizeof event)
    {
        return;
    }
    memcpy(&event, message, sizeof event);
    const bool with_temperature = event.len == 12u && event.data[0] == HT_QUERY_STATE;
    const bool compact = event.len == 8u && event.data[0] == 0x0Eu;
    if (!with_temperature && !compact)
    {
        return;
    }
    const uint8_t *motion = &event.data[with_temperature ? 5u : 2u];
    int16_t position = read_i16(motion);
    int16_t velocity = read_i16(motion + 2);
    int16_t torque = read_i16(motion + 4);
    for (uint8_t index = 0; ; index++)
    {
        motor_t *base = motor_registry_get(index);
        if (base == NULL)
        {
            return;
        }
        if (!is_ht_motor(base->type) || base->bus != (can_id_e)event.bus || base->feedback_id != event.id)
        {
            continue;
        }
        ht_motor_t *motor = (ht_motor_t *)base;
        float sign = base->reverse ? -1.0f : 1.0f;
        float angle = sign * (float)position * (HT_TWO_PI / HT_POSITION_SCALE);
        uint32_t irq_key = os_irq_save();

        base->total_angle_rad = angle;
        base->single_angle_rad = pid_wrap_pi(angle);
        base->speed_rad_s = sign * (float)velocity * (HT_TWO_PI / HT_VELOCITY_SCALE);
        base->torque = sign * (float)torque / HT_TORQUE_SCALE;
        if (with_temperature)
        {
            base->temperature = (float)read_i16(&event.data[3]) * 0.1f;
        }
        motor->feedback_mode = with_temperature ? event.data[1] : 0u;
        motor->fault = event.data[with_temperature ? 2u : 1u];
        if (motor->fault != 0u)
        {
            base->error_flags |= MOTOR_ERROR_FAULT;
        }
        else
        {
            base->error_flags &= ~MOTOR_ERROR_FAULT;
        }
        base->rx_ms = bsp_tick_ms();
        base->got_first = true;
        os_irq_restore(irq_key);
        return;
    }
}

EVENT_TASK_DEFINE(ht_motor_task, OS_PRIORITY_HIGHEST, OS_STACK_MEDIUM, EVENT_QUEUE,
                  sizeof(can_event_t), OS_QUEUE_LEN_32, OS_TIMEOUT_NONE, ht_motor_run, NULL);

int32_t ht_motor_register(ht_motor_t *motor, const ht_motor_config_t *config)
{
    if (motor == NULL || config == NULL || !is_ht_motor(config->type) ||
        (unsigned)config->bus >= CAN_NUM || config->timeout_ms == 0u ||
        config->id == 0u || config->id > HT_MAX_ID ||
        (unsigned)config->mode > HT_MOTOR_MODE_SPEED ||
        !isfinite(config->torque_limit) || config->torque_limit <= 0.0f)
    {
        return ERR_INVAL;
    }
    if (config->mode == HT_MOTOR_MODE_POSITION_SPEED &&
        (!isfinite(config->speed_limit) || config->speed_limit <= 0.0f ||
         config->control == NULL || config->control->mode != MOTOR_CONTROL_ANGLE))
    {
        return ERR_INVAL;
    }
    if (config->mode == HT_MOTOR_MODE_SPEED &&
        (!isfinite(config->speed_limit) || config->speed_limit <= 0.0f))
    {
        return ERR_INVAL;
    }
    if (config->mode == HT_MOTOR_MODE_MIT &&
        (!isfinite(config->kp) || config->kp < 0.0f || !isfinite(config->kd) || config->kd < 0.0f))
    {
        return ERR_INVAL;
    }
    if (!subscribed[config->bus])
    {
        int32_t ret = bsp_can_subscribe_event(config->bus, HT_TINT16_ID | 0x100u,
                                              HT_TINT16_ID | (HT_MAX_ID << 8), &ht_motor_task);
        if (ret != ERR_OK)
        {
            return ret;
        }
        subscribed[config->bus] = true;
    }
    memset(motor, 0, sizeof *motor);
    motor->config = *config;
    motor->base.bus = config->bus;
    motor->base.type = config->type;
    /* 命令帧地址在低位，反馈帧地址在 bits 14:8。 */
    motor->base.feedback_id = HT_TINT16_ID | ((uint32_t)config->id << 8);
    motor->base.reverse = config->reverse;
    motor->base.timeout_ms = config->timeout_ms;
    motor_control_setup(&motor->base, config->control);
    return motor_registry_add(&motor->base);
}

void ht_motor_compute(ht_motor_t *motor)
{
    motor_t *base = &motor->base;
    float sign = base->reverse ? -1.0f : 1.0f;

    motor->cmd_valid = false;
    motor->cmd_position = 0.0f;
    motor->cmd_velocity = 0.0f;
    motor->cmd_kp = 0.0f;
    motor->cmd_kd = 0.0f;
    base->output = 0.0f;
    if (!base->active || !motor_online(base) || !motor_control_ready(base))
    {
        return;
    }
    switch (motor->config.mode)
    {
        case HT_MOTOR_MODE_TORQUE:
        {
            float reference = base->target;
            if (base->control_mode == MOTOR_CONTROL_ANGLE)
            {
                reference = motor_angle_loop(base, reference);
            }
            if (base->control_mode != MOTOR_CONTROL_OUTPUT)
            {
                reference = motor_speed_loop(base, reference);
            }
            base->output = reference + motor_output_feedforward(base);
            break;
        }
        case HT_MOTOR_MODE_SPEED:
            if (!isfinite(base->target))
            {
                return;
            }
            motor->cmd_velocity = sign * clamp(base->target, -motor->config.speed_limit, motor->config.speed_limit);
            break;
        case HT_MOTOR_MODE_POSITION_SPEED:
            motor->cmd_position = sign * base->target;
            motor->cmd_velocity = motor->config.speed_limit;
            break;
        case HT_MOTOR_MODE_MIT:
            if (base->control_mode == MOTOR_CONTROL_ANGLE)
            {
                motor->cmd_position = sign * base->target;
                motor->cmd_velocity = sign * motor_speed_feedforward(base);
                motor->cmd_kp = motor->config.kp;
            }
            else if (base->control_mode == MOTOR_CONTROL_SPEED)
            {
                motor->cmd_velocity = sign * (base->target + motor_speed_feedforward(base));
            }
            if (base->control_mode != MOTOR_CONTROL_OUTPUT)
            {
                motor->cmd_kd = motor->config.kd;
            }
            base->output = motor_output_feedforward(base);
            if (base->control_mode == MOTOR_CONTROL_OUTPUT)
            {
                base->output += base->target;
            }
            break;
    }
    motor->cmd_valid = true;
}

/* 发送带状态查询的停止或刹车命令。模式为 0 时只查询状态。 */
static int32_t send_state_command(const ht_motor_t *motor, uint8_t mode)
{
    const uint8_t data[] = { mode, HT_QUERY_STATE };

    return bsp_can_send_extended_fd_no_brs(motor->base.bus, HT_COMMAND_ID | motor->config.id, data, sizeof data);
}

int32_t ht_motor_disable(ht_motor_t *motor)
{
    if (motor == NULL)
    {
        return ERR_INVAL;
    }
    motor_set_active(&motor->base, false);
    motor->cmd_valid = false;
    motor->braking = false;
    return send_state_command(motor, HT_MODE_STOP);
}

int32_t ht_motor_brake(ht_motor_t *motor)
{
    if (motor == NULL)
    {
        return ERR_INVAL;
    }
    motor_set_active(&motor->base, false);
    motor->cmd_valid = false;
    motor->braking = true;
    return send_state_command(motor, HT_MODE_BRAKE);
}

int32_t ht_motor_read_state(ht_motor_t *motor)
{
    if (motor == NULL)
    {
        return ERR_INVAL;
    }
    return send_state_command(motor, 0u);
}

int32_t ht_motor_send(ht_motor_t *motor)
{
    if (motor == NULL)
    {
        return ERR_INVAL;
    }
    motor_t *base = &motor->base;
    const ht_motor_config_t *config = &motor->config;
    if (!base->active || !motor_online(base) || base->hold_pending || !motor->cmd_valid ||
        !isfinite(base->output) || !isfinite(motor->cmd_position) || !isfinite(motor->cmd_velocity))
    {
        /* 停止和刹车命令也携带状态查询码。 */
        return send_state_command(motor, motor->braking && !base->active ? HT_MODE_BRAKE : HT_MODE_STOP);
    }
    motor->braking = false;
    float output = base->reverse ? -base->output : base->output;
    float torque = clamp(output, -config->torque_limit, config->torque_limit);

    switch (config->mode)
    {
        case HT_MOTOR_MODE_TORQUE:
        {
            uint8_t data[4] = { HT_MODE_TORQUE, HT_QUERY_STATE };
            write_i16(&data[2], torque * HT_TORQUE_SCALE);
            return bsp_can_send_extended_fd_no_brs(base->bus, HT_COMMAND_ID | config->id, data, sizeof data);
        }
        case HT_MOTOR_MODE_SPEED:
        {
            uint8_t data[4] = { HT_MODE_SPEED, HT_QUERY_STATE };
            write_i16(&data[2], roundf(motor->cmd_velocity * (HT_VELOCITY_SCALE / HT_TWO_PI)));
            return bsp_can_send_extended_fd_no_brs(base->bus, HT_COMMAND_ID | config->id, data, sizeof data);
        }
        case HT_MOTOR_MODE_POSITION_SPEED:
        {
            uint8_t data[8] = { HT_MODE_POS_VEL, HT_QUERY_STATE };
            write_i16(&data[2], motor->cmd_position * (HT_POSITION_SCALE / HT_TWO_PI));
            write_i16(&data[4], motor->cmd_velocity * (HT_VELOCITY_SCALE / HT_TWO_PI));
            write_i16(&data[6], config->torque_limit * HT_TORQUE_SCALE);
            return bsp_can_send_extended_fd_no_brs(base->bus, HT_COMMAND_ID | config->id, data, sizeof data);
        }
        case HT_MOTOR_MODE_MIT:
        {
            uint8_t data[12] = { HT_MODE_MIT, HT_QUERY_STATE };
            write_i16(&data[2], motor->cmd_position * (HT_POSITION_SCALE / HT_TWO_PI));
            write_i16(&data[4], roundf(motor->cmd_velocity * (HT_VELOCITY_SCALE / HT_TWO_PI)));
            write_i16(&data[6], torque * HT_TORQUE_SCALE);
            write_i16(&data[8], roundf(motor->cmd_kp * HT_TWO_PI * 10.0f));
            write_i16(&data[10], roundf(motor->cmd_kd * HT_TWO_PI * 10.0f));
            return bsp_can_send_extended_fd_no_brs(base->bus, HT_COMMAND_ID | config->id, data, sizeof data);
        }
        default:
            return ERR_INVAL;
    }
}

int32_t ht_motor_compute_bus(can_id_e bus)
{
    if ((unsigned)bus >= CAN_NUM)
    {
        return ERR_INVAL;
    }
    int32_t count = 0;
    for (uint8_t index = 0; ; index++)
    {
        motor_t *base = motor_registry_get(index);
        if (base == NULL)
        {
            return count;
        }
        if (base->bus == bus && is_ht_motor(base->type))
        {
            ht_motor_compute((ht_motor_t *)base);
            count++;
        }
    }
}

int32_t ht_motor_send_bus(can_id_e bus)
{
    if ((unsigned)bus >= CAN_NUM)
    {
        return ERR_INVAL;
    }
    int32_t count = 0;
    for (uint8_t index = 0; ; index++)
    {
        motor_t *base = motor_registry_get(index);
        if (base == NULL)
        {
            return count;
        }
        if (base->bus == bus && is_ht_motor(base->type) && ht_motor_send((ht_motor_t *)base) == ERR_OK)
        {
            count++;
        }
    }
}
