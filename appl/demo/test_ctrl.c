#include <math.h>
#include "cdd/motor/motor_init.h"
#include "bsp/tick/bsp_tick.h"
#include "component/common/err.h"
#include "osal/period.h"

#define DEMO_HT_RUN_MS   1000u
#define DEMO_HT_STOP_MS   500u
#define DEMO_HT_SPEED_MAX 2.5f
#define DEMO_HT_HALF_TURN 3.14159265f
#define DEMO_HT_MIT_RAMP_S 0.4f
#define DEMO_HT_MIT_RUN_MS 5000u
#define DEMO_HT_BRAKE_START_MS 400u

/* 写入与上次不同的编号触发单项测试。上电后只查询状态。 */
volatile uint32_t demo_ht_start_request;

static const struct {
    ht_motor_mode_e mode;
    uint8_t expected_mode;
} tests[] = {
    { HT_MOTOR_MODE_SPEED,          0x1Cu },
    { HT_MOTOR_MODE_TORQUE,         0x1Bu },
    { HT_MOTOR_MODE_POSITION_SPEED, 0x1Fu },
    { HT_MOTOR_MODE_MIT,            0x21u },
    { HT_MOTOR_MODE_SPEED,          0x18u },
    { HT_MOTOR_MODE_SPEED,          0x01u },
};

static float mit_velocity;

/* 速度以 1 rad/s 为上限，最后减速到零并保持半圈目标。 */
static float mit_position_offset(float elapsed_s)
{
    if (elapsed_s < DEMO_HT_MIT_RAMP_S)
    {
        mit_velocity = elapsed_s / DEMO_HT_MIT_RAMP_S;
        return 0.5f * mit_velocity * elapsed_s;
    }
    if (elapsed_s < DEMO_HT_HALF_TURN)
    {
        mit_velocity = 1.0f;
        return elapsed_s - DEMO_HT_MIT_RAMP_S * 0.5f;
    }
    const float remaining = fmaxf(DEMO_HT_HALF_TURN + DEMO_HT_MIT_RAMP_S - elapsed_s, 0.0f);
    mit_velocity = remaining / DEMO_HT_MIT_RAMP_S;
    return DEMO_HT_HALF_TURN - 0.5f * mit_velocity * remaining;
}

/* 调试器可在停机后读取本次测试结果。 */
volatile struct {
    uint32_t test;
    uint32_t finished;
    uint32_t run_ms;
    uint32_t samples;
    uint32_t stop_confirmed;
    uint32_t speed_limit_hit;
    uint32_t fault;
    float travel_rad;
    float peak_speed;
    float peak_torque;
} demo_ht_result;

static void demo_ht_test(void *argument)
{
    static uint32_t last_request;
    static uint32_t started_ms;
    static uint32_t stopping_ms;
    static uint32_t last_rx;
    static uint32_t last_poll_ms;
    static unsigned selected;
    static bool running;
    static bool stopping;
    static float start_angle;
    static float original_kp, original_kd;
    static ht_motor_mode_e original_mode;
    static motor_control_mode_e original_control;
    static const float *original_speed_feedforward, *original_output_feedforward;
    ht_motor_t *motor = &test_ht_3532_1;
    motor_t *base = &motor->base;
    const uint32_t now = bsp_tick_ms();
    const bool ready = motor_online(base) && motor->feedback_mode != 0u && motor->fault == 0u;
    const float speed = fabsf(base->speed_rad_s);
    const uint32_t request = demo_ht_start_request;

    (void)argument;
    if (request != last_request)
    {
        last_request = request;
        if (!running && !stopping && ready && speed < 0.05f &&
            request > 0u && request <= sizeof tests / sizeof tests[0])
        {
            selected = request - 1u;
            demo_ht_result.test = request;
            demo_ht_result.finished = 0u;
            demo_ht_result.run_ms = 0u;
            demo_ht_result.samples = 0u;
            demo_ht_result.stop_confirmed = 0u;
            demo_ht_result.speed_limit_hit = 0u;
            demo_ht_result.fault = 0u;
            demo_ht_result.travel_rad = 0.0f;
            demo_ht_result.peak_speed = 0.0f;
            demo_ht_result.peak_torque = 0.0f;
            started_ms = now;
            last_rx = base->rx_ms;
            start_angle = base->total_angle_rad;
            original_mode = motor->config.mode;
            original_control = base->control_mode;
            original_kp = motor->config.kp;
            original_kd = motor->config.kd;
            original_speed_feedforward = base->signals.speed_feedforward;
            original_output_feedforward = base->signals.output_feedforward;
            motor->config.mode = tests[selected].mode;
            const bool position = selected == 2u || selected == 3u;
            base->control_mode = position ? MOTOR_CONTROL_ANGLE : MOTOR_CONTROL_OUTPUT;
            if (selected == 3u)
            {
                motor->config.kp = 0.20f;
                motor->config.kd = 0.15f;
                motor_bind_speed_feedforward(base, &mit_velocity);
                motor_bind_output_feedforward(base, NULL);
            }
            if (selected < 5u)
            {
                motor_set_active(base, true);
                (void)motor_control_ready(base);
                (void)motor_set_target(base, position ? start_angle + DEMO_HT_HALF_TURN : 1.0f);
            }
            running = true;
        }
    }

    if (running)
    {
        if (base->rx_ms != last_rx)
        {
            last_rx = base->rx_ms;
            if (motor->feedback_mode == tests[selected].expected_mode)
            {
                demo_ht_result.samples++;
                demo_ht_result.peak_speed = fmaxf(demo_ht_result.peak_speed, speed);
                demo_ht_result.peak_torque = fmaxf(demo_ht_result.peak_torque, fabsf(base->torque));
            }
        }
        const uint32_t elapsed = now - started_ms;
        const uint32_t duration = selected == 3u ? DEMO_HT_MIT_RUN_MS : DEMO_HT_RUN_MS;
        const bool mit_reached = selected == 3u && mit_velocity == 0.0f &&
            fabsf(base->total_angle_rad - start_angle - DEMO_HT_HALF_TURN) < 0.06f && speed < 0.10f;
        int32_t ret = ERR_OK;
        if (ready && speed < DEMO_HT_SPEED_MAX && elapsed < duration && !mit_reached)
        {
            if (selected == 4u && elapsed >= DEMO_HT_BRAKE_START_MS)
                ret = ht_motor_brake(motor);
            else if (selected == 5u)
                ret = ht_motor_disable(motor);
            else
            {
                if (selected == 3u)
                {
                    const float elapsed_s = (float)elapsed * 0.001f;
                    (void)motor_set_target(base, start_angle + mit_position_offset(elapsed_s));
                    if (elapsed_s >= DEMO_HT_HALF_TURN + DEMO_HT_MIT_RAMP_S)
                        motor->config.kp = 1.10f;
                }
                ht_motor_compute(motor);
                ret = ht_motor_send(motor);
            }
            if (ret == ERR_OK)
                return;
        }
        demo_ht_result.run_ms = now - started_ms;
        demo_ht_result.speed_limit_hit = speed >= DEMO_HT_SPEED_MAX;
        demo_ht_result.fault = motor->fault;
        running = false;
        stopping = true;
        stopping_ms = now;
        last_rx = base->rx_ms;
    }

    if (stopping)
    {
        if (base->rx_ms != last_rx && motor->feedback_mode == 0x01u && speed < 0.05f)
        {
            demo_ht_result.stop_confirmed = 1u;
        }
        else if (now - stopping_ms < DEMO_HT_STOP_MS)
        {
            (void)ht_motor_disable(motor);
            return;
        }
        else
        {
            (void)ht_motor_disable(motor);
        }
        demo_ht_result.travel_rad = base->total_angle_rad - start_angle;
        motor->config.mode = original_mode;
        base->control_mode = original_control;
        motor->config.kp = original_kp;
        motor->config.kd = original_kd;
        motor_bind_speed_feedforward(base, original_speed_feedforward);
        motor_bind_output_feedforward(base, original_output_feedforward);
        demo_ht_result.finished = selected + 1u;
        stopping = false;
    }

    if (now - last_poll_ms >= 50u)
    {
        last_poll_ms = now;
        (void)ht_motor_read_state(motor);
    }
}

PERIOD_TASK_DEFINE(demo_ht_test_task, OS_FREQ_200HZ, OS_PRIORITY_LOW, OS_STACK_MEDIUM, demo_ht_test, NULL);
