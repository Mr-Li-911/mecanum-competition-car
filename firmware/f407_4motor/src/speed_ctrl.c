/**
 * speed_ctrl.c -- 四路电机闭环 PI 速度控制
 *
 * 控制器结构（每轮独立）：
 *   e(k)  = target - actual
 *   I(k)  = clamp( I(k-1) + e(k), -I_MAX, +I_MAX )
 *   duty  = Kp * e(k) + Ki * I(k)      -> clamp 到 ±1000
 *
 * 增益默认 Kp = 4.00 (duty/RPM)、Ki = 0.50
 * 实测开环：占空比 800 -> 约 250 RPM，所以静态增益约 0.31 RPM/duty
 *
 * 抗积分饱和：I_MAX 按 Ki*I_MAX ≈ 满量程的一半折算
 * 目标为 0 时直接制动，减速期间禁止 PI 反向驱动
 */
#include <stddef.h>

#include "board_config.h"
#include "speed_ctrl.h"
#include "motor.h"
#include "encoder.h"
#include "clock.h"

#define KP_DEFAULT_X100   400      /* Kp = 4.00 */
#define KI_DEFAULT_X100   50       /* Ki = 0.50（实测最佳：100RPM 时误差 ±2RPM） */
#define I_LIMIT           3000     /* 积分限幅（配合 Ki=0.15 -> 最大贡献 450） */
#define DEADZONE_RPM      3        /* 死区 ±3 RPM */
#define OPENLOOP_DUTY_PER_RPM_X100  320   /* 开环换算：1 RPM ≈ 3.2 占空比 */
#define START_BOOST_INTEGRAL 700   /* Ki=0.50: same 350 duty preload on all wheels */

/* 遥测：供 SWD 读取 */
volatile int32_t g_speed_target[4];
volatile int32_t g_speed_actual[4];
volatile int32_t g_speed_duty[4];
volatile uint8_t g_speed_loop_enabled = 1;

static speed_ctrl_t s_c[4];
static int32_t s_kp_x100 = KP_DEFAULT_X100;
static int32_t s_ki_x100 = KI_DEFAULT_X100;
static bool    s_enabled = true;
static bool    s_start_boost = false;

static int32_t clamp32(int32_t v, int32_t lo, int32_t hi)
{
    if (v > hi) { return hi; }
    if (v < lo) { return lo; }
    return v;
}

void speed_ctrl_init(void)
{
    for (uint8_t i = 0U; i < 4U; i++) {
        s_c[i].target = 0;
        s_c[i].actual = 0;
        s_c[i].integral = 0;
        s_c[i].duty = 0;
        g_speed_target[i] = 0;
        g_speed_actual[i] = 0;
        g_speed_duty[i] = 0;
    }
    s_kp_x100 = KP_DEFAULT_X100;
    s_ki_x100 = KI_DEFAULT_X100;
    s_enabled = true;
    s_start_boost = false;
    g_speed_loop_enabled = 1U;
    motor_stop_all();
}

void speed_ctrl_set_target(uint8_t idx, int32_t rpm)
{
    if (idx >= 4U) {
        return;
    }
    /* Shed stored drive effort as the outer loop reduces its speed limit. */
    int32_t old=s_c[idx].target;
    if (old == 0 && rpm != 0 && s_start_boost) {
        /* Static friction differs per gearbox. Seed identical torque on every
           wheel so the first PWM update breaks all four loose together. */
        s_c[idx].integral = rpm > 0 ? START_BOOST_INTEGRAL : -START_BOOST_INTEGRAL;
    }
    if ((old>0 && rpm<old) || (old<0 && rpm>old)) {
        if ((old>0)==(rpm>0)) s_c[idx].integral=s_c[idx].integral*rpm/old;
        else s_c[idx].integral=0;
    }
    s_c[idx].target = clamp32(rpm, -1000, 1000);
    g_speed_target[idx] = s_c[idx].target;
    if (s_c[idx].target == 0) {
        s_c[idx].integral = 0;
        s_c[idx].duty = g_speed_duty[idx] = 0;
        motor_brake(idx);
    }
}

void speed_ctrl_set_all(int32_t rpm1, int32_t rpm2, int32_t rpm3, int32_t rpm4)
{
    speed_ctrl_set_target(0U, rpm1);
    speed_ctrl_set_target(1U, rpm2);
    speed_ctrl_set_target(2U, rpm3);
    speed_ctrl_set_target(3U, rpm4);
}

void speed_ctrl_update(uint32_t ms)
{
    for (uint8_t i = 0U; i < 4U; i++) {
        int32_t actual = encoder_get_rpm(i);
        int32_t target = s_c[i].target;
        int32_t duty;

        s_c[i].actual = actual;
        g_speed_actual[i] = actual;

        /* Never integrate negative speed error or apply reverse torque
           to hold zero. Every stop, including link loss, latches both inputs high. */
        if(!target) {
            s_c[i].integral=s_c[i].duty=g_speed_duty[i]=0;
            motor_brake(i);
            continue;
        }
        if (!s_enabled) {
            /* 开环：按比例换算 */
            duty = (target * OPENLOOP_DUTY_PER_RPM_X100) / 100;
            s_c[i].duty = (int16_t)clamp32(duty, -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX);
            motor_set_duty(i, s_c[i].duty);
            g_speed_duty[i] = s_c[i].duty;
            continue;
        }

        int32_t err = target - actual;

        /* 死区 */
        if (err > -DEADZONE_RPM && err < DEADZONE_RPM) {
            err = 0;
        }

        /* 积分（带限幅） */
        s_c[i].integral = clamp32(s_c[i].integral + err * (int32_t)(ms > 100 ? 100 : ms) / (int32_t)SPEED_PERIOD_MS, -I_LIMIT, I_LIMIT);

        /* PI 输出（x100 定点） */
        duty = (s_kp_x100 * err + s_ki_x100 * s_c[i].integral) / 100;
        duty = clamp32(duty, -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX);

        if ((target>0 && duty<0) || (target<0 && duty>0)) {
            duty=0;
            s_c[i].integral=0;
        }
        s_c[i].duty = (int16_t)duty;
        motor_set_duty(i, s_c[i].duty);
        g_speed_duty[i] = s_c[i].duty;
    }
}

void speed_ctrl_enable(bool enable)
{
    s_enabled = enable;
    g_speed_loop_enabled = enable ? 1U : 0U;
    for (uint8_t i = 0U; i < 4U; i++) {
        s_c[i].integral = 0;
    }
}

void speed_ctrl_set_start_boost(bool enabled)
{
    s_start_boost = enabled;
}

bool speed_ctrl_is_enabled(void)
{
    return s_enabled;
}

void speed_ctrl_set_gains(int32_t kp_x100, int32_t ki_x100)
{
    s_kp_x100 = clamp32(kp_x100, 0, 5000);
    s_ki_x100 = clamp32(ki_x100, 0, 1000);
}

void speed_ctrl_get_gains(int32_t *kp_x100, int32_t *ki_x100)
{
    if (kp_x100 != NULL) { *kp_x100 = s_kp_x100; }
    if (ki_x100 != NULL) { *ki_x100 = s_ki_x100; }
}

void speed_ctrl_stop_all(void)
{
    for (uint8_t i = 0U; i < 4U; i++) {
        s_c[i].target = 0;
        s_c[i].integral = 0;
        s_c[i].duty = 0;
        g_speed_target[i] = 0;
        g_speed_duty[i] = 0;
    }
    motor_stop_all();
}

const speed_ctrl_t *speed_ctrl_get(uint8_t idx)
{
    return (idx < 4U) ? &s_c[idx] : NULL;
}
