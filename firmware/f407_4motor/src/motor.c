/**
 * motor.c -- 4 路直流电机 PWM 正反转控制（AT8236 / YB-MNT03）
 *
 * 按用户实际接线（见 双MNT03接线图）：
 *
 *   板1（电机1、2）  TIM3
 *     电机1：IN1 = PA6 (TIM3_CH1)   IN2 = PA7 (TIM3_CH2)
 *     电机2：IN1 = PB0 (TIM3_CH3)   IN2 = PB1 (TIM3_CH4)
 *
 *   板2（电机3、4）  TIM1
 *     电机3：IN1 = PE9  (TIM1_CH1)  IN2 = PE11 (TIM1_CH2)
 *     电机4：IN1 = PE13 (TIM1_CH3)  IN2 = PE14 (TIM1_CH4)
 *
 * 控制方式（正反双向调速，sign-magnitude）：
 *   正转：IN1 = PWM(占空比 d)，IN2 = 0
 *   反转：IN1 = 0，IN2 = PWM(占空比 d)
 *   释放：IN1 = 0，IN2 = 0（滑行）
 *   刹车：IN1 = 1，IN2 = 1
 *   正常停车统一使用刹车；motor_set_duty 低于死区仍为释放，便于控制环换向。
 *
 * AT8236 真值表：
 *   IN1=H IN2=L -> 正转      IN1=L IN2=H -> 反转
 *   IN1=H IN2=H -> 刹车      IN1=L IN2=L -> 滑行
 *
 * PWM 频率：TIM3(84MHz) ARR=4199 -> 20kHz；TIM1(168MHz) ARR=8399 -> 20kHz
 */
#include "board_config.h"
#include "motor.h"
#include "clock.h"
#include "log.h"

/* 遥测：供 SWD 调试口读取（不要改成 static） */
volatile int16_t g_motor_duty[MOTOR_COUNT];

typedef struct {
    TIM_TypeDef *tim;
    uint8_t      ch_in1;      /* IN1 通道号 1..4 */
    uint8_t      ch_in2;      /* IN2 通道号 1..4 */
    uint32_t     arr;         /* 该定时器的 ARR */
    int16_t      duty;
    bool         reversed;
} motor_ctx_t;

/* reversed = true 表示该电机安装方向相反（正转指令实际输出反向 PWM）。
 * ★ 当前全部为 false，表示四个电机物理方向一致。
 *   如需单独修正某个轮子，控制台命令：i <1~4> */
static motor_ctx_t s_m[MOTOR_COUNT] = {
    { TIM3, 1U, 2U, 4199U, 0, false },   /* 电机1 = ① 左前 */
    { TIM3, 3U, 4U, 4199U, 0, false },   /* 电机2 = ② 右前 */
    { TIM1, 1U, 2U, 8399U, 0, false },   /* 电机3 = ③ 右后 */
    { TIM1, 3U, 4U, 8399U, 0, false },   /* 电机4 = ④ 左后 */
};

static void set_ccr(TIM_TypeDef *tim, uint8_t ch, uint32_t val)
{
    switch (ch) {
    case 1U: tim->CCR1 = val; break;
    case 2U: tim->CCR2 = val; break;
    case 3U: tim->CCR3 = val; break;
    case 4U: tim->CCR4 = val; break;
    default: break;
    }
}

static void gpio_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
    port->MODER = (port->MODER & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    port->OTYPER &= ~(1UL << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3UL << (pin * 2U))) | (3UL << (pin * 2U));
    port->PUPDR &= ~(3UL << (pin * 2U));
    if (pin < 8U) {
        port->AFR[0] = (port->AFR[0] & ~(0xFUL << (pin * 4U))) | (af << (pin * 4U));
    } else {
        port->AFR[1] = (port->AFR[1] & ~(0xFUL << ((pin - 8U) * 4U))) |
                       (af << ((pin - 8U) * 4U));
    }
}

void motor_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOEEN;

    /* ---- 板1：TIM3 CH1-4 -> PA6/PA7/PB0/PB1，AF2 ---- */
    gpio_af(GPIOA, 6U, 2U);
    gpio_af(GPIOA, 7U, 2U);
    gpio_af(GPIOB, 0U, 2U);
    gpio_af(GPIOB, 1U, 2U);

    /* ---- 板2：TIM1 CH1-4 -> PE9/PE11/PE13/PE14，AF1 ---- */
    gpio_af(GPIOE, 9U, 1U);
    gpio_af(GPIOE, 11U, 1U);
    gpio_af(GPIOE, 13U, 1U);
    gpio_af(GPIOE, 14U, 1U);

    /* ---- TIM3：84MHz / (4199+1) = 20kHz ---- */
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    TIM3->CR1 = 0U;
    TIM3->PSC = 0U;
    TIM3->ARR = 4199U;
    TIM3->CNT = 0U;
    TIM3->CCMR1 = (6UL << 4) | (1UL << 3) | (6UL << 12) | (1UL << 11);
    TIM3->CCMR2 = (6UL << 4) | (1UL << 3) | (6UL << 12) | (1UL << 11);
    TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM3->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
    TIM3->CCR1 = 0U; TIM3->CCR2 = 0U; TIM3->CCR3 = 0U; TIM3->CCR4 = 0U;

    /* ---- TIM1：168MHz / (8399+1) = 20kHz（高级定时器需使能 MOE）---- */
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    TIM1->CR1 = 0U;
    TIM1->PSC = 0U;
    TIM1->ARR = 8399U;
    TIM1->CNT = 0U;
    TIM1->CCMR1 = (6UL << 4) | (1UL << 3) | (6UL << 12) | (1UL << 11);
    TIM1->CCMR2 = (6UL << 4) | (1UL << 3) | (6UL << 12) | (1UL << 11);
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM1->BDTR = TIM_BDTR_MOE;            /* 主输出使能，必须置位 */
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
    TIM1->CCR1 = 0U; TIM1->CCR2 = 0U; TIM1->CCR3 = 0U; TIM1->CCR4 = 0U;

    motor_stop_all();
}

void motor_set_duty(uint8_t idx, int16_t duty)
{
    if (idx >= MOTOR_COUNT) {
        return;
    }
    if (duty > MOTOR_DUTY_MAX) {
        duty = MOTOR_DUTY_MAX;
    }
    if (duty < -MOTOR_DUTY_MAX) {
        duty = -MOTOR_DUTY_MAX;
    }
    if (s_m[idx].reversed) {
        duty = (int16_t)(-duty);
    }

    motor_ctx_t *m = &s_m[idx];
    int32_t mag = (duty >= 0) ? duty : -(int32_t)duty;
    uint32_t ccr = (m->arr * (uint32_t)mag) / (uint32_t)MOTOR_DUTY_MAX;

    if (mag < MOTOR_DEADBAND) {
        /* 停止：两路都 0 -> 滑行 */
        set_ccr(m->tim, m->ch_in1, 0U);
        set_ccr(m->tim, m->ch_in2, 0U);
        m->duty = 0;
        g_motor_duty[idx] = 0;
        return;
    }

    if (duty > 0) {
        /* 正转：IN1=PWM，IN2=0 */
        set_ccr(m->tim, m->ch_in1, ccr);
        set_ccr(m->tim, m->ch_in2, 0U);
    } else {
        /* 反转：IN1=0，IN2=PWM */
        set_ccr(m->tim, m->ch_in1, 0U);
        set_ccr(m->tim, m->ch_in2, ccr);
    }
    m->duty = duty;
    g_motor_duty[idx] = duty;
}

int16_t motor_get_duty(uint8_t idx)
{
    return (idx < MOTOR_COUNT) ? s_m[idx].duty : 0;
}

void motor_stop_all(void)
{
    motor_brake_all();
}

void motor_brake(uint8_t idx)
{
    if (idx >= MOTOR_COUNT) return;
    motor_ctx_t *m = &s_m[idx];
    set_ccr(m->tim, m->ch_in1, m->arr);   /* IN1=H */
    set_ccr(m->tim, m->ch_in2, m->arr);   /* IN2=H -> 刹车 */
    m->duty = 0;
    g_motor_duty[idx] = 0;
}

void motor_brake_all(void)
{
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) motor_brake(i);
}

void motor_set_reversed(uint8_t idx, bool reversed)
{
    if (idx < MOTOR_COUNT) {
        s_m[idx].reversed = reversed;
        motor_set_duty(idx, s_m[idx].duty);
    }
}

bool motor_get_reversed(uint8_t idx)
{
    return (idx < MOTOR_COUNT) ? s_m[idx].reversed : false;
}
