/**
 * servo.c -- three 50 Hz hobby-servo PWM channels
 */
#include "board_config.h"
#include "clock.h"
#include "servo_pwm.h"

static void gpio_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
    port->MODER = (port->MODER & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    port->OTYPER &= ~(1UL << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    port->PUPDR &= ~(3UL << (pin * 2U));
    if (pin < 8U) {
        port->AFR[0] = (port->AFR[0] & ~(0xFUL << (pin * 4U))) |
                       (af << (pin * 4U));
    } else {
        port->AFR[1] = (port->AFR[1] & ~(0xFUL << ((pin - 8U) * 4U))) |
                       (af << ((pin - 8U) * 4U));
    }
}

void servo_pwm_write(uint8_t idx, uint16_t pulse_us)
{
    switch (idx) {
    case SERVO_GIMBAL:  TIM9->CCR1 = pulse_us; break;
    case SERVO_STAGE:   TIM11->CCR1 = pulse_us; break;
    case SERVO_GRIPPER: TIM12->CCR1 = pulse_us; break;
    }
}

static void timer_base_init_hz(TIM_TypeDef *tim, uint32_t pclk_hz)
{
    tim->CR1 = 0U;
    /* APB timers run at twice PCLK when the APB prescaler is not 1. */
    uint32_t timer_hz = pclk_hz;
    if (timer_hz != clock_sysclk_hz()) timer_hz *= 2U;
    tim->PSC = timer_hz / 1000000U - 1U;
    tim->ARR = 20000U - 1U;
    tim->CNT = 0U;
}

static void timer_base_init(TIM_TypeDef *tim)
{
    timer_base_init_hz(tim, clock_apb2_hz());
}

static void timer_base_init_apb1(TIM_TypeDef *tim)
{
    timer_base_init_hz(tim, clock_apb1_hz());
}

void servo_pwm_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOEEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM9EN | RCC_APB2ENR_TIM11EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM12EN;

    /* PE5 = TIM9_CH1 AF3, PB9 = TIM11_CH1 AF3, PB14 = TIM12_CH1 AF9. */
    gpio_af(GPIOE, 5U, 3U);
    gpio_af(GPIOB, 9U, 3U);
    gpio_af(GPIOB, 14U, 9U);

    timer_base_init(TIM9);
    TIM9->CCMR1 = TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1;
    TIM9->CCER = TIM_CCER_CC1E;
    TIM9->CCR1 = 0U;
    TIM9->EGR = TIM_EGR_UG;
    TIM9->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    timer_base_init(TIM11);
    TIM11->CCMR1 = TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1;
    TIM11->CCER = TIM_CCER_CC1E;
    TIM11->CCR1 = 0U;
    TIM11->EGR = TIM_EGR_UG;
    TIM11->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    /* Gripper servo: PB14 / TIM12_CH1. */
    timer_base_init_apb1(TIM12);
    TIM12->CCMR1 = TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1;
    TIM12->CCER = TIM_CCER_CC1E;
    TIM12->CCR1 = 0U;
    TIM12->EGR = TIM_EGR_UG;
    TIM12->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}
