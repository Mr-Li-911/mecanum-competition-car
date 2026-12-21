#include "panel.h"
#include "board_config.h"
#include "clock.h"

/* PC13 板载 LED，低电平点亮。 */
void led_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    GPIOC->MODER = (GPIOC->MODER & ~(3UL << 26U)) | (1UL << 26U);
    GPIOC->OTYPER &= ~(1UL << 13U);
    GPIOC->OSPEEDR = (GPIOC->OSPEEDR & ~(3UL << 26U)) | (1UL << 26U);
    GPIOC->PUPDR &= ~(3UL << 26U);
    GPIOC->BSRR = 1UL << 13U;
}

/* PE2: normally open button to GND. PE3: 16-pixel WS2812 data input. */
void panel_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
    GPIOE->BSRR = GPIO_BSRR_BR3;
    GPIOE->OTYPER &= ~GPIO_OTYPER_OT_3;
    GPIOE->OSPEEDR |= GPIO_OSPEEDR_OSPEED3;
    GPIOE->PUPDR = (GPIOE->PUPDR & ~(GPIO_PUPDR_PUPDR2 | GPIO_PUPDR_PUPDR3)) |
                   GPIO_PUPDR_PUPDR2_0;
    GPIOE->MODER = (GPIOE->MODER & ~(GPIO_MODER_MODER2 | GPIO_MODER_MODER3)) |
                   GPIO_MODER_MODER3_0;
}

/* 168 MHz core, 800 kbit/s. Send one pixel per critical section (~30 us)
 * so a UART byte arriving at 115200 baud can be serviced between pixels. */
static void ring_frame(bool on)
{
    enum { PIXELS = 16, BIT_CYCLES = 210, ZERO_HIGH = 52, ONE_HIGH = 113 };
    const uint32_t grb = on ? 0x101010U : 0U;
    const uint32_t mask = __get_PRIMASK();
    for (unsigned pixel = 0; pixel < PIXELS; ++pixel) {
        __disable_irq();
        for (uint32_t bit = 1U << 23; bit; bit >>= 1) {
            const uint32_t high = (grb & bit) ? ONE_HIGH : ZERO_HIGH;
            const uint32_t start = DWT->CYCCNT;
            GPIOE->BSRR = GPIO_BSRR_BS3;
            while (DWT->CYCCNT - start < high) {}
            GPIOE->BSRR = GPIO_BSRR_BR3;
            while (DWT->CYCCNT - start < BIT_CYCLES - 16U) {}
        }
        __set_PRIMASK(mask);
    }
}

/* Send a black frame on boot to clear a separately powered ring. Leave
 * PE3 low between frames for the latch, including after a quick cancel. */
void ring_poll(bool on)
{
    static bool requested;
    static unsigned remaining = 3;
    static uint32_t last_frame;
    if (requested != on) {
        requested = on;
        remaining = 3;
    }
    if (!remaining || millis() - last_frame < 2U) return;
    if (clock_sysclk_hz() != 168000000U || !(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) ||
        !(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk)) return;
    ring_frame(on);
    last_frame = millis();
    --remaining;
}

void led_poll(bool ready, bool fault)
{
    static bool on;
    const uint32_t interval = fault ? 125U : 500U;
    const bool want = (!fault && ready) || ((millis() / interval) & 1U) != 0U;
    if (want != on) {
        on = want;
        GPIOC->BSRR = on ? (1UL << 29U) : (1UL << 13U);
    }
}
