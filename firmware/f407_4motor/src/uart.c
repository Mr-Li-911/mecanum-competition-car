#include <string.h>

#include "board_config.h"
#include "uart.h"
#include "clock.h"

#define RX_RING_SIZE 512U

typedef struct {
    uint8_t buf[RX_RING_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint32_t last_byte_tick;
    volatile uint32_t drop_count;
} uart_ring_t;

static uart_ring_t rings[UART_ID_COUNT];
static USART_TypeDef *const bases[UART_ID_COUNT] = {USART1, UART4, USART3, USART2};
static const IRQn_Type irqs[UART_ID_COUNT] = {USART1_IRQn, UART4_IRQn, USART3_IRQn, USART2_IRQn};

static void gpio_init(uart_id_t id)
{
    if (id == UART_ID_USART1) {
        RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
        GPIOA->MODER = (GPIOA->MODER & ~((3UL << 18U) | (3UL << 20U))) |
                       (2UL << 18U) | (2UL << 20U);
        GPIOA->OTYPER &= ~((1UL << 9U) | (1UL << 10U));
        GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~((3UL << 18U) | (3UL << 20U))) |
                         (2UL << 18U) | (2UL << 20U);
        GPIOA->PUPDR = (GPIOA->PUPDR & ~((3UL << 18U) | (3UL << 20U))) | (1UL << 20U);
        GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xFUL << 4U) | (0xFUL << 8U))) |
                        (7UL << 4U) | (7UL << 8U);
    } else if (id == UART_ID_UART4) {
        RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
        GPIOC->MODER = (GPIOC->MODER & ~((3UL << 20U) | (3UL << 22U))) |
                       (2UL << 20U) | (2UL << 22U);
        GPIOC->OTYPER &= ~((1UL << 10U) | (1UL << 11U));
        GPIOC->OSPEEDR = (GPIOC->OSPEEDR & ~((3UL << 20U) | (3UL << 22U))) |
                         (2UL << 20U) | (2UL << 22U);
        GPIOC->PUPDR = (GPIOC->PUPDR & ~((3UL << 20U) | (3UL << 22U))) | (1UL << 22U);
        GPIOC->AFR[1] = (GPIOC->AFR[1] & ~((0xFUL << 8U) | (0xFUL << 12U))) |
                        (8UL << 8U) | (8UL << 12U);
    } else if (id == UART_ID_USART2) {
        /* PD5=TX / PD6=RX, AF7. Scan engine ADL615H. */
        RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
        GPIOD->AFR[0] = (GPIOD->AFR[0] & ~((0xFUL << 20U) | (0xFUL << 24U))) |
                        (7UL << 20U) | (7UL << 24U);
        GPIOD->OTYPER &= ~((1UL << 5U) | (1UL << 6U));
        GPIOD->OSPEEDR = (GPIOD->OSPEEDR & ~((3UL << 10U) | (3UL << 12U))) |
                         (2UL << 10U) | (2UL << 12U);
        GPIOD->PUPDR = (GPIOD->PUPDR & ~((3UL << 10U) | (3UL << 12U))) | (1UL << 12U);
        GPIOD->MODER = (GPIOD->MODER & ~((3UL << 10U) | (3UL << 12U))) |
                       (2UL << 10U) | (2UL << 12U);
    } else if (id == UART_ID_USART3) {
        /* PD8/PD9 use AF7. PB10/PB11 belong to the IMU bus. */
        RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
        GPIOD->AFR[1] = (GPIOD->AFR[1] & ~0xFFUL) | 0x77UL;
        GPIOD->OTYPER &= ~((1UL << 8U) | (1UL << 9U));
        GPIOD->OSPEEDR = (GPIOD->OSPEEDR & ~(15UL << 16U)) | (10UL << 16U);
        GPIOD->PUPDR = (GPIOD->PUPDR & ~(15UL << 16U)) | (1UL << 18U);
        GPIOD->MODER = (GPIOD->MODER & ~(15UL << 16U)) | (10UL << 16U);
    }
}

static void irq_common(uart_id_t id)
{
    USART_TypeDef *port = bases[id];
    uart_ring_t *ring = &rings[id];
    const uint32_t status = port->SR;
    const uint32_t bad = USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE;

    if ((status & (USART_SR_RXNE | bad)) != 0U) {
        const uint8_t byte = (uint8_t)port->DR;
        if ((status & USART_SR_RXNE) != 0U) {
            const uint16_t next = (uint16_t)((ring->head + 1U) % RX_RING_SIZE);
            if (next != ring->tail) {
                ring->buf[ring->head] = byte;
                ring->head = next;
            } else {
                ring->drop_count++;
            }
            ring->last_byte_tick = millis();
        }
        if ((status & bad) != 0U) {
            ring->drop_count++;
        }
    }
}

void USART1_IRQHandler(void) { irq_common(UART_ID_USART1); }
void UART4_IRQHandler(void) { irq_common(UART_ID_UART4); }
void USART3_IRQHandler(void) { irq_common(UART_ID_USART3); }
void USART2_IRQHandler(void) { irq_common(UART_ID_USART2); }

void uart_init(uart_id_t id, uint32_t baud)
{
    if ((unsigned)id >= (unsigned)UART_ID_COUNT || baud == 0U) {
        return;
    }

    gpio_init(id);
    USART_TypeDef *port = bases[id];
    uint32_t pclk;
    if (id == UART_ID_USART1) {
        RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
        pclk = clock_apb2_hz();
    } else {
        if (id == UART_ID_UART4) RCC->APB1ENR |= RCC_APB1ENR_UART4EN;
        else if (id == UART_ID_USART2) RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
        else RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
        pclk = clock_apb1_hz();
    }

    port->CR1 = 0U;
    port->CR2 = 0U;
    port->CR3 = 0U;
    port->BRR = (pclk + baud / 2U) / baud;
    port->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    rings[id].head = 0U;
    rings[id].tail = 0U;
    rings[id].last_byte_tick = 0U;
    rings[id].drop_count = 0U;
    NVIC_SetPriority(irqs[id], 2U);
    NVIC_EnableIRQ(irqs[id]);
}

void uart_write(uart_id_t id, const uint8_t *data, uint32_t len)
{
    if ((unsigned)id >= (unsigned)UART_ID_COUNT || data == NULL) {
        return;
    }
    USART_TypeDef *port = bases[id];
    if ((port->CR1 & USART_CR1_UE) == 0U) {
        return; /* 未初始化的链路直接丢弃，避免阻塞启动。 */
    }
    for (uint32_t i = 0U; i < len; i++) {
        while ((port->SR & USART_SR_TXE) == 0U) {
        }
        port->DR = data[i];
    }
    while ((port->SR & USART_SR_TC) == 0U) {
    }
}

void uart_write_str(uart_id_t id, const char *text)
{
    if (text != NULL) {
        uart_write(id, (const uint8_t *)text, (uint32_t)strlen(text));
    }
}

bool uart_try_write_byte(uart_id_t id, uint8_t byte)
{
    if ((unsigned)id >= (unsigned)UART_ID_COUNT) { return false; }
    USART_TypeDef *port = bases[id];
    if ((port->CR1 & USART_CR1_UE) == 0U || (port->SR & USART_SR_TXE) == 0U) {
        return false;
    }
    port->DR = byte;
    return true;
}

bool uart_read_byte(uart_id_t id, uint8_t *out)
{
    if ((unsigned)id >= (unsigned)UART_ID_COUNT || out == NULL) {
        return false;
    }
    uart_ring_t *ring = &rings[id];
    if (ring->tail == ring->head) {
        return false;
    }
    *out = ring->buf[ring->tail];
    ring->tail = (uint16_t)((ring->tail + 1U) % RX_RING_SIZE);
    return true;
}

void uart_rx_clear(uart_id_t id)
{
    if ((unsigned)id >= (unsigned)UART_ID_COUNT) { return; }
    __disable_irq();
    rings[id].head = 0U;
    rings[id].tail = 0U;
    __enable_irq();
}

uint32_t uart_rx_last_tick(uart_id_t id)
{
    return (unsigned)id < (unsigned)UART_ID_COUNT ? rings[id].last_byte_tick : 0U;
}

uint32_t uart_rx_drop_count(uart_id_t id)
{
    return (unsigned)id < (unsigned)UART_ID_COUNT ? rings[id].drop_count : 0U;
}
