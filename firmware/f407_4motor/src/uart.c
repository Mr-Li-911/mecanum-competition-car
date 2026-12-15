/**
 * uart.c -- USART1/USART2 抽象层实现
 *
 * - 引脚/时钟/中断向量按 UART_ID 查表，不再散落在业务代码里；
 * - BRR 按实际 APB 时钟计算：USART1 在 APB2(84MHz)，USART2 在 APB1(42MHz)；
 * - 接收：RXNE 中断 + 环形缓冲，溢出计数；错误标志读 DR 清除；
 * - RS485 DE（可选）：PB0 推挽，发送前拉高、发完留一个字符时间再拉低。
 */
#include <string.h>

#include "board_config.h"
#include "uart.h"
#include "clock.h"

#define UART_RX_RING_SIZE   512U

typedef struct {
    uint8_t  buf[UART_RX_RING_SIZE];
    volatile uint16_t head;             /* 中断写 */
    volatile uint16_t tail;             /* 主循环读 */
    volatile uint32_t last_byte_tick;   /* 最近一个字节到达的 ms */
    volatile uint32_t drop_count;       /* 溢出/错误计数 */
} uart_ring_t;

static uart_ring_t s_rings[UART_ID_COUNT];

static USART_TypeDef *const s_uart_base[UART_ID_COUNT] = { USART1, USART2, UART4, USART3 };
static const IRQn_Type      s_uart_irq[UART_ID_COUNT]  = { USART1_IRQn, USART2_IRQn, UART4_IRQn, USART3_IRQn };

/* ============================================================================
 * GPIO 复用配置（AF7）
 * ==========================================================================*/
static void uart_gpio_init(uart_id_t id)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;

    if (id == UART_ID_USART1) {
        /* PA9 = USART1_TX, PA10 = USART1_RX，AF7 */
        GPIOA->MODER = (GPIOA->MODER &
                        ~((3UL << (9U * 2U)) | (3UL << (10U * 2U)))) |
                       (2UL << (9U * 2U)) | (2UL << (10U * 2U));
        GPIOA->OTYPER &= ~((1UL << 9U) | (1UL << 10U));
        GPIOA->OSPEEDR = (GPIOA->OSPEEDR &
                          ~((3UL << (9U * 2U)) | (3UL << (10U * 2U)))) |
                         (2UL << (9U * 2U)) | (2UL << (10U * 2U));
        /* RX 上拉，避免悬空收到杂字节；TX 无上下拉 */
        GPIOA->PUPDR = (GPIOA->PUPDR &
                        ~((3UL << (9U * 2U)) | (3UL << (10U * 2U)))) |
                       (1UL << (10U * 2U));
        /* AFR[1] 管 PA8..PA15，每个引脚 4bit：PA9 -> bit4..7，PA10 -> bit8..11 */
        GPIOA->AFR[1] = (GPIOA->AFR[1] &
                         ~((0xFUL << ((9U - 8U) * 4U)) | (0xFUL << ((10U - 8U) * 4U)))) |
                        (7UL << ((9U - 8U) * 4U)) | (7UL << ((10U - 8U) * 4U));
    } else if (id == UART_ID_UART4) {
        /* PC10 = UART4_TX, PC11 = UART4_RX，AF8（左排针，避开摄像头占用的 PA9/PA10） */
        RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
        GPIOC->MODER = (GPIOC->MODER &
                        ~((3UL << (10U * 2U)) | (3UL << (11U * 2U)))) |
                       (2UL << (10U * 2U)) | (2UL << (11U * 2U));
        GPIOC->OTYPER &= ~((1UL << 10U) | (1UL << 11U));
        GPIOC->OSPEEDR = (GPIOC->OSPEEDR &
                          ~((3UL << (10U * 2U)) | (3UL << (11U * 2U)))) |
                         (2UL << (10U * 2U)) | (2UL << (11U * 2U));
        GPIOC->PUPDR = (GPIOC->PUPDR &
                        ~((3UL << (10U * 2U)) | (3UL << (11U * 2U)))) |
                       (1UL << (11U * 2U));
        /* AFR[1] 管 PC8..PC15：PC10 -> bit8..11，PC11 -> bit12..15，AF8 */
        GPIOC->AFR[1] = (GPIOC->AFR[1] &
                         ~((0xFUL << ((10U - 8U) * 4U)) | (0xFUL << ((11U - 8U) * 4U)))) |
                        (8UL << ((10U - 8U) * 4U)) | (8UL << ((11U - 8U) * 4U));
    } else if (id == UART_ID_USART3) {
        /* USART3 AF7 on PD8/PD9. PB10/PB11 are the IMU bus. */
        RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
        GPIOD->AFR[1] = (GPIOD->AFR[1] & ~0xffUL) | 0x77UL;
        GPIOD->OTYPER &= ~((1UL << 8) | (1UL << 9));
        GPIOD->OSPEEDR = (GPIOD->OSPEEDR & ~(15UL << 16)) | (10UL << 16);
        GPIOD->PUPDR = (GPIOD->PUPDR & ~(15UL << 16)) | (1UL << 18);
        GPIOD->MODER = (GPIOD->MODER & ~(15UL << 16)) | (10UL << 16);
    } else {
        /* PA2 = USART2_TX, PA3 = USART2_RX，AF7 */
        GPIOA->MODER = (GPIOA->MODER &
                        ~((3UL << (2U * 2U)) | (3UL << (3U * 2U)))) |
                       (2UL << (2U * 2U)) | (2UL << (3U * 2U));
        GPIOA->OTYPER &= ~((1UL << 2U) | (1UL << 3U));
        GPIOA->OSPEEDR = (GPIOA->OSPEEDR &
                          ~((3UL << (2U * 2U)) | (3UL << (3U * 2U)))) |
                         (2UL << (2U * 2U)) | (2UL << (3U * 2U));
        GPIOA->PUPDR = (GPIOA->PUPDR &
                        ~((3UL << (2U * 2U)) | (3UL << (3U * 2U)))) |
                       (1UL << (3U * 2U));
        /* AFR[0] 管 PA0..PA7：PA2 -> bit8..11，PA3 -> bit12..15 */
        GPIOA->AFR[0] = (GPIOA->AFR[0] &
                         ~((0xFUL << (2U * 4U)) | (0xFUL << (3U * 4U)))) |
                        (7UL << (2U * 4U)) | (7UL << (3U * 4U));
    }
}

/* ============================================================================
 * 中断处理
 * ==========================================================================*/
static void uart_irq_common(uart_id_t id)
{
    USART_TypeDef *u = s_uart_base[id];
    uart_ring_t *r = &s_rings[id];
    uint32_t sr = u->SR;

    /* RXNE / ORE / FE / NE / PE 都通过"读 SR 后读 DR"清除；DR 只读一次，避免误吞后续字节 */
    if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U) {
        uint8_t b = (uint8_t)u->DR;

        if ((sr & USART_SR_RXNE) != 0U) {
            uint16_t next = (uint16_t)((r->head + 1U) % UART_RX_RING_SIZE);
            if (next != r->tail) {
                r->buf[r->head] = b;
                r->head = next;
            } else {
                r->drop_count++;
            }
            r->last_byte_tick = millis();
        }
        if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U) {
            r->drop_count++;
        }
    }
}

void USART1_IRQHandler(void)
{
    uart_irq_common(UART_ID_USART1);
}

void USART2_IRQHandler(void)
{
    uart_irq_common(UART_ID_USART2);
}

void USART3_IRQHandler(void)
{
    uart_irq_common(UART_ID_USART3);
}

void UART4_IRQHandler(void)
{
    uart_irq_common(UART_ID_UART4);
}

/* ============================================================================
 * 公共接口
 * ==========================================================================*/
void uart_init(uart_id_t id, uint32_t baud)
{
    if ((unsigned)id >= (unsigned)UART_ID_COUNT || baud == 0U) {
        return;
    }

    uart_gpio_init(id);

    USART_TypeDef *u = s_uart_base[id];
    uint32_t pclk;

    if (id == UART_ID_USART1) {
        RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
        pclk = clock_apb2_hz();
    } else if (id == UART_ID_UART4) {
        RCC->APB1ENR |= RCC_APB1ENR_UART4EN;
        pclk = clock_apb1_hz();
    } else if (id == UART_ID_USART3) {
        RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
        pclk = clock_apb1_hz();
    } else {
        RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
        pclk = clock_apb1_hz();
    }

    u->CR1 = 0U;
    u->CR2 = 0U;
    u->CR3 = 0U;

    /* OVER8=0 时 USARTDIV = pclk/(16*baud)，BRR = round(pclk/baud) */
    u->BRR = (pclk + (baud / 2U)) / baud;

    /* 8N1：CR1 的 M=0(8bit)、PCE=0(无校验)、OVER8=0；等待 TXE/TC 用 SR 查询 */
    u->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    s_rings[id].head = 0U;
    s_rings[id].tail = 0U;
    s_rings[id].drop_count = 0U;
    s_rings[id].last_byte_tick = 0U;

    NVIC_SetPriority(s_uart_irq[id], 2U);
    NVIC_EnableIRQ(s_uart_irq[id]);
}

void uart_write(uart_id_t id, const uint8_t *data, uint32_t len)
{
    if ((unsigned)id >= (unsigned)UART_ID_COUNT || data == NULL) {
        return;
    }
    USART_TypeDef *u = s_uart_base[id];
    if ((u->CR1 & USART_CR1_UE) == 0U) {
        return;     /* UART 尚未初始化，直接丢弃，避免死循环 */
    }
    for (uint32_t i = 0U; i < len; i++) {
        while ((u->SR & USART_SR_TXE) == 0U) {
            /* 等发送数据寄存器空 */
        }
        u->DR = data[i];
    }
    while ((u->SR & USART_SR_TC) == 0U) {
        /* 等最后一个字节完全移出（RS485 DE 切换前必须） */
    }
}

void uart_write_str(uart_id_t id, const char *text)
{
    if (text == NULL) {
        return;
    }
    uart_write(id, (const uint8_t *)text, (uint32_t)strlen(text));
}

bool uart_read_byte(uart_id_t id, uint8_t *out)
{
    if ((unsigned)id >= (unsigned)UART_ID_COUNT || out == NULL) {
        return false;
    }
    uart_ring_t *r = &s_rings[id];
    if (r->tail == r->head) {
        return false;
    }
    *out = r->buf[r->tail];
    r->tail = (uint16_t)((r->tail + 1U) % UART_RX_RING_SIZE);
    return true;
}

uint32_t uart_rx_last_tick(uart_id_t id)
{
    if ((unsigned)id >= (unsigned)UART_ID_COUNT) {
        return 0U;
    }
    return s_rings[id].last_byte_tick;
}

uint32_t uart_rx_drop_count(uart_id_t id)
{
    if ((unsigned)id >= (unsigned)UART_ID_COUNT) {
        return 0U;
    }
    return s_rings[id].drop_count;
}

/* ============================================================================
 * RS485 DE / RE 方向控制（可选，默认关闭）
 * ==========================================================================*/
void rs485_de_init(void)
{
#if RS485_DE_ENABLE
    RCC->AHB1ENR |= RS485_DE_GPIO_CLK_BIT;
    RS485_DE_GPIO_PORT->MODER = (RS485_DE_GPIO_PORT->MODER &
                                  ~(3UL << (RS485_DE_GPIO_PIN * 2U))) |
                                 (1UL << (RS485_DE_GPIO_PIN * 2U));   /* 通用推挽输出 */
    RS485_DE_GPIO_PORT->OTYPER &= ~(1UL << RS485_DE_GPIO_PIN);
    RS485_DE_GPIO_PORT->OSPEEDR = (RS485_DE_GPIO_PORT->OSPEEDR &
                                    ~(3UL << (RS485_DE_GPIO_PIN * 2U))) |
                                   (2UL << (RS485_DE_GPIO_PIN * 2U));
    RS485_DE_GPIO_PORT->PUPDR &= ~(3UL << (RS485_DE_GPIO_PIN * 2U));
    /* 默认接收态：DE/RE 低 */
    RS485_DE_GPIO_PORT->BSRR = (1UL << (RS485_DE_GPIO_PIN + 16U));
#else
    /* 用户模块多半为自动收发，无需方向控制 */
#endif
}

void zdt_link_tx_begin(void)
{
#if RS485_DE_ENABLE
    RS485_DE_GPIO_PORT->BSRR = (1UL << RS485_DE_GPIO_PIN);
    delay_us(RS485_DE_SETTLE_US);
#else
    /* 空操作 */
#endif
}

void zdt_link_tx_end(void)
{
#if RS485_DE_ENABLE
    delay_us(RS485_TX_GAP_US);      /* uart_write 已等待 TC，这里再留一个字符时间 */
    RS485_DE_GPIO_PORT->BSRR = (1UL << (RS485_DE_GPIO_PIN + 16U));
#else
    /* 空操作 */
#endif
}
