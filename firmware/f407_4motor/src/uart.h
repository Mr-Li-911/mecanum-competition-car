/**
 * uart.h -- USART1/USART2 抽象层（业务代码不直接碰寄存器）
 *
 * 映射关系由 board_config.h 的 ZDT_UART_SEL / CONSOLE_UART_SEL 在编译期决定：
 *   UART_SEL_USART1 -> PA9=TX / PA10=RX，AF7，APB2(84MHz)
 *   UART_SEL_USART2 -> PA2=TX / PA3=RX， AF7，APB1(42MHz)
 *   UART_SEL_UART4  -> PC10=TX / PC11=RX，AF8，APB1(42MHz)
 * UART 默认为 115200 8N1 + RXNE 中断 + 环形缓冲。
 */
#ifndef UART_H
#define UART_H

#include <stdint.h>
#include <stdbool.h>

#include "board_config.h"

typedef enum {
    UART_ID_USART1 = 0,
    UART_ID_USART2 = 1,
    UART_ID_UART4  = 2,     /* PC10=TX / PC11=RX，AF8，APB1(42MHz) */
    UART_ID_USART3 = 3,     /* PD8=TX / PD9=RX, AF7, K230 */
    UART_ID_COUNT  = 4
} uart_id_t;

/* 编译期把"逻辑链路"映射到具体 USART */
#if ZDT_UART_SEL == UART_SEL_USART1
#define ZDT_UART        UART_ID_USART1
#elif ZDT_UART_SEL == UART_SEL_USART2
#define ZDT_UART        UART_ID_USART2
#elif ZDT_UART_SEL == UART_SEL_UART4
#define ZDT_UART        UART_ID_UART4
#else
#error "ZDT_UART_SEL 非法"
#endif

#if CONSOLE_UART_SEL == UART_SEL_USART1
#define CONSOLE_UART    UART_ID_USART1
#elif CONSOLE_UART_SEL == UART_SEL_USART2
#define CONSOLE_UART    UART_ID_USART2
#elif CONSOLE_UART_SEL == UART_SEL_UART4
#define CONSOLE_UART    UART_ID_UART4
#else
#error "CONSOLE_UART_SEL 非法"
#endif

/** 初始化指定 UART（引脚/时钟/BRR/中断）。baud 一般传 BOARD_UART_BAUD。 */
void uart_init(uart_id_t id, uint32_t baud);

/** 阻塞发送一段数据，返回前等待 TC（发送完成）。 */
void uart_write(uart_id_t id, const uint8_t *data, uint32_t len);

/** 阻塞发送以 '\0' 结尾的字符串。 */
void uart_write_str(uart_id_t id, const char *text);

/** 从 RX 环形缓冲取一个字节；true=取到，false=空。 */
bool uart_read_byte(uart_id_t id, uint8_t *out);

/** 最近一个字节的接收时刻（ms），用于"空闲 3ms 断帧"。 */
uint32_t uart_rx_last_tick(uart_id_t id);

/** RX 环形缓冲溢出/错误计数（诊断用）。 */
uint32_t uart_rx_drop_count(uart_id_t id);

/** RS485 DE 引脚初始化（RS485_DE_ENABLE=0 时为空操作）。 */
void rs485_de_init(void);

/** ZDT 链路发送前：拉高 DE（若使能）并等待收发器使能。 */
void zdt_link_tx_begin(void);

/** ZDT 链路发送后：保证 TC 后留一个字符时间，再拉低 DE（若使能）。 */
void zdt_link_tx_end(void);

#endif /* UART_H */
