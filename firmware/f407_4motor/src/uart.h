/** 三条固定串口链路：USART1 控制台、USART3 K230、UART4 X42S。 */
#ifndef UART_H
#define UART_H

#include <stdbool.h>
#include <stdint.h>

#include "board_config.h"

typedef enum {
    UART_ID_USART1 = 0,  /* PA9/PA10，蓝牙桥与命令行 */
    UART_ID_UART4 = 1,   /* PC10/PC11，X42S 自动收发 RS485 */
    UART_ID_USART3 = 2,  /* PD8/PD9，K230 */
    UART_ID_USART2 = 3,  /* PD5=TX / PD6=RX, ADL615H scan engine */
    UART_ID_COUNT = 4
} uart_id_t;

#define CONSOLE_UART UART_ID_USART1
#define K230_UART UART_ID_USART3
#define ZDT_UART UART_ID_UART4
#define SCAN_UART UART_ID_USART2

/** 初始化引脚、波特率和接收环形缓冲。 */
void uart_init(uart_id_t id, uint32_t baud);

/** 阻塞发送，返回前等待最后一个字节完全移出。 */
void uart_write(uart_id_t id, const uint8_t *data, uint32_t len);
void uart_write_str(uart_id_t id, const char *text);
/** Best-effort single-byte transmit. Returns false when TXE is not ready. */
bool uart_try_write_byte(uart_id_t id, uint8_t byte);

/** 从接收环形缓冲取一个字节，缓冲空时返回 false。 */
bool uart_read_byte(uart_id_t id, uint8_t *out);
/** Discard all bytes already received on this UART. */
void uart_rx_clear(uart_id_t id);

/** 最近一个字节的接收时刻（ms），用于 UART 空闲断帧。 */
uint32_t uart_rx_last_tick(uart_id_t id);

/** 接收溢出或帧错误计数。 */
uint32_t uart_rx_drop_count(uart_id_t id);

#endif
