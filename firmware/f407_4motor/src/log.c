/**
 * log.c -- 控制台日志实现（newlib-nano vsnprintf，整型格式）
 */
#include <stdarg.h>
#include <stdio.h>
#include "board_config.h"
#include "uart.h"
#include "log.h"

#define LOG_LINE_BUF    192U

void log_raw(const char *text, uint32_t len)
{
    if (text == NULL || len == 0U) {
        return;
    }
    uart_write(CONSOLE_UART, (const uint8_t *)text, len);
}

void log_printf(const char *fmt, ...)
{
    char buf[LOG_LINE_BUF];
    va_list ap;

    if (fmt == NULL) {
        return;
    }

    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n <= 0) {
        return;
    }
    if ((size_t)n >= sizeof(buf)) {
        n = (int)(sizeof(buf) - 1U);    /* 截断保护 */
    }
    log_raw(buf, (uint32_t)n);
}
