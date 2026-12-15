/**
 * log.c -- 控制台日志实现（newlib-nano vsnprintf，整型格式）
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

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

void log_hex(const char *tag, const uint8_t *data, uint16_t len)
{
    char buf[LOG_LINE_BUF];
    size_t n = 0U;

    if (data == NULL) {
        return;
    }

    if (tag != NULL) {
        size_t tag_len = strlen(tag);
        if (tag_len >= sizeof(buf) - 4U) {
            tag_len = sizeof(buf) - 4U;
        }
        memcpy(buf, tag, tag_len);
        n = tag_len;
    }

    for (uint16_t i = 0U; i < len; i++) {
        if (n + 8U >= sizeof(buf)) {
            break;                      /* 行太长时截断，避免溢出 */
        }
        n += (size_t)snprintf(&buf[n], sizeof(buf) - n, " %02X", (unsigned)data[i]);
    }

    if (n + 2U < sizeof(buf)) {
        buf[n++] = '\r';
        buf[n++] = '\n';
    }
    log_raw(buf, (uint32_t)n);
}
