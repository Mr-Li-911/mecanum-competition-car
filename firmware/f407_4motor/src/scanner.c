#include "scanner.h"

#include "competition.h"
#include "uart.h"

static char line[24];
static unsigned used;

void scanner_init(void)
{
    used = 0U;
    /* ADL615H continuous-output mode: 9600 8N1 on USART2. */
    uart_init(SCAN_UART, 9600U);
}

void scanner_poll(void)
{
    uint8_t byte;
    for (unsigned i = 0U; i < 32U && uart_read_byte(SCAN_UART, &byte); ++i) {
        if (!competition_scan_pending()) {
            used = 0U;
            continue;
        }
        if (byte == '\r' || byte == '\n') {
            if (used) {
                line[used] = 0;
                competition_receive(line);
                used = 0U;
            }
        } else if (byte >= 0x20U && byte <= 0x7eU &&
                   used < sizeof(line) - 1U) {
            line[used++] = (char)byte;
        } else {
            used = 0U;
        }
    }
}
