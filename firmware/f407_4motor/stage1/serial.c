/* USART1 is shared by the QR bridge and the diagnostic console. */
#include "stage.h"
#include "clock.h"
#include "competition.h"
#include "uart.h"
#include <string.h>

static char line[64];
static unsigned used;
static bool discard;
static uint32_t drops;

void stage_serial_init(void)
{
    used = 0;
    discard = false;
    drops = uart_rx_drop_count(CONSOLE_UART);
    /* ADL615H scan engine: TTL-232, 9600 8N1. */
    uart_init(SCAN_UART, 9600U);
}

static void receive_line(void)
{
    if (!strcmp(line, "S") || !strcmp(line, "s") || !strcmp(line, "~X") ||
        !strcmp(line, "pstop") || !strcmp(line, "r11 stop")) {
        stage_stop(millis());
    } else if (!strncmp(line, "@QR ", 4) && stage_phase() == READ_QR) {
        competition_receive(line);
    } else if (!strcmp(line, "qr")) {
        competition_report();
    } else if (!strcmp(line, "mission") || !strcmp(line, "mis") ||
               !strcmp(line, "t") || !strcmp(line, "r11?")) {
        stage_report(millis());
    }
}

/* ADL615H: bytes -> line -> competition_receive. CR or LF terminates a line. */
static void scan_engine_poll(void)
{
    static char scan_line[24];
    static unsigned scan_pos;
    uint8_t b;
    for (unsigned i = 0; i < 32 && uart_read_byte(SCAN_UART, &b); ++i) {
        if (b == '\r' || b == '\n') {
            if (scan_pos) {
                scan_line[scan_pos] = 0;
                competition_receive(scan_line);
                scan_pos = 0;
            }
        } else if (scan_pos < sizeof(scan_line) - 1U) {
            scan_line[scan_pos++] = (char)b;
        } else {
            scan_pos = 0;
        }
    }
}

void stage_serial_poll(void)
{
    /* ADL615H 连续模式：模块自己一直扫，这里只负责收行。
     * competition_receive 在 waiting=false 之后会拒绝新码，所以收到一张就停。 */
    scan_engine_poll();
    uint8_t c;
    for (unsigned i = 0; i < 128 && uart_read_byte(CONSOLE_UART, &c); ++i) {
        uint32_t count = uart_rx_drop_count(CONSOLE_UART);
        if (count != drops) {
            drops = count;
            discard = true;
        }
        if (c == '\r' || c == '\n') {
            if (used && !discard) {
                line[used] = 0;
                receive_line();
            }
            used = 0;
            discard = false;
        } else if (c < 32 || c > 126 || used >= sizeof line - 1) {
            discard = true;
        } else if (!discard) {
            line[used++] = (char)c;
        }
    }
}
