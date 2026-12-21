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

void stage_serial_poll(void)
{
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
