#include "bridge.h"
#include "task_code.h"
#include <stdbool.h>
#include "esp_log.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* UART1 is the STM32 link. Optional BLE exposes the same command stream to RoutePad. */
void app_main(void)
{
    const uart_config_t config = {
        .baud_rate = 115200, .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1,4096,1024,0,NULL,0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_1,&config));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_1,6,7,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE));

    const bool debug = QR_BLE_DEBUG;
    if (debug) {
        esp_log_level_set("*",ESP_LOG_NONE);
        ble_start();
    }
    scanner_start();

    /* Only a standalone @SCAN line starts a camera request. Incoming BLE commands,
       prompts, echoes and partial lines must never be mistaken for a scan task. */
    char line[16];
    unsigned length = 0U;
    bool bad = false;
    for (;;) {
        uint8_t data[160];
        const int count = uart_read_bytes(UART_NUM_1,data,sizeof data,pdMS_TO_TICKS(10));
        if (count <= 0) continue;

        for (int i = 0; i < count; i++) {
            const uint8_t byte = data[i];
            if (byte == '\r' || byte == '\n') {
                line[length] = '\0';
                uint32_t ticket;
                if (!bad && scan_request_parse(line,&ticket)) scanner_request(ticket);
                length = 0U;
                bad = false;
            } else if (byte < 32U || byte > 126U || length >= sizeof(line) - 1U) {
                bad = true;
            } else if (!bad) {
                line[length++] = (char)byte;
            }
        }
        if (debug) ble_send(data,(size_t)count);
    }
}
