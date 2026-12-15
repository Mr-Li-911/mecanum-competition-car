#include "bridge.h"
#include "task_code.h"
#include <stdbool.h>
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Camera RESET owns GPIO21. Select the BLE bridge at build time. */
void app_main(void)
{
    const uart_config_t cfg = {
        .baud_rate = 115200, .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1,4096,1024,0,NULL,0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_1,&cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_1,6,7,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE));
    const bool debug = QR_BLE_DEBUG;
    if (debug) ble_start();
    scanner_start();

    /* Only standalone @SCAN lines can start the camera. Ignore console prompts,
       UTF-8 diagnostics, echoes, and incomplete or oversized lines. */
    char line[16];
    unsigned pos=0;
    bool bad=false;
    while (true) {
        uint8_t data[160];
        int n=uart_read_bytes(UART_NUM_1,data,sizeof(data),pdMS_TO_TICKS(10));
        if (n<=0) continue;
        for (int i=0; i<n; i++) {
            uint8_t b=data[i];
            if (b=='\r' || b=='\n') {
                line[pos]=0;
                uint32_t id;
                if (!bad && scan_request_parse(line,&id)) scanner_request(id);
                pos=0;
                bad=false;
            } else if (b<32 || b>126 || pos>=sizeof(line)-1) bad=true;
            else if (!bad) line[pos++]=(char)b;
        }
        if (debug) ble_send(data,(size_t)n);
    }
}
