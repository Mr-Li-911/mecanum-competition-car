#include "bridge.h"
#include "logstore.h"
#include "task_code.h"
#include <stdbool.h>
#include "esp_log.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static unsigned long stamp_ms(void)
{
    return (unsigned long)(xTaskGetTickCount()*portTICK_PERIOD_MS);
}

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
    /* CH340 USB-UART on UART0 carries only the optional focus preview.
     * UART1 above remains the dedicated STM32 bridge. */
    const uart_config_t usb_cfg = {
        .baud_rate = 1500000, .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0,256,16384,0,NULL,0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0,&usb_cfg));
    /* A visible banner tells the host that the console bridge is alive. */
    {
        const char hello[]="usb console ready\r\n";
        uart_write_bytes(UART_NUM_0,hello,sizeof hello-1U);
    }
    const bool debug = QR_BLE_DEBUG;
    if (debug) esp_log_level_set("*",ESP_LOG_NONE);
    if (debug) ble_start();
    logstore_init();
    logstore_printf("=== boot ble=%d", (int)debug);
    scanner_start();

    /* Only standalone @SCAN lines can start the camera. Ignore console prompts,
       UTF-8 diagnostics, echoes, and incomplete or oversized lines. Every
       complete STM32 line is also appended to the flash log. */
    char line[16];
    unsigned pos=0;
    bool bad=false;
    char trace[220];
    unsigned traced=0;
    /* The CH340 USB port is a full console for the STM32 plus an optional
     * preview stream. 0x01 starts the preview, 0x02 stops it; every other
     * byte is forwarded to the STM32 console as typed. */
    bool preview=false;
    while (true) {
        uint8_t cmds[32];
        int cn=uart_read_bytes(UART_NUM_0,cmds,sizeof cmds,0);
        for (int i=0;i<cn;i++) {
            if (cmds[i]==0x01) {
                if (!preview) scanner_stream_set(true);
                preview=true;
                continue;
            }
            if (cmds[i]==0x02) {
                if (preview) scanner_stream_set(false);
                preview=false;
                continue;
            }
            uart_write_bytes(UART_NUM_1,(const char *)&cmds[i],1);
        }
        uint8_t data[160];
        int n=uart_read_bytes(UART_NUM_1,data,sizeof(data),pdMS_TO_TICKS(10));
        if (n>0) {
            for (int i=0; i<n; i++) {
                uint8_t b=data[i];
                if (b=='\n') {
                    if (traced) {
                        trace[traced]=0;
                        logstore_printf("[%lu] %s", stamp_ms(), trace);
                        if (!preview) {
                            uart_write_bytes(UART_NUM_0,trace,traced);
                            uart_write_bytes(UART_NUM_0,"\r\n",2);
                        }
                        traced=0;
                    }
                } else if (b!='\r') {
                    if (traced<sizeof trace-1U) trace[traced++]=(char)b;
                    else {
                        trace[traced]=0;
                        logstore_printf("[%lu] %s ...", stamp_ms(), trace);
                        if (!preview) {
                            uart_write_bytes(UART_NUM_0,trace,traced);
                            uart_write_bytes(UART_NUM_0,"\r\n",2);
                        }
                        traced=0;
                    }
                }
                if (b=='\r' || b=='\n') {
                    line[pos]=0;
                    uint32_t id;
                    if (!bad && scan_request_parse(line,&id)) {
                        logstore_printf("[%lu] SCAN %08lX", stamp_ms(), (unsigned long)id);
                        scanner_request(id);
                    }
                    pos=0;
                    bad=false;
                } else if (b<32 || b>126 || pos>=sizeof(line)-1) bad=true;
                else if (!bad) line[pos++]=(char)b;
            }
            if (debug) ble_send(data,(size_t)n);
        }
        /* Answer cam? from this task, never from the NimBLE host callback. */
        if (ble_take_status_request()) scanner_status();
    }
}
