#include "bridge.h"
#include "task_code.h"
#include "quirc.h"
#include <stdbool.h>
#include <string.h>
#include "esp_camera.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static QueueHandle_t requests;
static struct quirc_code qr;
static struct quirc_data payload;
static struct quirc *decoder;

static bool camera_start(void)
{
    /* ATK-OV2640 uses its module clock. UART1 remains on GPIO6/7. */
    const camera_config_t camera = {
        .pin_pwdn=14, .pin_reset=21, .pin_xclk=-1, .xclk_freq_hz=12000000,
        .pin_sccb_sda=4, .pin_sccb_scl=5, .sccb_i2c_port=-1,
        .pin_d0=11, .pin_d1=9, .pin_d2=8, .pin_d3=10,
        .pin_d4=12, .pin_d5=18, .pin_d6=17, .pin_d7=16,
        .pin_vsync=1, .pin_href=2, .pin_pclk=13,
        .pixel_format=PIXFORMAT_GRAYSCALE, .frame_size=FRAMESIZE_QVGA,
        .fb_count=1, .fb_location=CAMERA_FB_IN_PSRAM, .grab_mode=CAMERA_GRAB_WHEN_EMPTY
    };
    decoder = quirc_new();
    return decoder && quirc_resize(decoder,320,240) == 0 && esp_camera_init(&camera) == ESP_OK;
}

/* Decode one frame. Two identical task codes in different symbols are ambiguous. */
static bool read_frame(char *task)
{
    camera_fb_t *frame = esp_camera_fb_get();
    if (!frame) return false;
    const bool valid = frame->format == PIXFORMAT_GRAYSCALE && frame->width == 320 &&
                       frame->height == 240 && frame->len == 320U * 240U;
    if (valid) memcpy(quirc_begin(decoder,NULL,NULL),frame->buf,frame->len);
    esp_camera_fb_return(frame);
    if (!valid) return false;

    quirc_end(decoder);
    bool found = false;
    for (int i = 0; i < quirc_count(decoder); i++) {
        quirc_extract(decoder,i,&qr);
        if (quirc_decode(&qr,&payload)) {
            quirc_flip(&qr);
            if (quirc_decode(&qr,&payload)) continue;
        }
        const char *text = (const char *)payload.payload;
        if (!task_parse(text,payload.payload_len,NULL)) continue;
        if (found && memcmp(task,text,TASK_LENGTH)) return false;
        memcpy(task,text,TASK_LENGTH);
        task[TASK_LENGTH] = '\0';
        found = true;
    }
    return found;
}

static void scan_task(void *unused)
{
    (void)unused;
    if (!camera_start()) {
        puts("QR camera init failed");
        vTaskDelete(NULL);
        return;
    }

    for (;;) {
        uint32_t ticket;
        if (xQueueReceive(requests,&ticket,pdMS_TO_TICKS(20U)) != pdTRUE) continue;

        const TickType_t started = xTaskGetTickCount();
        char last[16] = {0};
        char current[16];
        char reply[35];

        /* Discard an image exposed before this request arrived. */
        camera_fb_t *stale = esp_camera_fb_get();
        if (stale) esp_camera_fb_return(stale);

        while (xTaskGetTickCount() - started < pdMS_TO_TICKS(7000U)) {
            if (uxQueueMessagesWaiting(requests)) break; /* a newer request replaces this one */
            if (!read_frame(current)) {
                last[0] = 0;
            } else if (!strcmp(last,current) && scan_reply_format(reply,ticket,current)) {
                reply[33] = '\n';
                uart_write_bytes(UART_NUM_1,reply,34);
                break;
            } else {
                memcpy(last,current,sizeof last);
            }
            vTaskDelay(pdMS_TO_TICKS(10U));
        }
    }
}

void scanner_start(void)
{
    requests = xQueueCreate(1,sizeof(uint32_t));
    if (!requests || xTaskCreate(scan_task,"qr",24576,NULL,3,NULL) != pdPASS) {
        puts("QR scanner task unavailable");
    }
}

void scanner_request(uint32_t ticket)
{
    if (requests) xQueueOverwrite(requests,&ticket);
}
