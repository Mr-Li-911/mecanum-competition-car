#include "bridge.h"
#include "task_code.h"
#include "quirc.h"
#include <stdio.h>
#include <stdatomic.h>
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
static atomic_int camera_state;
static atomic_uint frames;

void scanner_status(void)
{
    static const char *const status[]={"INIT","ERROR","READY","NO_FRAME"};
    char msg[112];
    int n=snprintf(msg,sizeof msg,"[CAM] %s frames=%u vsync=1 href=2 pwdn=14 rst=21 uart=6,7\r\n",
                   status[atomic_load(&camera_state)],atomic_load(&frames));
    if (n>0 && n<sizeof msg) ble_send((const uint8_t *)msg,(size_t)n);
}

static bool camera_start(void)
{
    /* ATK-OV2640 uses the module clock. UART1 remains on 6/7. */
    const camera_config_t camera = {
        .pin_pwdn=14, .pin_reset=21, .pin_xclk=-1, .xclk_freq_hz=12000000,
        .pin_sccb_sda=4, .pin_sccb_scl=5, .sccb_i2c_port=-1,
        .pin_d0=11, .pin_d1=9, .pin_d2=8, .pin_d3=10,
        .pin_d4=12, .pin_d5=18, .pin_d6=17, .pin_d7=16,
        .pin_vsync=1, .pin_href=2, .pin_pclk=13,
        .pixel_format=PIXFORMAT_GRAYSCALE, .frame_size=FRAMESIZE_QVGA,
        .fb_count=1, .fb_location=CAMERA_FB_IN_PSRAM, .grab_mode=CAMERA_GRAB_WHEN_EMPTY
    };
    decoder=quirc_new();
    return decoder && quirc_resize(decoder,320,240)==0 && esp_camera_init(&camera)==ESP_OK;
}

static bool read_frame(char *out)
{
    camera_fb_t *fb=esp_camera_fb_get();
    if (!fb) { camera_state=3; return false; }
    bool valid=fb->format==PIXFORMAT_GRAYSCALE && fb->width==320 &&
               fb->height==240 && fb->len==320*240;
    camera_state=valid?2:3;
    if (valid) frames++;
    if (valid) memcpy(quirc_begin(decoder,NULL,NULL),fb->buf,fb->len);
    esp_camera_fb_return(fb);
    if (!valid) return false;
    quirc_end(decoder);
    bool found=false;
    for (int i=0; i<quirc_count(decoder); i++) {
        quirc_extract(decoder,i,&qr);
        if (quirc_decode(&qr,&payload)) {
            quirc_flip(&qr);
            if (quirc_decode(&qr,&payload)) continue;
        }
        const char *p=(const char *)payload.payload;
        if (!task_parse(p,payload.payload_len,NULL)) continue;
        if (found && memcmp(out,p,TASK_LENGTH)) return false;
        memcpy(out,p,TASK_LENGTH);
        out[TASK_LENGTH]=0;
        found=true;
    }
    return found;
}

static void scan_task(void *unused)
{
    if (!camera_start()) {
        camera_state=1;
        puts("QR camera init failed");
        vTaskDelete(NULL);
        return;
    }
    camera_fb_t *probe=esp_camera_fb_get();
    camera_state=probe && probe->format==PIXFORMAT_GRAYSCALE && probe->width==320 &&
                 probe->height==240 && probe->len==320*240 ? 2 : 3;
    if (camera_state==2) frames++;
    if (probe) esp_camera_fb_return(probe);
    uint32_t id;
    while (xQueueReceive(requests,&id,portMAX_DELAY)==pdTRUE) {
        TickType_t start=xTaskGetTickCount();
        char last[16]={0}, now[16], line[35];
        camera_fb_t *old=esp_camera_fb_get(); /* discard pre-request image */
        if (old) esp_camera_fb_return(old);
        while (xTaskGetTickCount()-start < pdMS_TO_TICKS(7000)) {
            if (uxQueueMessagesWaiting(requests)) break;
            if (!read_frame(now)) last[0]=0;
            else if (!strcmp(last,now) && scan_reply_format(line,id,now)) {
                line[33]='\n';
                uart_write_bytes(UART_NUM_1,line,34);
                break;
            } else memcpy(last,now,sizeof(last));
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

void scanner_start(void)
{
    requests=xQueueCreate(1,sizeof(uint32_t));
    if (!requests || xTaskCreate(scan_task,"qr",24576,NULL,3,NULL)!=pdPASS) {
        camera_state=1;
        puts("QR scanner task unavailable");
    }
}
void scanner_request(uint32_t id)
{
    if (requests) xQueueOverwrite(requests,&id);
}
