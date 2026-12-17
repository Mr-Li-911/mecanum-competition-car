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
static atomic_bool streaming;
static uint32_t stream_seq;
#define SNAPSHOT_REQUEST UINT32_MAX
#define STREAM_WAKE_REQUEST (UINT32_MAX-1U)
#define PREVIEW_W 160U
#define PREVIEW_H 120U
static uint8_t preview_pixels[PREVIEW_W*PREVIEW_H];

static void put_u16le(uint8_t *p,uint16_t v)
{
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8);
}
static void put_u32le(uint8_t *p,uint32_t v)
{
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24);
}

/* 2x2 average QVGA grayscale to a 160x120 focusing preview; returns rolling checksum. */
static uint32_t make_preview(const camera_fb_t *fb)
{
    uint32_t sum=0;
    size_t k=0;
    for (unsigned y=0;y<PREVIEW_H;y++) {
        const uint8_t *r0=fb->buf+(2U*y)*320U;
        const uint8_t *r1=r0+320U;
        for (unsigned x=0;x<PREVIEW_W;x++) {
            uint8_t v=(uint8_t)(((unsigned)r0[2U*x]+r0[2U*x+1U]+r1[2U*x]+r1[2U*x+1U]+2U)>>2);
            preview_pixels[k++]=v;
            sum=(sum<<5)-sum+v;
        }
    }
    return sum;
}

/* One 160x120 preview frame for focusing over the USB-UART:
 * 24-byte little-endian header "CAM1", u16 w, u16 h, u32 seq, u32 ms,
 * u32 payload_len, u32 rolling checksum; then GRAY8 rows. Each output pixel
 * is the 2x2 average of the original QVGA grayscale frame. */
static void stream_preview_once(void)
{
    camera_fb_t *fb=esp_camera_fb_get();
    bool valid=fb && fb->format==PIXFORMAT_GRAYSCALE && fb->width==320 &&
               fb->height==240 && fb->len==320U*240U;
    if (!valid) {
        camera_state=3;
        if (fb) esp_camera_fb_return(fb);
        vTaskDelay(pdMS_TO_TICKS(20));
        return;
    }
    camera_state=2;
    frames++;
    uint32_t sum=make_preview(fb);
    esp_camera_fb_return(fb);
    uint8_t header[24]={'C','A','M','1'};
    put_u16le(header+4,PREVIEW_W);
    put_u16le(header+6,PREVIEW_H);
    put_u32le(header+8,++stream_seq);
    put_u32le(header+12,(uint32_t)(xTaskGetTickCount()*portTICK_PERIOD_MS));
    put_u32le(header+16,(uint32_t)sizeof preview_pixels);
    put_u32le(header+20,sum);
    uart_write_bytes(UART_NUM_0,(const char *)header,sizeof header);
    uart_write_bytes(UART_NUM_0,(const char *)preview_pixels,sizeof preview_pixels);
}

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
    for (;;) {
        if (atomic_load(&streaming)) {
            stream_preview_once();
            continue;
        }
        uint32_t id;
        if (xQueueReceive(requests,&id,pdMS_TO_TICKS(20U))!=pdTRUE) continue;
        if (id==STREAM_WAKE_REQUEST) continue;
        if (id==SNAPSHOT_REQUEST) {
            camera_fb_t *fb=esp_camera_fb_get();
            bool valid=fb && fb->format==PIXFORMAT_GRAYSCALE && fb->width==320 &&
                       fb->height==240 && fb->len==320*240;
            if (!fb) camera_state=3;
            else if (!valid) camera_state=3;
            else camera_state=2;
            if (!valid) {
                const char *err="[IMG] NO_FRAME\r\n";
                ble_send((const uint8_t *)err,strlen(err));
                if (fb) esp_camera_fb_return(fb);
                continue;
            }
            frames++;
            uint32_t sum=make_preview(fb);
            esp_camera_fb_return(fb);
            char head[96];
            int n=snprintf(head,sizeof head,"[IMG] GRAY8 %ux%u LEN=%u SUM=%08lX\r\n",
                           (unsigned)PREVIEW_W,(unsigned)PREVIEW_H,(unsigned)sizeof preview_pixels,
                           (unsigned long)sum);
            if (n>0 && n<(int)sizeof head) {
                ble_send((const uint8_t *)head,(size_t)n);
                ble_send(preview_pixels,sizeof preview_pixels);
                const char *end="\r\n[IMG_END]\r\n";
                ble_send((const uint8_t *)end,strlen(end));
            }
            continue;
        }
        TickType_t start=xTaskGetTickCount();
        char last[16]={0}, now[16], line[35];
        camera_fb_t *old=esp_camera_fb_get(); /* discard pre-request image */
        if (old) esp_camera_fb_return(old);
        while (xTaskGetTickCount()-start < pdMS_TO_TICKS(7000) && !atomic_load(&streaming)) {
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
void scanner_snapshot_request(void)
{
    uint32_t id=SNAPSHOT_REQUEST;
    if (requests) xQueueOverwrite(requests,&id);
}
void scanner_stream_set(bool enable)
{
    atomic_store(&streaming,enable);
    if (enable && requests) {
        uint32_t id=STREAM_WAKE_REQUEST;
        xQueueOverwrite(requests,&id);
    }
}
