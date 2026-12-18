#include "bridge.h"
#include <string.h>
#include <stdatomic.h>
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#define NUS_UUID(n) BLE_UUID128_DECLARE(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0, \
                                      0x93,0xf3,0xa3,0xb5,n,0x00,0x40,0x6e)
static atomic_uint peer=BLE_HS_CONN_HANDLE_NONE;
static uint16_t tx_handle;
static uint8_t own_addr;
static char rx[64];
static unsigned used;
static bool discard;
static atomic_bool status_wanted;
static SemaphoreHandle_t tx_lock;

bool ble_take_status_request(void)
{
    return atomic_exchange(&status_wanted,false);
}

/* Forward whole debug lines atomically, so a QR reply can never land in
 * the middle of a partially received BLE command. */
static int access_rx(uint16_t conn,uint16_t handle,struct ble_gatt_access_ctxt *ctxt,void *arg)
{
    uint8_t data[256];
    uint16_t len=0;
    if (ctxt->op!=BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    if (ble_hs_mbuf_to_flat(ctxt->om,data,sizeof(data),&len)) {
        discard=true;
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    for (unsigned i=0; i<len; i++) {
        unsigned b=data[i];
        if (b=='\r' || b=='\n') {
            if (!discard && used==4 && !memcmp(rx,"cam?",4)) {
                /* Defer the reply to app_main: notifying from this GATT callback
                 * stalls the NimBLE host task and drops the link. */
                atomic_store(&status_wanted,true);
            } else if (!discard && used==4 && !memcmp(rx,"cam!",4)) {
                scanner_snapshot_request();
            } else if (!discard && used && rx[0]!='@') {
                rx[used++]='\n';
                uart_write_bytes(UART_NUM_1,rx,used);
            }
            used=0;
            discard=false;
        } else if (b<32 || b>126 || used>=sizeof(rx)-1) discard=true;
        else if (!discard) rx[used++]=(char)b;
    }
    return 0;
}

static const struct ble_gatt_svc_def services[] = {
    {.type=BLE_GATT_SVC_TYPE_PRIMARY, .uuid=NUS_UUID(1),
     .characteristics=(struct ble_gatt_chr_def[]){
        {.uuid=NUS_UUID(2), .access_cb=access_rx,
         .flags=BLE_GATT_CHR_F_WRITE|BLE_GATT_CHR_F_WRITE_NO_RSP},
        {.uuid=NUS_UUID(3), .access_cb=access_rx, .val_handle=&tx_handle,
         .flags=BLE_GATT_CHR_F_NOTIFY},
        {0}
    }},
    {0}
};

static void advertise(void);
static int event_cb(struct ble_gap_event *ev,void *arg)
{
    switch (ev->type) {
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (ev->subscribe.attr_handle==tx_handle)
            peer=ev->subscribe.cur_notify?ev->subscribe.conn_handle:BLE_HS_CONN_HANDLE_NONE;
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        peer=BLE_HS_CONN_HANDLE_NONE;
        used=0;
        discard=false;
        advertise();
        break;
    case BLE_GAP_EVENT_CONNECT:
        if (ev->connect.status) advertise();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE: advertise(); break;
    default: break;
    }
    return 0;
}

static void advertise(void)
{
    const char *name=ble_svc_gap_device_name();
    struct ble_hs_adv_fields f={0};
    f.flags=BLE_HS_ADV_F_DISC_GEN|BLE_HS_ADV_F_BREDR_UNSUP;
    f.name=(uint8_t *)name;
    f.name_len=strlen(name);
    f.name_is_complete=1;
    struct ble_gap_adv_params p={.conn_mode=BLE_GAP_CONN_MODE_UND,.disc_mode=BLE_GAP_DISC_MODE_GEN};
    if (ble_gap_adv_set_fields(&f)) return;
    if (ble_gap_adv_start(own_addr,NULL,BLE_HS_FOREVER,&p,event_cb,NULL)==BLE_HS_EALREADY) {
        ble_gap_adv_stop();
        ble_gap_adv_start(own_addr,NULL,BLE_HS_FOREVER,&p,event_cb,NULL);
    }
}
static void sync_cb(void)
{
    if (!ble_hs_util_ensure_addr(0) && !ble_hs_id_infer_auto(0,&own_addr)) advertise();
}
static void host_task(void *arg)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}
void ble_start(void)
{
    if (!tx_lock) tx_lock=xSemaphoreCreateMutex();
    if (nvs_flash_init()!=ESP_OK || nimble_port_init()!=ESP_OK) return;
    ble_hs_cfg.sync_cb=sync_cb;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    if (ble_gatts_count_cfg(services) || ble_gatts_add_svcs(services) ||
        ble_svc_gap_device_name_set("STM32-JOG")) return;
    nimble_port_freertos_init(host_task);
}
void ble_send(const uint8_t *data,size_t len)
{
    if (!tx_lock || xSemaphoreTake(tx_lock,pdMS_TO_TICKS(200))!=pdTRUE) return;
    while (len) {
        uint16_t conn=peer;
        if (conn==BLE_HS_CONN_HANDLE_NONE) break;
        uint16_t mtu=ble_att_mtu(conn);
        if (mtu<=3) break;
        size_t n=len<mtu-3u?len:mtu-3u;
        /* Controller buffers are smaller than a camera frame. Retry a failed
         * notification with the same bytes after yielding, and pace successful
         * chunks so multi-kilobyte snapshots do not drop their tail. */
        int rc=BLE_HS_ENOMEM;
        for (unsigned attempt=0; attempt<100U; attempt++) {
            struct os_mbuf *packet=ble_hs_mbuf_from_flat(data,n);
            if (packet) rc=ble_gatts_notify_custom(conn,tx_handle,packet);
            else rc=BLE_HS_ENOMEM;
            if (rc==0) break;
            if ((uint16_t)atomic_load(&peer)!=conn) break;
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        if (rc!=0) break;
        data+=n;
        len-=n;
        if (len) vTaskDelay(pdMS_TO_TICKS(6));
    }
    xSemaphoreGive(tx_lock);
}
