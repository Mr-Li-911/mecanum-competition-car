#include "competition.h"
#include "clock.h"
#include "log.h"
#include "uart.h"
#include <stdio.h>
#include <string.h>

static char code[TASK_LENGTH+1];
static task_code_t task;
static bool waiting;
static uint32_t ticket, started;

/* ADL615H: 30 s window, triggered by TRIG, no active request. */
enum { SCAN_TIMEOUT_MS = 30000U };

bool competition_action(const task_code_t *plan, unsigned index, action_t *out)
{
    if (index>=ACTION_COUNT || !plan || !out) return false;
    unsigned batch=index/12, pos=index%3;
    operation_t op=(operation_t)((index/3)%4);
    load_t item=plan->batch[batch][pos];
    if (!item.color || item.color>3 || !item.process_slot || item.process_slot>3 ||
        !item.store_slot || item.store_slot>3) return false;
    static const char *const tra[]={"","TRA1","TRA2","TRA3"};
    bool stack=batch && op==PLACE_STORE;
    *out=(action_t){
        .batch=batch+1, .tray=pos+1, .color=item.color, .op=op, .stack=stack,
        .slot=op==PICK_RAW?0:(op==PLACE_STORE?item.store_slot:item.process_slot),
        .vision=(op==PICK_RAW || op==PICK_PROCESS || stack)?tra[item.color]:"YOLO"
    };
    return true;
}

bool competition_scan_pending(void)
{
    if (!waiting) return false;
    uint32_t now=millis();
    if (now-started>=SCAN_TIMEOUT_MS) {
        waiting=false;
        return false;
    }
    return waiting;
}

bool competition_scan(void)
{
    /* ADL615H 连续扫描，这里不主动发送读码命令，只开启一个接收窗口。
     * 窗口开启前清空旧字节，防止车辆移动过程中扫到的二维码被误用。 */
    if (competition_scan_pending()) return false;
    code[0]=0;
    waiting=true;
    started=millis();
    ticket+=started+1;
    /* Drop stale bytes before opening the window. */
    uart_rx_clear(SCAN_UART);
    return true;
}

void competition_cancel(void)
{
    waiting=false;
    code[0]=0;
}

bool competition_get_task(task_code_t *out)
{
    if (!code[0] || !out) return false;
    *out=task;
    return true;
}

void competition_receive(const char *line)
{
    /* scanner.c 已去掉 CR/LF，此处只接受完整 15 字符任务码。
     * 窗口关闭、长度不对或任务码非法时都直接丢弃。 */
    if (!competition_scan_pending() || line == NULL) return;
    const size_t n = strlen(line);
    if (n != TASK_LENGTH) return;
    task_code_t parsed;
    if (!task_parse(line, n, &parsed)) return;
    task = parsed;
    waiting=false;
    memcpy(code,line,TASK_LENGTH);
    code[TASK_LENGTH]=0;
    competition_report();
}

void competition_report(void)
{
    if (!code[0]) {
        log_printf("[QR] %s\r\n",competition_scan_pending()?"WAIT":"NO_CODE");
        return;
    }
    log_printf("[QR] %s\r\n",code);
    for (unsigned b=0;b<2;b++) {
        const load_t *p=task.batch[b];
        log_printf("[QR] batch=%u color=%u%u%u process=%u%u%u store=%u%u%u\r\n",
            b+1,p[0].color,p[1].color,p[2].color,
            p[0].process_slot,p[1].process_slot,p[2].process_slot,
            p[0].store_slot,p[1].store_slot,p[2].store_slot);
    }
}

void competition_preview(void)
{
    static const char *const name[]={"RAW>TRAY","TRAY>PROCESS","PROCESS>TRAY","TRAY>STORE"};
    if (!code[0]) { competition_report(); return; }
    for (unsigned i=0; i<ACTION_COUNT; i+=3) {
        action_t a[3];
        for (unsigned j=0; j<3; j++)
            if (!competition_action(&task,i+j,&a[j])) return;
        log_printf("[PLAN] %u %s c=%u%u%u slot=%u%u%u %s %s %s\r\n",
                   a[0].batch,a[0].stack?"TRAY>STACK":name[a[0].op],
                   a[0].color,a[1].color,a[2].color,a[0].slot,a[1].slot,a[2].slot,
                   a[0].vision,a[1].vision,a[2].vision);
    }
}
