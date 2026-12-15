/* USART3 is a dedicated protocol channel. Camera input cannot execute commands. */
#include <stdio.h>
#include <string.h>
#include "k230.h"
#include "uart.h"
#include "motion.h"
#include "clock.h"
#include "log.h"

#define PORT UART_ID_USART3
static char line[96];
static unsigned used;
static bool discard, has_sample;
static uint32_t received, rejected, last_drops, since;
static unsigned color;
static k230_state_t state;
static k230_sample_t sample;
static const char *result;

static void invalidate(k230_state_t next, const char *reason)
{
    state=next;
    result=reason;
    has_sample=false;
    since=millis();
}

void k230_init(void)
{
    uart_init(PORT,K230_UART_BAUD);
    used=received=rejected=last_drops=color=0;
    sample=(k230_sample_t){0};
    discard=false;
    invalidate(K_IDLE,"BOOT");
}

bool k230_request(const char *cmd)
{
    if (!cmd) return false;
    if (!strcmp(cmd,"STOP")) {
        invalidate(K_WAIT_STOP,"WAIT_STOP");
        uart_write_str(PORT,"STOP\n");
        return true;
    }
    /* A late untagged MOVE must not be mistaken for a new YOLO result.
       After timeout require STOP / OK STOP to resynchronize. */
    if (state!=K_IDLE && state!=K_TRACK) return false;
    if (!strcmp(cmd,"YOLO")) {
        color=0;
        invalidate(K_WAIT_YOLO,"WAIT_YOLO");
        uart_write_str(PORT,"YOLO\n");
        return true;
    }
    if (strlen(cmd)!=4 || memcmp(cmd,"TRA",3) || cmd[3]<'1' || cmd[3]>'3') return false;
    color=cmd[3]-'0';
    invalidate(K_WAIT_TRA,"WAIT_TRA");
    static const char *const commands[]={"","TRA1\n","TRA2\n","TRA3\n"};
    uart_write_str(PORT,commands[color]);
    return true;
}

k230_state_t k230_state(void) { return state; }

bool k230_latest(k230_sample_t *out)
{
    if (!has_sample || sample.moving || millis()-sample.stamp>300U ||
        uart_rx_drop_count(PORT)!=last_drops || !out) return false;
    *out=sample;
    return true;
}

void k230_report(void)
{
    log_printf("[K230] USART3 PD8/TX PD9/RX %lu 8N1 %s ok=%lu rejected=%lu drops=%lu\r\n",
               (unsigned long)K230_UART_BAUD,result,(unsigned long)received,
               (unsigned long)rejected,(unsigned long)uart_rx_drop_count(PORT));
    if (has_sample) {
        k230_sample_t tmp;
        log_printf("[K230] color=%u dx10=%ld dy10=%ld age_ms=%lu fresh_still=%u seq=%lu\r\n",
            sample.color,(long)sample.dx10,(long)sample.dy10,(unsigned long)(millis()-sample.stamp),
            (unsigned)k230_latest(&tmp),(unsigned long)sample.serial);
    }
}

static bool digit(char c) { return c>='0' && c<='9'; }

/* Strict fixed-point millimetres, no floats, exponents or partial parses. */
static bool distance(const char **text, int32_t *out)
{
    const char *p=*text;
    bool negative=*p=='-';
    if (negative || *p=='+') p++;
    if (!digit(*p)) return false;
    int32_t v=0;
    do {
        v=v*10+(*p++-'0');
        if (v>999) return false;
    } while (digit(*p));
    v*=10;
    if (*p=='.') {
        p++;
        if (!digit(*p)) return false;
        v+=*p++-'0';
    }
    *out=negative?-v:v;
    *text=p;
    return true;
}

static bool accept_observation(const char *p)
{
    bool tracking=state==K_TRACK;
    if (tracking) {
        if (strncmp(p,"COLOR ",6) || p[6]!='0'+(int)color || p[7]!=' ') return false;
        p+=8;
    } else if (state!=K_WAIT_YOLO) return false;
    if (strncmp(p,"MOVE ",5)) return false;
    p+=5;
    int32_t dx,dy;
    if (!distance(&p,&dx) || *p++!=' ' || !distance(&p,&dy)) return false;
    bool moving=false;
    if (tracking) {
        moving=!strcmp(p," MOVING");
        if (!moving && strcmp(p," STOP")) return false;
    } else if (*p) return false;
    state=tracking?K_TRACK:K_IDLE;
    result=tracking?(moving?"MOVING":"COLOR_STOP"):"MOVE";
    since=millis();
    sample=(k230_sample_t){.dx10=dx,.dy10=dy,.stamp=uart_rx_last_tick(PORT),.serial=sample.serial+1,
                            .color=color,.moving=moving};
    has_sample=true;
    return true;
}

static bool process_line(void)
{
    if (!strcmp(line,"PING")) uart_write_str(PORT,"PONG\r\n");
    else if (!strcmp(line,"POSE")) {
        int32_t x,y,heading;
        char reply[64];
        motion_get_pose(&x,&y,&heading);
        snprintf(reply,sizeof(reply),"POSE %ld %ld %ld\r\n",(long)x,(long)y,(long)heading);
        uart_write_str(PORT,reply);
    } else if (!strncmp(line,"INFO ",5) || !strncmp(line,"CMD:",4)) {
        /* Never echo diagnostics or errors back into the camera parser. */
    } else if (!strcmp(line,"READY")) invalidate(K_IDLE,"READY");
    else if (!strcmp(line,"OK STOP") && state==K_WAIT_STOP) invalidate(K_IDLE,"STOPPED");
    else if (state==K_WAIT_TRA && !strncmp(line,"OK TRA",6) &&
             line[6]=='0'+(int)color && !line[7]) invalidate(K_TRACK,"TRACK");
    else if (!strcmp(line,"SWITCH")) has_sample=false;
    else if (!strcmp(line,"NO_TARGET") && (state==K_TRACK || state==K_WAIT_YOLO))
        invalidate(state==K_TRACK?K_TRACK:K_IDLE,"NO_TARGET");
    else if (!strcmp(line,"BAD_CMD")) invalidate(K_FAULT,"BAD_CMD");
    else if (!strcmp(line,"BAD_COLOR")) invalidate(K_FAULT,"BAD_COLOR");
    else if (!strcmp(line,"ERR_MODEL")) invalidate(K_FAULT,"ERR_MODEL");
    else return accept_observation(line);
    return true;
}

void k230_poll(void)
{
    uint32_t drops=uart_rx_drop_count(PORT);
    if (drops!=last_drops) {
        last_drops=drops;
        discard=true;
        invalidate(K_FAULT,"RX_DROP");
    }
    if (state!=K_IDLE && state!=K_FAULT &&
        millis()-since >= (state==K_WAIT_STOP?2000U:5000U)) invalidate(K_FAULT,"TIMEOUT");
    /* Drain multiple frames with a bounded byte budget. */
    uint8_t b;
    for (unsigned i=0; i<128 && uart_read_byte(PORT,&b); i++) {
        if (b=='\n') {
            if (used && line[used-1]=='\r') used--;
            line[used]=0;
            if (discard || (used && !process_line())) {
                rejected++;
                has_sample=false;
            } else if (used) received++;
            used=0;
            discard=false;
        } else if ((b<32 && b!='\r') || b>126 || used>=sizeof(line)-1) discard=true;
        else if (!discard) line[used++]=(char)b;
    }
}
