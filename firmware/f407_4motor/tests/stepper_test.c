/* Model the X42S UART at its public firmware interface; no motor or STM32 needed. */
#include "stepper.h"
#include "config.h"
#include "uart.h"
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static cfg_t cfg;
static uint32_t tick, rx_tick;
static uint8_t rx[64], rx_head, rx_tail, flags, drop;
static unsigned moves, stops, disables;
static bool info_only;
static int32_t pos;
static uint16_t current, drive_limit = 1400;
static char status[256];

cfg_t *config_get(void) { return &cfg; }
uint32_t millis(void) { return tick; }
uint32_t uart_rx_last_tick(uart_id_t id) { (void)id; return rx_tick; }
void rs485_de_init(void) {}
void zdt_link_tx_begin(void) {}
void zdt_link_tx_end(void) {}
void uart_init(uart_id_t id, uint32_t baud) { assert(id==ZDT_UART && baud==115200); }
bool uart_read_byte(uart_id_t id, uint8_t *v)
{
    assert(id==ZDT_UART);
    if (rx_head==rx_tail) return false;
    *v = rx[rx_tail++];
    return true;
}
void log_printf(const char *fmt,...)
{
    va_list ap;
    va_start(ap,fmt);
    vsnprintf(status,sizeof(status),fmt,ap);
    va_end(ap);
}
void uart_write(uart_id_t id, const uint8_t *tx, uint32_t n)
{
    assert(id==ZDT_UART && tx[0]==1 && tx[n-1]==0x6b);
    if (info_only) assert(tx[1]==0x42 || tx[1]==0x22 || tx[1]==0x3d);
    uint8_t p[33] = {1,tx[1],2};
    unsigned len = 4;
    switch (tx[1]) {
    case 0x22: assert(n==3); len=18; p[2]=3; break;
    case 0x3d: assert(n==3); p[2]=0x11; break;
    case 0x42:
        len=33; p[2]=33; p[3]=21; p[4]=0x19; p[5]=2; p[9]=16;
        p[14]=drive_limit>>8; p[15]=(uint8_t)drive_limit; p[22]=1; p[23]=1;
        break;
    case 0x45:
        assert(tx[2]==0x66 && tx[3]==0);
        drive_limit=(uint16_t)((tx[4]<<8)|tx[5]); break;
    case 0x27: len=5; p[2]=current>>8; p[3]=(uint8_t)current; break;
    case 0x3a: p[2]=flags; break;
    case 0x36: {
        uint32_t mag=pos<0?(uint32_t)-pos:(uint32_t)pos;
        len=8; p[2]=pos<0; p[3]=mag>>24; p[4]=mag>>16; p[5]=mag>>8; p[6]=mag;
        break;
    }
    case 0xf3:
        if (tx[3]) flags|=1; else { flags&=~1U; disables++; }
        break;
    case 0xfd:
        assert((flags&1) && drive_limit<=cfg.step_limit_ma && n==13);
        assert(tx[10]==2 && tx[11]==0); /* from actual position, immediate */
        moves++; break;
    case 0xfe: stops++; break;
    default: assert(0);
    }
    rx_tick=tick; rx_tail=rx_head=0;
    if (drop==tx[1]) return;
    p[len-1]=0x6b;
    memcpy(rx,tx,n); /* transceiver local echo */
    memcpy(rx+n,p,len); rx_head=(uint8_t)(n+len);
}
static void advance(int ms)
{
    for (int i=0; i<ms; ++i) { tick++; stepper_poll(); }
}
static void expect_fault(const char *why)
{
    stepper_report();
    assert(strstr(status,why) && !(flags&1) && !stepper_busy());
    assert(!stepper_move(3200,30));
    current=0; flags=0; drop=0;
    stepper_reset();
    advance(200);
    stepper_report();
    assert(strstr(status,"fault=none"));
}
int main(void)
{
    stepper_init(); advance(200);
    assert(moves==0 && stops && disables && !stepper_move(3200,30));
    info_only=true;
    assert(stepper_info() && stepper_busy() && !stepper_info());
    advance(150);
    assert(!stepper_busy() && strstr(status,"EN=1 STP=0 DIR=1 DIR_OUT=0"));
    drop=0x22;
    assert(stepper_info()); advance(200);
    assert(!stepper_busy() && strstr(status,"no valid reply cmd=0x22"));
    assert(!moves && !(flags&1) && drive_limit==1400);
    info_only=false; drop=0;
    cfg.step_limit_ma=600;
    assert(stepper_move(3200,30)); advance(180);
    assert(moves==1 && drive_limit==600 && flags&1);
    flags|=2; /* false "arrived" with a stationary encoder */
    advance(550);
    expect_fault("NO_ENCODER_PROGRESS");

    assert(stepper_move(3200,30)); advance(140);
    current=700; advance(160);
    expect_fault("PHASE_OVERCURRENT");

    drop=0xfd; assert(stepper_move(3200,30)); advance(500);
    assert(moves==3); /* no duplicate move on a lost ACK */
    expect_fault("RS485_OR_ACK");

    drop=0x36; assert(stepper_move(-3200,30)); advance(450);
    assert(moves==3);
    expect_fault("RS485_OR_ACK");

    assert(stepper_move(-3200,30)); advance(150);
    pos=-65536; flags|=2; advance(200);
    stepper_report();
    assert(strstr(status,"fault=none") && !(flags&1) && !stepper_busy());

    flags=4; assert(stepper_move(3200,30)); advance(200);
    expect_fault("DRIVER_FAULT_OR_LIMIT");

    /* Replay the measured 1 mm move. A stable +98 counts is acceptable. */
    pos=6643;
    assert(stepper_move(3200,30)); advance(150);
    pos=72277; flags|=2; advance(30);
    assert(stepper_busy());
    advance(160); stepper_report();
    assert(!stepper_busy() && !(flags&1) && strstr(status,"fault=none"));
    assert(strstr(status,"start=6643 target=72179"));

    /* Ignore an early reached bit while still drifting through the window. */
    flags=0;
    assert(stepper_move(-3200,30)); advance(150);
    flags|=2;
    for(int delta=240; delta>=-240; delta-=80) {
        pos=6741+delta; advance(28); assert(stepper_busy());
    }
    flags=1; pos=6741; advance(80); assert(stepper_busy());
    flags=3; advance(180); stepper_report();
    assert(!stepper_busy() && !(flags&1) && strstr(status,"fault=none"));

    flags=0; assert(stepper_move(8,10)); advance(150);
    flags|=2; advance(550); /* a stationary 8-pulse move must still fail */
    expect_fault("NO_ENCODER_PROGRESS");
    assert(stepper_move(3200,30)); advance(150);
    pos+=65536+257; flags|=2; advance(700);
    expect_fault("NO_ENCODER_PROGRESS");
    assert(stepper_move(-3200,30)); advance(150);
    pos-=65536; advance(700); /* never asserted reached */
    expect_fault("NO_ENCODER_PROGRESS");
    puts("PASS: startup, current cap, stall, overcurrent, lost ACK, timeout, signed moves, settling and fault reset");
}
