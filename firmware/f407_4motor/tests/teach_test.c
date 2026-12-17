#include "teach.h"
#include "speed_ctrl.h"
#include "imu.h"
#include "motion.h"
#include "motor.h"
#include "encoder.h"
#include "stepper.h"
#include "nav.h"
#include "log.h"
#include <stdio.h>
#include <stdarg.h>
#include <assert.h>
#include <string.h>
#include <stdlib.h>

static char leg[150];
static inertial_t ins;
static speed_ctrl_t ctrl;
static uint32_t now;
static int vx, brakes, turn;
int16_t motion_heading_hold(int32_t reference) {
    return reference - (int32_t)(ins.yaw * 10);
}
static char last[210];
uint32_t millis(void){return now;}
void imu_set_mount(const mounting_t *m){(void)m;ins.ready=false;}
const mounting_t *imu_mount(void){return &ins.mount;}
bool imu_setup(unsigned s){ins.ready=(s==2);return true;}
bool imu_ok(void){return ins.ready;}
bool imu_displacement_ok(void){return ins.ready;}
const imu_health_t zero_health;
const imu_health_t *imu_health(void){return &zero_health;}
const char *imu_heading_fault_name(void){return "HEADING";}
const char *imu_displacement_fault_name(void){return "DISPLACEMENT";}
void imu_set_motion_phase(const char *phase){(void)phase;}
const inertial_t *imu_data(void){return &ins;}
int32_t imu_rate_d10(void){return 0;}
int32_t imu_yaw_d10(void){return 0;}
void imu_begin_leg(void){ins.leg_ms=0;}
void motion_reset_pose(void){ins.x=ins.y=0;}
bool nav_busy(void){return false;}
bool motion_busy(void){return false;}
bool stepper_busy(void){return false;}
const speed_ctrl_t *speed_ctrl_get(uint8_t i){(void)i;return &ctrl;}
bool speed_ctrl_is_enabled(void){return true;}
void speed_ctrl_set_start_boost(bool enabled){(void)enabled;}
int32_t encoder_get_rpm(uint8_t i){(void)i;return 0;}
int16_t motor_get_duty(uint8_t i){(void)i;return 0;}
void chassis_stop(void){vx=0;brakes++;}
void chassis_set_velocity(int16_t x,int16_t y,int16_t w){(void)y;turn=w;vx=x;}
void log_printf(const char *fmt,...){va_list va;va_start(va,fmt);vsnprintf(last,sizeof last,fmt,va);va_end(va);if(!strncmp(last,"#L,",3)) snprintf(leg,sizeof leg,"%.149s",last);}
static unsigned session,number;
static void tick(unsigned ms,bool down){(void)down; now+=ms;ins.leg_ms+=ms;teach_poll();}
static void arm(void) {
    ins.ready=true; ins.quiet_ms=500;
    teach_command("~A");
    assert(sscanf(last,"#T,REC,%*u,%u,",&session)==1);
    number=0;
}
static void send_axis(char d) {
    char p[24]; unsigned char crc=0;
    snprintf(p,sizeof p,"~V%04X%04X%c1",session,++number,d);
    for(int i=0;i<12;i++){
        crc^=p[i];for(int j=0;j<8;j++) crc=(crc<<1)^((crc&128)?7:0);
    }
    snprintf(p+12,4,"%02X",crc);
    teach_command(p);
}
int main(void) {
    now=UINT32_MAX-150;
    teach_init();
    ins.ready=true;
    teach_mark_restored();
    teach_command("~?");
    assert(strstr(last,",1,0,0,0,READY"));
    teach_command("~A");assert(teach_active());teach_stop("STOP");assert(!teach_active());
    arm();send_axis('F');assert(strstr(last,",F,32,"));tick(1,false);assert(vx);
    tick(399,false);assert(!vx && !teach_active());
    send_axis('F');assert(!teach_active());
    arm();send_axis('F');tick(10,false);teach_command("~V00000001F100");assert(!vx&&!teach_active());
    ins.yaw=15;
    arm();send_axis('F');tick(10,false);assert(!turn);
    ins.yaw=18;tick(40,false);assert(turn<0 && -turn<=vx/3);
    ins.yaw=12;tick(40,false);assert(turn>0 && turn<=vx/3);
    ins.ready=false;tick(40,false);
    assert(!vx&&!teach_active());ins.ready=true;ins.yaw=0;
    arm();send_axis('F');tick(1,false);
    for(int i=1;i<=8;i++){ins.x=10*i;tick(100,false);send_axis('F');}
    int b=brakes;send_axis('S');assert(!vx&&brakes>b);
    for(int i=0;i<5;i++){tick(100,false);send_axis('S');}
    assert(strstr(leg,",1,F,801,") && strstr(leg,",800,0,0,800,0,"));
    teach_command("~E");assert(strstr(last,"DONE")&&!teach_active());
    send_axis('F');assert(!vx);
    arm();send_axis('F');tick(1,false);ins.y=16;ins.yaw=1000;tick(10,false);
    assert(vx&&teach_active());
    ins.x=-200;tick(10,false);assert(vx&&teach_active());
    for(int i=0;i<300;i++){tick(100,false);send_axis('F');}
    assert(vx&&teach_active());
    teach_stop("STOP");
    arm();send_axis('F');tick(1,false);teach_stop("STOP");assert(!vx&&!teach_active());
    puts("PASS: survey, segment export, immediate brake, malformed frames, link timeout, raw manual mode");
}
