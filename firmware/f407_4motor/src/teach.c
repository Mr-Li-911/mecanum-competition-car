/* Manual route survey only. Nothing is stored or started by the vehicle. */
#include "teach.h"
#include "imu.h"
#include "motion.h"
#include "chassis.h"
#include "clock.h"
#include "log.h"
#include "speed_ctrl.h"
#include "encoder.h"
#include "stepper.h"
#include "nav.h"
#include "trial.h"
#include "motor.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define DEADMAN_MS 400u
#define MAX_MS 24000u
#define DEG .01745329252f
static uint32_t beat, began, released, last_progress, last_control;
static unsigned key, seq, generation, count, release_ms;
static char dir;
static int rpm, best;
static float start_x,start_y,start_h,release_x,release_y,release_h;
static bool moving, settling, recording, finished;
static const char *status;
static char leg[108];

static bool turn(char d) { return d=='Q'||d=='E'; }
static bool direction(char d) { return d && strchr("FBLRQE",d); }
static int maximum(char d) { return turn(d)?1800:2000; }
static bool resting(void) {
    if(nav_busy()||trial_active()||motion_busy()||stepper_busy()||!speed_ctrl_is_enabled()) return false;
    for(int i=0;i<4;i++)
        if(speed_ctrl_get(i)->target || motor_get_duty(i) || abs(encoder_get_rpm(i))>2) return false;
    return true;
}
bool teach_active(void) { return recording; }
static void brake(void) {
    chassis_stop();
    moving=false;
}
void teach_stop(const char *reason) {
    brake();
    settling=recording=finished=false;
    key=0;
    status=reason;
}
void teach_init(void) {
    count=0;
    leg[0]=0;
    imu_set_mount(NULL);
    teach_stop("IDLE");
}
static void report(void) {
    const inertial_t *v=imu_data();
    const mounting_t *m=imu_mount();
    if(leg[0] && recording && !moving) log_printf("%s\r\n",leg);
    log_printf("#T,%s,%lu,%u,%u,%c,%d,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%d,%d,%d,%d,%u,%d,%d,%d,%s\r\n",
        recording?(moving?"MOVE":settling?"WAIT":"REC"):finished?"END":"OFF",
        (unsigned long)millis(),key,seq,moving?dir:'S',moving?rpm:0,
        count,v->quiet_ms,lroundf(v->x),lroundf(v->y),(long)imu_yaw_d10(),lroundf(v->vx),lroundf(v->vy),
        lroundf(v->ax),lroundf(v->ay),(long)imu_rate_d10(),
        (int)encoder_get_rpm(0),(int)encoder_get_rpm(1),(int)encoder_get_rpm(2),(int)encoder_get_rpm(3),
        (unsigned)imu_ok(),m?(int)(1000*m->up[0]):0,m?(int)(1000*m->up[1]):0,m?(int)(1000*m->up[2]):0,status);
}
static void begin_leg(char d,int speed) {
    const inertial_t *v=imu_data();
    start_x=v->x; start_y=v->y; start_h=v->yaw;
    imu_begin_leg();
    dir=d; rpm=speed; best=0;
    began=last_progress=millis();
    last_control=began-50;
    moving=true; settling=false;
    status="OK";
}
static void body(float dx,float dy,float *x,float *y) {
    float a=start_h*DEG;
    *x=dx*cosf(a)+dy*sinf(a);
    *y=-dx*sinf(a)+dy*cosf(a);
}
static void release(void) {
    brake(); settling=true;
    released=millis();
    const inertial_t *v=imu_data();
    release_ms=v->leg_ms;
    release_x=v->x; release_y=v->y; release_h=v->yaw;
}
static void settle(uint32_t now) {
    const inertial_t *v=imu_data();
    if(now-released>2000u) { teach_stop("UNSTABLE"); return; }
    if(now-released<350u||!resting()||v->quiet_ms<260u||v->tracking) return;
    float dx,dy,tx,ty,tail_x,tail_y;
    body(v->x-start_x,v->y-start_y,&dx,&dy);
    body(v->trim_x,v->trim_y,&tx,&ty);
    float f=v->leg_ms?(float)release_ms/v->leg_ms:0;
    body(v->x-release_x+v->trim_x*f*f,v->y-release_y+v->trim_y*f*f,&tail_x,&tail_y);
    float angle=v->yaw-start_h;
    int sign=dir=='B'||dir=='R'||dir=='E'?-1:1;
    float along=sign*(turn(dir)?angle*10:dir=='L'||dir=='R'?dy:dx);
    bool suspect=along<(turn(dir)?30:12) || along>maximum(dir) ||
        hypotf(tx,ty)>fmaxf(8,.05f*hypotf(dx,dy)) ||
        (turn(dir)?hypotf(dx,dy)>15:(fabsf(angle)>2 || fabsf(dir=='F'||dir=='B'?dy:dx)>10));
    count++;
    /* Repeat the last completed leg ahead of telemetry until the next one.
       Body distances in tenths of mm, signed yaw in hundredths of degrees. */
    snprintf(leg,sizeof leg,"#L,%u,%u,%c,%lu,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u",
        key,count,dir,(unsigned long)(released-began),v->leg_ms,lroundf(dx*10),lroundf(dy*10),
        lroundf(angle*100),lroundf((dx+tx)*10),lroundf((dy+ty)*10),
        lroundf(tail_x*10),lroundf(tail_y*10),lroundf((v->yaw-release_h)*100),(unsigned)suspect);
    status=suspect?"RECHECK":"LEG";
    settling=false;
}
void teach_poll(void) {
    if(!recording) return;
    uint32_t now=millis();
    if(!imu_ok()) { teach_stop("IMU"); return; }
    if(now-beat>=DEADMAN_MS) { teach_stop("LINK"); return; }
    if(settling) { settle(now); return; }
    if(!moving) return;
    const inertial_t *v=imu_data();
    float dx,dy;
    body(v->x-start_x,v->y-start_y,&dx,&dy);
    bool lateral=dir=='L'||dir=='R';
    int sign=dir=='B'||dir=='R'||dir=='E'?-1:1;
    int angle=lroundf((v->yaw-start_h)*10);
    int along=sign*(turn(dir)?angle:lroundf(lateral?dy:dx));
    float side=turn(dir)?hypotf(dx,dy):fabsf(lateral?dx:dy);
    if(side>(turn(dir)?25:15)||(!turn(dir)&&abs(angle)>35)||
        along<-(turn(dir)?35:12)||along>maximum(dir)) { teach_stop("OFF_LINE"); return; }
    if(now-began>=MAX_MS) { teach_stop("TIMEOUT"); return; }
    if(along>best+1) { best=along; last_progress=now; }
    if(now-last_progress>1200u) { teach_stop("STALL"); return; }
    if(now-last_control<40u) return;
    last_control=now;
    int ramp=7+(now-began)/14u;
    int desired=sign*(rpm>ramp?ramp:rpm);
    int hold=motion_heading_hold(lroundf(start_h*10));
    if(hold>4) hold=4;
    if(hold< -4) hold=-4;
    chassis_set_velocity(dir=='F'||dir=='B'?desired:0,lateral?desired:0,turn(dir)?desired:hold);
}
static int hex_n(const char *p,int n) {
    int out=0;
    while(n--) {
        char c=*p++;
        if(c>='0'&&c<='9') out=out*16+c-'0';
        else if(c>='A'&&c<='F') out=out*16+c-'A'+10;
        else return -1;
    }
    return out;
}
static uint8_t crc8(const char *p,unsigned n) {
    uint8_t v=0;
    while(n--) {
        v^=(uint8_t)*p++;
        for(int i=0;i<8;i++) v=(uint8_t)((v<<1)^((v&128)?7:0));
    }
    return v;
}
/* ~V + session(4 hex) + next sequence(4 hex) + direction + gear + CRC8(2 hex) */
static void packet(const char *p) {
    if(!recording) return;
    if(millis()-beat>=DEADMAN_MS || !imu_ok()) { teach_stop("STALE"); return; }
    if(strlen(p)!=14 || hex_n(p+2,4)!=(int)key || hex_n(p+6,4)!=(int)((seq+1)&65535u) ||
       hex_n(p+12,2)!=crc8(p,12)||p[11]<'1'||p[11]>'3') { teach_stop("FRAME"); return; }
    char d=p[10];
    seq=(seq+1)&65535u;
    beat=millis();
    if(d=='S') {
        if(moving) release();
        return;
    }
    if(!direction(d)||settling||(moving && d!=dir)) { teach_stop("INPUT"); return; }
    if(!moving) {
        if(!resting()||imu_data()->quiet_ms<260) { teach_stop("BUSY"); return; }
        int gear=p[11]-'1';
        begin_leg(d,turn(d)?6+3*gear:10+7*gear);
    }
}

void teach_command(const char *p) {
    if(!strcmp(p,"~X")) { teach_stop("STOP"); }
    else if(!strcmp(p,"~?")) {
        if(!recording) {
            int16_t a[6];
            if(imu_sample(a)) log_printf("#I,%d,%d,%d,%d,%d,%d,%d\r\n",
                imu_whoami(),a[0],a[1],a[2],a[3],a[4],a[5]);
            else log_printf("#I,-1,0,0,0,0,0,0\r\n");
        }
    }
    else if(!strncmp(p,"~V",2)) { packet(p); }
    else if(recording && !strcmp(p,"~E") && !moving&&!settling && resting()) {
        if(!imu_ok() || millis()-beat>=DEADMAN_MS) teach_stop("STALE");
        else {
            recording=false; finished=true; status="DONE"; brake();
            if(leg[0]) log_printf("%s\r\n",leg);
        }
    }
    else if(recording) { teach_stop("INPUT"); }
    else if(!resting()) { status="BUSY"; }
    else if(!strcmp(p,"~0")||!strcmp(p,"~1")||!strcmp(p,"~2")) {
        unsigned stage=p[1]-'0';
        finished=false; key=0;
        if(imu_setup(stage)) {
            motion_reset_pose();
            status=stage==0?"LEVEL":stage==1?"TILT":"READY";
        } else status="CAL_ERR";
    }
    else if(!strcmp(p,"~A") && imu_ok() && imu_mount() && imu_data()->quiet_ms>=300) {
        count=0; leg[0]=0;
        motion_reset_pose();
        key=((millis()^(++generation*40503u))%65535u)+1;
        seq=0; beat=millis(); recording=true; status="OK";
        moving=settling=finished=false;
    }
    else status="DENIED";
    report();
}
