/* Supervised, one-axis field tests only. Nothing starts at boot or on reconnect.
 * The host computes the route in field coordinates, then requests one leg.
 * Watchdog runs on the MCU, independent of the BLE link and host process. */
#include "trial.h"
#include "motion.h"
#include "clock.h"
#include "imu.h"
#include "log.h"
#include "profile.h"
#include "speed_ctrl.h"
#include "encoder.h"
#include "nav.h"
#include <stdlib.h>

#ifndef TRIAL_LINK_MS
#define TRIAL_LINK_MS 450U
#endif
#define LINK_MS TRIAL_LINK_MS
#define TEST_CAP_RPM 48
/* Normal acceptance is strict. A diagnostic build may widen only the
 * translation corridor/target tolerance to measure how far the open-loop
 * chassis actually goes; heading, lateral, link-loss, stall and timeout
 * guards remain active. */
#ifndef TRIAL_TRANSLATE_OVERRUN_MM
#define TRIAL_TRANSLATE_OVERRUN_MM 20
#endif
#ifndef TRIAL_TRANSLATE_DONE_MM
#define TRIAL_TRANSLATE_DONE_MM 6
#endif
#ifndef TRIAL_TRANSLATE_STALL_MM
#define TRIAL_TRANSLATE_STALL_MM 5
#endif
static uint32_t beat, began, limit, progress;
static int32_t prev, x0, y0, h0, goal, old_cap;
static char op='-';
static bool active, primed;
static unsigned settled;
static const char *result="IDLE";

bool trial_active(void) { return active; }

void trial_report(void)
{
    int32_t x,y,h;
    motion_get_pose(&x,&y,&h);
    log_printf("[TRIAL] %s %c %ld x=%ld y=%ld h10=%ld imu=%u rpm=%ld,%ld,%ld,%ld t=%lu\r\n",
               result,op,(long)goal,(long)x,(long)y,(long)h,(unsigned)g_motion_using_imu,
               (long)encoder_get_rpm(0),(long)encoder_get_rpm(1),
               (long)encoder_get_rpm(2),(long)encoder_get_rpm(3),(unsigned long)millis());
}

void trial_stop(const char *why)
{
    primed=false;
    if (!active) return;
    motion_stop();
    profile_config.move_rpm=old_cap;
    result=why;
    active=false;
    trial_report();
}

void trial_ping(void)
{
    uint32_t now=millis();
    if (active && now-beat>=LINK_MS) { trial_stop("LINK"); return; }
    beat=now;
    primed=true;
    trial_report();
}

bool trial_begin(char axis,int32_t amount)
{
    uint32_t now=millis();
    if (active || !primed || now-beat>=300U || motion_busy() || nav_busy() ||
        !speed_ctrl_is_enabled() || !g_motion_using_imu || !imu_ok() ||
        imu_data()->quiet_ms<260 || abs(imu_rate_d10())>20 || !amount) return false;
    int32_t cap=axis=='T'?180:2000;
    if ((axis!='T' && axis!='X' && axis!='Y') || amount>cap || amount<-cap) return false;
    primed=false;
    op=axis;
    goal=amount;
    motion_get_pose(&x0,&y0,&h0);
    began=progress=now;
    prev=0;
    settled=0;
    old_cap=profile_config.move_rpm;
    if (old_cap>TEST_CAP_RPM) profile_config.move_rpm=TEST_CAP_RPM;
    limit=4000U+abs(amount)*(axis=='T'?45U:12U);
    active=true;
    result="RUN";
    if (axis=='T') motion_turn(amount);
    else motion_move(axis=='X'?amount:0,axis=='Y'?amount:0);
    trial_report();
    return true;
}

void trial_tick(void)
{
    if (!active) return;
    uint32_t now=millis();
    if (now-beat>=LINK_MS) { trial_stop("LINK"); return; }
    if (!g_motion_using_imu || !imu_ok()) { trial_stop("IMU"); return; }
    if (now-began>=limit) { trial_stop("TIMEOUT"); return; }
    int32_t x,y,h;
    motion_get_pose(&x,&y,&h);
    int32_t c=motion_cos_d10(h0),s=motion_sin_d10(h0);
    int32_t dx=((x-x0)*c+(y-y0)*s)/1000;
    int32_t dy=(-(x-x0)*s+(y-y0)*c)/1000;
    int32_t along=op=='T'?(h-h0):(op=='X'?dx:dy);
    int32_t target=op=='T'?goal*10:goal;
    int32_t forward=goal<0?-along:along;
    if (op=='T') {
        if (abs(dx)>25 || abs(dy)>25 || forward<-40 || forward>abs(target)+80) {
            trial_stop("TURN_ERR"); return;
        }
    } else if (abs(h-h0)>35 || abs(op=='X'?dy:dx)>15 || forward<-12 ||
               forward>abs(target)+TRIAL_TRANSLATE_OVERRUN_MM) {
        trial_stop("OFF_LINE"); return;
    }
    if (motion_busy()) {
        if (abs(along-prev)>=2) { prev=along; progress=now; }
        if (now-progress>1200U && abs(target-along)>(op=='T'?10:TRIAL_TRANSLATE_STALL_MM)) trial_stop("STALL");
        return;
    }
    if ((op=='T' && g_motion_turn_timeout) || (op!='T' && g_motion_move_stalled)) {
        trial_stop("FAULT"); return;
    }
    for (unsigned i=0;i<4;i++) {
        if (abs(encoder_get_rpm(i))>2) { settled=0; return; }
    }
    if (++settled>=4 && imu_data()->quiet_ms>=260) trial_stop(abs(target-along)<=(op=='T'?10:TRIAL_TRANSLATE_DONE_MM)?"DONE":"MISS");
}
