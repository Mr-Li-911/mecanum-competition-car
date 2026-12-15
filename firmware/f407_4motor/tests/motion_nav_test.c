/* Host regression test. Build with src/{motion,nav,profile}.c, -Isrc,
 * -DBOARD_CONFIG_H -DSPEED_PERIOD_MS=50 -DENCODER_CPR=1320 (no STM32 peripherals). */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include "trial.h"

#include "chassis.h"
#include "encoder.h"
#include "imu.h"
#include "motion.h"
#include "nav.h"
#include "profile.h"

static int32_t wheels[4];
static bool gyro_connected;
static int32_t gyro_step_cd, gyro_total_cd;
static int16_t vx, vy, wz;
static uint32_t now;
static char report[180];
uint32_t millis(void) { return now; }
bool imu_ok(void) { return gyro_connected; }
int32_t imu_rate_d10(void) { return 0; }
bool speed_ctrl_is_enabled(void) { return true; }
int32_t encoder_get_rpm(uint8_t i) { (void)i; return 0; }
void log_printf(const char *fmt, ...)
{
    va_list args;
    va_start(args,fmt);
    vsnprintf(report,sizeof report,fmt,args);
    va_end(args);
}

int32_t encoder_get_count(uint8_t i) { return wheels[i]; }
void imu_zero_yaw(void) { gyro_total_cd = 0; }
int32_t imu_yaw_cd(void) { return gyro_total_cd; }
bool imu_update(uint32_t dt, int32_t *delta)
{
    assert(dt == 50);
    *delta = gyro_connected ? gyro_step_cd : 0;
    gyro_total_cd += *delta;
    return gyro_connected;
}
void chassis_set_velocity(int16_t x, int16_t y, int16_t w) { vx = x; vy = y; wz = w; }
void chassis_stop(void) { chassis_set_velocity(0, 0, 0); }

static void reset(void)
{
    chassis_stop();
    motion_init();
    nav_init();
    motion_set_cal(50, 100, 25);
    gyro_connected = true;
}

static void tick(int x, int y, int w, int yaw_cd)
{
    wheels[0] += -x + y + w;
    wheels[1] +=  x + y + w;
    wheels[2] +=  x - y + w;
    wheels[3] += -x - y + w;
    gyro_step_cd = yaw_cd;
    motion_update(50);
    now+=50;
    trial_tick();
    nav_update(50);
}

static void settle(void)
{
    for (int i = 0; i < 12; ++i) { tick(0, 0, 0, 0); }
}

static void relative_turn(int degrees, bool connected)
{
    reset();
    tick(0, 0, 0, 17900);
    gyro_connected = connected;
    motion_turn(degrees);
    tick(0, 0, 0, 0);
    int sign = degrees > 0 ? 1 : -1;
    assert(wz * sign > 0);
    /* With valid IMU data the wheels report twice the real rotation. */
    for (int i = 0; i < abs(degrees); ++i) {
        assert(motion_busy());
        tick(0, 0, (connected ? 20 : 10) * sign, 100 * sign);
    }
    assert(wz == 0 && motion_busy());
    settle();
    int32_t heading;
    motion_get_pose(NULL, NULL, &heading);
    assert(!motion_busy() && g_motion_done == degrees * 10);
    assert(heading == 1790 + degrees * 10);
}

static void dropout_and_overshoot(void)
{
    reset();
    motion_turn(90);
    tick(0, 0, 600, 3000);   /* gyro 30°, encoder 60° */
    assert(g_motion_done == 300);
    gyro_connected = false;
    tick(0, 0, 200, 0);      /* encoder +20° */
    assert(!g_motion_using_imu && g_motion_done == 500);
    gyro_connected = true;
    tick(0, 0, 700, 4200);   /* gyro +42°, crosses 90° */
    assert(g_motion_using_imu && g_motion_done == 920 && wz == 0);
    settle();
    assert(motion_busy() && wz < 0);
    tick(0, 0, 0, -200);
    settle();
    assert(!motion_busy() && !g_motion_turn_timeout && g_motion_done == 900);

    motion_turn(-90);
    for (int i = 0; i < 600; ++i) { tick(0, 0, -2, 0); }
    assert(!motion_busy() && g_motion_turn_timeout && wz == 0);
}

static void translation(void)
{
    reset();
    for (int i = 0; i < 100; ++i) { tick(1, -1, 0, 0); }
    int32_t x, y;
    motion_get_pose(&x, &y, NULL);
    assert(x == 20 && y == -40);  /* distinct KX/KY, all steps < 1 mm */
    reset();
    motion_move(0, -100);
    tick(50, -250, 0, 0);          /* right distance reached, 10 mm forward drift */
    settle();
    assert(motion_busy() && vx < 0 && vy == 0);
    tick(-50, 0, 0, 0);
    settle();
    assert(!motion_busy());

    reset();
    tick(0, 0, 0, 9000);
    motion_move(-1000, 0);
    tick(0, 25, 0, 0);
    assert(vx < 0 && vy < 0 && wz == 0);
    tick(0, 0, 0, 200);
    assert(wz < 0);
}

static void navigation(void)
{
    reset();
    tick(0, 0, 0, 9000);
    assert(nav_add_point(0, 1000, 1800, 0));
    nav_run_path();
    tick(0, 0, 0, 0);
    assert(vx == 7 && vy == 0 && wz == 0);
    tick(0, 25, 0, 0);
    assert(vx > 0 && vy < 0 && wz == 0);
    tick(0, 0, 0, 200);
    assert(wz < 0);  /* hold 90° in translation, final target is 180° */

    reset();
    assert(nav_goto(1000, 1000, false, 0));
    tick(0, 0, 0, 0);
    assert(vx > 0 && vx == vy);
    tick(0, 100, 0, 0);
    assert(vx > vy && vy > 0);
}

static void final_six_mm(int sign)
{
    reset();
    motion_move(sign * 2000, 0);
    tick(0, 0, 0, 0);
    assert(vx == sign * 7);
    /* 0.2 mm per tick unit at KX=50: replay the final six millimetres. */
    for (int i = 0; i < 199; ++i) { tick(sign * 50, 0, 0, 0); }
    tick(sign * 20, 0, 0, 0);
    for (int i = 0; i < 20; ++i) { tick(0, 0, 0, 0); }
    assert(motion_busy() && g_motion_remain_mm == 6 && vx * sign >= 18);
    tick(sign * 30, 0, 0, 0);
    settle();
    assert(!motion_busy() && !g_motion_move_stalled && vx == 0);

    motion_move(sign * 6, 0);
    for (int i = 0; i < 55; ++i) { tick(0, 0, 0, 0); }
    assert(!motion_busy() && g_motion_move_stalled && vx == 0 && vy == 0 && wz == 0);
}

static void waypoint_dwell(void)
{
    reset();
    assert(nav_add_point(0, 0, 0, 2000));
    assert(nav_add_point(0, 0, 0, 1000));
    nav_run_path();
    for (int i = 0; i < 40; ++i) { tick(0, 0, 0, 0); }
    assert(nav_busy() && nav_path_completed() == 0);
    for (int i = 0; i < 10; ++i) { tick(0, 0, 0, 0); }
    assert(nav_busy() && nav_path_completed() == 1);
    for (int i = 0; i < 18; ++i) { tick(0, 0, 0, 0); }
    assert(nav_busy());
    for (int i = 0; i < 12; ++i) { tick(0, 0, 0, 0); }
    assert(!nav_busy() && nav_path_completed() == 2);
    nav_run_path();
    nav_stop();
    tick(0, 0, 0, 0);
    assert(!nav_busy() && nav_path_completed() == 0 && vx == 0 && vy == 0 && wz == 0);
}

static int travel_profile(float distance, int cap)
{
    float rpm = 0;
    const float scale = 4.2f;
    int peak = 0, last = 0, braking_samples = 0;
    for (int i=0; i<800 && distance > 0.5f; i++) {
        int current = profile_step(&rpm, distance, scale, cap, 0, 50);
        assert(current>=0 && current<=cap);
        assert(current-last <= 7 && last-current <= 11);
        if (current>peak) peak=current;
        if (current<last) braking_samples++;
        distance -= rpm*scale*0.05f;
        last=current;
    }
    assert(distance<=0.5f && braking_samples>1);
    return peak;
}

static void supervised_trial(void)
{
    reset();
    now=UINT32_MAX-150;
    tick(0,0,0,0);
    int old=profile_config.move_rpm;
    assert(!trial_begin('X',200));
    trial_ping();
    assert(!trial_begin('A',200) && !trial_begin('T',181) && !trial_begin('X',0));
    assert(trial_begin('X',200) && profile_config.move_rpm<=48);
    for(int i=0;i<8;i++) tick(0,0,0,0);
    assert(trial_active());
    tick(0,0,0,0);
    assert(!trial_active() && !vx && !vy && !wz && strstr(report,"LINK"));
    assert(profile_config.move_rpm==old && !trial_begin('X',200));
    trial_ping();
    assert(trial_begin('X',200));
    tick(0,50,0,0);
    assert(!trial_active() && strstr(report,"OFF_LINE") && !vx && !vy && !wz);
    trial_ping();
    assert(trial_begin('Y',-150));
    gyro_connected=false;
    tick(0,0,0,0);
    assert(!trial_active() && strstr(report,"IMU") && !vx && !vy && !wz);
    reset();
    tick(0,0,0,0);
    trial_ping();
    assert(trial_begin('T',90));
    for(int i=0;i<102 && trial_active();i++) {
        if(i%2==0) trial_ping();
        tick(0,0,0,i<90?100:0);
    }
    assert(!trial_active() && strstr(report,"DONE") && !vx && !vy && !wz);
    trial_ping();
    assert(trial_begin('X',200));
    for(int i=0;i<38 && trial_active();i++) {
        if(i%2==0) trial_ping();
        tick(i<20?50:0,0,0,0);
    }
    assert(!trial_active() && strstr(report,"DONE") && !vx && !vy && !wz);
    puts("PASS: supervised X/T, link timeout, timer wrap, deviation and IMU dropout");
}

int main(void)
{
    supervised_trial();
    for (int sign = -1; sign <= 1; sign += 2) {
        relative_turn(sign * 90, true);
        relative_turn(sign * 360, true);
        relative_turn(sign * 90, false);
        relative_turn(sign, true);
    }
    assert(travel_profile(2000,96)==96);
    assert(travel_profile(80,96)<96);
    dropout_and_overshoot();
    translation();
    navigation();
    final_six_mm(1);
    final_six_mm(-1);
    waypoint_dwell();
    puts("PASS: relative turns, IMU loss/recovery, settling, timeout, X/Y odometry and line tracking");
    return 0;
}
