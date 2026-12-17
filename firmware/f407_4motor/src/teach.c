/* RoutePad manual survey: one authenticated, deadman-controlled leg at a time. */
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
#include "motor.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DEADMAN_MS 400U
#define DEG_TO_RAD 0.01745329252f

/* Keep these values in sync with the three gear labels in RoutePad. */
static const uint8_t move_rpm[3] = {32, 64, 96};
static const uint8_t turn_rpm[3] = {18, 36, 54};

static uint32_t beat, began, released, last_control;
static unsigned key, sequence, generation, count, release_ms;
static char direction;
static int rpm;
static float start_x, start_y, start_h;
static bool hold_heading;
static float release_x, release_y, release_h;
static bool moving, settling, recording, finished;
static const char *status;
static char leg[108];

static bool is_turn(char d) { return d == 'Q' || d == 'E'; }
static bool is_direction(char d) { return d && strchr("FBLRQE", d); }
static int leg_limit(char d) { return is_turn(d) ? 1800 : 2000; }

static bool resting(void)
{
    if (nav_busy() || motion_busy() || stepper_busy() || !speed_ctrl_is_enabled()) {
        return false;
    }
    for (int i = 0; i < 4; i++) {
        if (speed_ctrl_get(i)->target || motor_get_duty(i) || abs(encoder_get_rpm(i)) > 2) {
            return false;
        }
    }
    return true;
}

bool teach_active(void) { return recording; }

static void brake(void)
{
    chassis_stop();
    moving = false;
}

void teach_stop(const char *reason)
{
    brake();
    speed_ctrl_set_start_boost(false);
    settling = recording = finished = false;
    key = 0;
    status = reason;
}

void teach_init(void)
{
    count = 0U;
    leg[0] = 0;
    imu_set_mount(NULL);
    teach_stop("IDLE");
}

void teach_mark_restored(void)
{
    if (!recording) {
        finished = false;
        key = 0U;
        status = "READY";
    }
}

static void report(void)
{
    const inertial_t *ins = imu_data();
    const mounting_t *mount = imu_mount();

    if (leg[0] && recording && !moving) {
        log_printf("%s\r\n", leg);
    }
    log_printf("#T,%s,%lu,%u,%u,%c,%d,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%d,%d,%d,%d,%u,%d,%d,%d,%s\r\n",
               recording ? (moving ? "MOVE" : settling ? "WAIT" : "REC") :
                           finished ? "END" : "OFF",
               (unsigned long)millis(), key, sequence, moving ? direction : 'S',
               moving ? rpm : 0, count, ins->quiet_ms, lroundf(ins->x), lroundf(ins->y),
               (long)imu_yaw_d10(), lroundf(ins->vx), lroundf(ins->vy),
               lroundf(ins->ax), lroundf(ins->ay), (long)imu_rate_d10(),
               (int)encoder_get_rpm(0), (int)encoder_get_rpm(1),
               (int)encoder_get_rpm(2), (int)encoder_get_rpm(3), (unsigned)imu_displacement_ok(),
               mount ? (int)(1000.0f * mount->up[0]) : 0,
               mount ? (int)(1000.0f * mount->up[1]) : 0,
               mount ? (int)(1000.0f * mount->up[2]) : 0, status);
}

static void begin_leg(char d, int speed)
{
    if (!imu_displacement_ok()) {
        teach_stop("IMU_DISPLACEMENT");
        return;
    }
    const inertial_t *ins = imu_data();
    start_x = ins->x;
    start_y = ins->y;
    start_h = ins->yaw;
    hold_heading = !is_turn(d) && imu_ok();
    imu_begin_leg();
    speed_ctrl_set_start_boost(true);
    direction = d;
    rpm = speed;
    began = millis();
    last_control = began - 40U;
    moving = true;
    settling = false;
    status = "OK";
}

static void to_body(float dx, float dy, float *x, float *y)
{
    const float angle = start_h * DEG_TO_RAD;
    *x = dx * cosf(angle) + dy * sinf(angle);
    *y = -dx * sinf(angle) + dy * cosf(angle);
}

static void release(void)
{
    const inertial_t *ins = imu_data();
    brake();
    settling = true;
    released = millis();
    release_ms = ins->leg_ms;
    release_x = ins->x;
    release_y = ins->y;
    release_h = ins->yaw;
}

static void settle(uint32_t now)
{
    if (!imu_displacement_ok()) {
        teach_stop("IMU_DISPLACEMENT");
        return;
    }
    const inertial_t *ins = imu_data();
    if (now - released > 2000U) {
        teach_stop("UNSTABLE");
        return;
    }
    if (now - released < 350U || !resting() || ins->quiet_ms < 260U || ins->tracking) {
        return;
    }

    float dx, dy, trim_x, trim_y, tail_x, tail_y;
    to_body(ins->x - start_x, ins->y - start_y, &dx, &dy);
    to_body(ins->trim_x, ins->trim_y, &trim_x, &trim_y);
    const float trim = ins->leg_ms ? (float)release_ms / ins->leg_ms : 0.0f;
    to_body(ins->x - release_x + ins->trim_x * trim * trim,
            ins->y - release_y + ins->trim_y * trim * trim, &tail_x, &tail_y);

    const float angle = ins->yaw - start_h;
    const int sign = direction == 'B' || direction == 'R' || direction == 'E' ? -1 : 1;
    const bool turn = is_turn(direction);
    const bool lateral = direction == 'L' || direction == 'R';
    const float along = sign * (turn ? angle * 10.0f : lateral ? dy : dx);
    const bool suspect =
        along < (turn ? 30.0f : 12.0f) || along > leg_limit(direction) ||
        hypotf(trim_x, trim_y) > fmaxf(8.0f, 0.05f * hypotf(dx, dy)) ||
        (turn ? hypotf(dx, dy) > 15.0f
              : fabsf(angle) > 2.0f || fabsf(direction == 'F' || direction == 'B' ? dy : dx) > 10.0f);

    count++;
    snprintf(leg, sizeof leg, "#L,%u,%u,%c,%lu,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u",
             key, count, direction, (unsigned long)(released - began), ins->leg_ms,
             lroundf(dx * 10.0f), lroundf(dy * 10.0f), lroundf(angle * 100.0f),
             lroundf((dx + trim_x) * 10.0f), lroundf((dy + trim_y) * 10.0f),
             lroundf(tail_x * 10.0f), lroundf(tail_y * 10.0f),
             lroundf((ins->yaw - release_h) * 100.0f), (unsigned)suspect);
    status = suspect ? "RECHECK" : "LEG";
    settling = false;
}

void teach_poll(void)
{
    if (!recording) {
        return;
    }
    const uint32_t now = millis();
    if (now - beat >= DEADMAN_MS) {
        teach_stop("LINK");
        return;
    }
    if (settling) {
        settle(now);
        return;
    }
    if (!moving || now - last_control < 40U) {
        return;
    }

    last_control = now;
    const int ramp = 7 + (int)((now - began) / 14U);
    const int desired = (direction == 'B' || direction == 'R' || direction == 'E' ? -1 : 1) *
                        (rpm < ramp ? rpm : ramp);
    int turn = is_turn(direction) ? desired : 0;
    if (hold_heading) {
        if (!imu_ok()) {
            teach_stop("IMU_HEADING");
            return;
        }
        turn = motion_heading_hold(lroundf(start_h * 10.0f));
        // Keep each wheel driving in its intended direction during ramp-up.
        const int limit = abs(desired) / 3;
        if (turn > limit) turn = limit;
        if (turn < -limit) turn = -limit;
    }
    chassis_set_velocity(direction == 'F' || direction == 'B' ? desired : 0,
                         direction == 'L' || direction == 'R' ? desired : 0,
                         turn);
}

static int hex_value(const char *p, int digits)
{
    int value = 0;
    while (digits--) {
        const char c = *p++;
        if (c >= '0' && c <= '9') value = value * 16 + c - '0';
        else if (c >= 'A' && c <= 'F') value = value * 16 + c - 'A' + 10;
        else return -1;
    }
    return value;
}

static uint8_t crc8(const char *p, unsigned len)
{
    uint8_t crc = 0U;
    while (len--) {
        crc ^= (uint8_t)*p++;
        for (int bit = 0; bit < 8; bit++) {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80U) ? 0x07U : 0U));
        }
    }
    return crc;
}

/* ~V + session(4 hex) + next sequence(4 hex) + direction + gear + CRC8(2 hex). */
static void packet(const char *p)
{
    if (!recording) {
        return;
    }
    if (millis() - beat >= DEADMAN_MS) {
        teach_stop("LINK");
        return;
    }
    if (strlen(p) != 14U || hex_value(p + 2, 4) != (int)key ||
        hex_value(p + 6, 4) != (int)((sequence + 1U) & 65535U) ||
        hex_value(p + 12, 2) != crc8(p, 12U) || p[11] < '1' || p[11] > '3') {
        teach_stop("FRAME");
        return;
    }

    const char d = p[10];
    sequence = (sequence + 1U) & 65535U;
    beat = millis();
    if (d == 'S') {
        if (moving) {
            release();
        }
        return;
    }
    if (!is_direction(d) || settling || (moving && d != direction)) {
        teach_stop("INPUT");
        return;
    }
    if (!moving) {
        if (!resting()) {
            teach_stop("BUSY");
            return;
        }
        if (!imu_displacement_ok()) {
            teach_stop("IMU_DISPLACEMENT");
            return;
        }
        const int gear = p[11] - '1';
        begin_leg(d, is_turn(d) ? turn_rpm[gear] : move_rpm[gear]);
    }
}

void teach_command(const char *p)
{
    if (!strcmp(p, "~X")) {
        teach_stop("STOP");
    } else if (!strcmp(p, "~?")) {
        /* 空闲查询：状态在函数末尾统一回传。 */
    } else if (!strncmp(p, "~V", 2)) {
        packet(p);
    } else if (recording && !strcmp(p, "~E") && !moving && !settling && resting()) {
        if (!imu_displacement_ok() || millis() - beat >= DEADMAN_MS) {
            teach_stop("STALE");
        } else {
            recording = false;
            finished = true;
            status = "DONE";
            brake();
            speed_ctrl_set_start_boost(false);
        }
    } else if (recording) {
        teach_stop("INPUT");
    } else if (!resting()) {
        status = "BUSY";
    } else if (!strcmp(p, "~0") || !strcmp(p, "~1") || !strcmp(p, "~2")) {
        const unsigned stage = (unsigned)(p[1] - '0');
        finished = false;
        key = 0U;
        if (imu_setup(stage)) {
            motion_reset_pose();
            status = stage == 0U ? "LEVEL" : stage == 1U ? "TILT" : "READY";
        } else {
            status = "CAL_ERR";
        }
    } else if (!strcmp(p, "~A")) {
        count = 0U;
        leg[0] = 0;
        motion_reset_pose();
        key = ((millis() ^ (++generation * 40503U)) % 65535U) + 1U;
        sequence = 0U;
        beat = millis();
        recording = true;
        status = "OK";
        moving = settling = finished = false;
    } else {
        status = "DENIED";
    }
    report();
}
