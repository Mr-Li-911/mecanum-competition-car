/* First stage only. The only chassis commands are the three measured moves below. */
#include "stage.h"
#include "competition.h"
#include "esp_reset.h"
#include "imu.h"
#include "k230.h"
#include "log.h"
#include "motion.h"
#include "servo.h"
#include "speed_ctrl.h"
#include "stepper.h"
#include <stdlib.h>

enum {
    SERVO_MS = 800, DEBOUNCE_MS = 30, RELEASE_MS = 1000, STABLE_MS = 260,
    START_MS = 5000, CAMERA_MS = 15000, ZONE_MS = 10000,
    MOVE_MS = 20000, SETTLE_MS = 200, RESET_MS = 120, REBOOT_MS = 1200
};

static const struct {
    int x, y, tolerance;
} path[] = {
    {0, 150, 15}, {-1040, 0, 50}, {0, 100, 15}
};

typedef struct {
    stage_phase_t phase;
    uint32_t since, button_changed, released, zone_seq, resets;
    unsigned leg, zone;
    bool raw, down, armed, released_once;
    const char *reason;
} stage_state_t;

static stage_state_t state;

stage_phase_t stage_phase(void) { return state.phase; }

bool stage_light(void)
{
    return state.phase == OPEN_GIMBAL || state.phase == SET_TRAY || state.phase == OPEN_GRIP ||
           state.phase == WAIT_RELEASE || state.phase == SYNC_CAMERA ||
           state.phase == READ_ZONE;
}

static bool stable(bool stationary)
{
    return stationary && !motion_busy() && imu_ok() && speed_ctrl_is_enabled() &&
           stepper_camera_ready() && imu_data()->quiet_ms >= STABLE_MS &&
           abs(imu_rate_d10()) <= 10;
}

bool stage_ready(bool stationary)
{
    (void)stationary;
    return state.phase == STANDBY && !state.down;
}

void stage_report(uint32_t now)
{
    static const char *const names[] = {
        "BOOT_GIMBAL", "BOOT_GRIP", "BOOT_TRAY", "WAIT_DRIVER", "SET_HEIGHT",
        "WAIT_IMU", "STANDBY", "OPEN_GIMBAL", "SET_TRAY", "OPEN_GRIP",
        "WAIT_RELEASE", "SYNC_CAMERA", "READ_ZONE", "DRIVE", "SETTLE",
        "READ_QR", "RESET_LOW", "RESET_WAIT", "QR_READY", "ZONE2_STOP", "FAILED"
    };
    log_printf("#MISSION,%s,zone=%u,leg=%u,mm=%ld,yaw_cd=%ld,resets=%lu,reason=%s,ms=%lu\r\n",
               names[state.phase], state.zone, state.leg, (long)g_motion_done,
               (long)imu_yaw_cd(), (unsigned long)state.resets, state.reason,
               (unsigned long)now);
}

static void enter(stage_phase_t phase, uint32_t now)
{
    state.phase = phase;
    state.since = now;
    stage_report(now);
}

static void release_servos(void)
{
    servo_release(SERVO_GIMBAL);
    servo_release(SERVO_GRIPPER);
    servo_release(SERVO_STAGE);
}

static bool finished(void)
{
    return state.phase == QR_READY || state.phase == ZONE2_STOP || state.phase == FAILED;
}

static void stop_with(stage_phase_t phase, const char *reason, uint32_t now)
{
    motion_stop();
    if (stepper_busy()) stepper_stop();
    esp_reset_release();
    k230_zone_end();
    release_servos();
    if (phase != QR_READY) competition_cancel();
    state.reason = reason;
    enter(phase, now);
}

void stage_stop(uint32_t now)
{
    if (!finished()) stop_with(FAILED, "STOP", now);
}

void stage_init(uint32_t now)
{
    state = (stage_state_t){.raw=true, .down=true, .reason="NONE"};
    motion_stop();
    esp_reset_init();
    competition_cancel();
    servo_set_angle(SERVO_GIMBAL, 17);
    enter(BOOT_GIMBAL, now);
}

/* Latch eligibility at the first edge, so a press spanning boot cannot start. */
static void button_poll(uint32_t now, bool pressed, bool stationary)
{
    if (pressed != state.raw) {
        state.raw = pressed;
        state.button_changed = now;
        state.armed = pressed && stage_ready(stationary);
    }
    if (pressed == state.down || now - state.button_changed < DEBOUNCE_MS) return;
    state.down = pressed;
    if (!pressed) {
        state.released = now;
        state.released_once = true;
        return;
    }
    if (state.phase == STANDBY) {
        if (!state.armed) {
            log_printf("[MISSION] BUTTON_NOT_READY\r\n");
            return;
        }
        state.released_once = false;
        servo_set_angle(SERVO_GIMBAL, 180);
        enter(OPEN_GIMBAL, now);
    } else if (state.phase >= OPEN_GIMBAL) {
        stage_stop(now);
    }
}

static void drive_next(uint32_t now)
{
    const unsigned i = state.leg++;
    motion_route_move_at(path[i].x, path[i].y, 0);
    if (!motion_busy()) {
        stop_with(FAILED, "MOVE_REJECTED", now);
        return;
    }
    enter(DRIVE, now);
}

static void check_move(uint32_t now, bool stationary)
{
    if (now - state.since >= MOVE_MS) {
        stop_with(FAILED, "MOVE_TIMEOUT", now);
        return;
    }
    if (motion_busy()) return;
    int32_t distance;
    bool recorded;
    motion_get_brake_record(NULL, &distance, &recorded);
    const unsigned i = state.leg - 1;
    const int target = abs(path[i].x) + abs(path[i].y);
    if (g_motion_move_stalled || !recorded || distance < target - path[i].tolerance ||
        distance > target + path[i].tolerance) {
        stop_with(FAILED, g_motion_move_stalled ? "STALL" : "DISTANCE", now);
    } else if (stationary && abs(imu_rate_d10()) <= 10) {
        enter(SETTLE, now);
    }
}

static void begin_scan(uint32_t now)
{
    if (!competition_scan()) {
        stop_with(FAILED, "QR_BUSY", now);
        return;
    }
    enter(READ_QR, now);
}

void stage_poll(uint32_t now, bool pressed, bool stationary)
{
    if (finished()) return;
    button_poll(now, pressed, stationary);
    if (finished()) return;
    const uint32_t age = now - state.since;
    if (state.phase >= DRIVE) {
        if (!imu_ok() || !speed_ctrl_is_enabled() || !stepper_camera_ready()) {
            stop_with(FAILED, "DRIVE_NOT_READY", now);
            return;
        }
        if (abs(imu_yaw_cd()) > 550) {
            stop_with(FAILED, "HEADING", now);
            return;
        }
        if (state.phase != DRIVE && (!stationary || motion_busy())) {
            stop_with(FAILED, "MOVED_WHILE_PARKED", now);
            return;
        }
    }

    switch (state.phase) {
    case BOOT_GIMBAL:
        if (age < SERVO_MS) return;
        servo_set_angle(SERVO_GRIPPER, 110);
        enter(BOOT_GRIP, now);
        break;
    case BOOT_GRIP:
        if (age < SERVO_MS) return;
        servo_set_angle(SERVO_STAGE, 0);
        enter(BOOT_TRAY, now);
        break;
    case BOOT_TRAY:
        if (age < SERVO_MS) return;
        release_servos();
        enter(STANDBY, now);
        break;
    case WAIT_DRIVER:
    case WAIT_IMU:
        break;
    case STANDBY:
        break;
    case OPEN_GIMBAL:
        if (age < SERVO_MS) return;
        if (!stepper_prepare_camera()) {
            stop_with(FAILED, "HEIGHT_FAILED", now);
            return;
        }
        enter(SET_HEIGHT, now);
        break;
    case SET_HEIGHT:
        if (age < SERVO_MS) return;
        if (!stepper_busy() && !stepper_camera_ready()) {
            stop_with(FAILED, "HEIGHT_FAILED", now);
            return;
        }
        servo_set_angle(SERVO_STAGE, 0);
        enter(SET_TRAY, now);
        break;
    case SET_TRAY:
        if (age < SERVO_MS) return;
        servo_set_angle(SERVO_GRIPPER, 110);
        enter(OPEN_GRIP, now);
        break;
    case OPEN_GRIP:
        if (age >= SERVO_MS) enter(WAIT_RELEASE, now);
        break;
    case WAIT_RELEASE:
        if (stepper_busy()) return;
        if (!stepper_camera_ready()) {
            stop_with(FAILED, "HEIGHT_FAILED", now);
            return;
        }
        if (!state.released_once || state.raw || state.down || now - state.released < RELEASE_MS) return;
        if (stable(stationary)) {
            enter(SYNC_CAMERA, now);
        } else if (now - state.released >= START_MS) {
            stop_with(FAILED, "START_NOT_READY", now);
        }
        break;
    case SYNC_CAMERA:
        if (age >= CAMERA_MS) {
            stop_with(FAILED, "K230_TIMEOUT", now);
        } else if (!k230_ready()) {
            if (k230_state() != K_WAIT_STOP) k230_request("STOP");
        } else if (stable(stationary) && !state.raw) {
            state.zone_seq = k230_zone_sequence();
            if (k230_zone_begin()) enter(READ_ZONE, now);
        }
        break;
    case READ_ZONE:
        if (!stationary || motion_busy()) {
            stop_with(FAILED, "MOVED_IN_ZONE", now);
            return;
        }
        if (age >= ZONE_MS) {
            stop_with(FAILED, "ZONE_TIMEOUT", now);
            return;
        }
        if (k230_zone_sequence() == state.zone_seq) return;
        state.zone = k230_zone();
        k230_zone_end();
        if (state.zone == 2) {
            stop_with(ZONE2_STOP, "ZONE_2", now);
        } else if (state.zone != 1) {
            stop_with(FAILED, "ZONE_UNKNOWN", now);
        } else if (!stable(stationary) || state.raw) {
            stop_with(FAILED, "START_NOT_READY", now);
        } else {
            motion_reset_pose();
            drive_next(now);
        }
        break;
    case DRIVE:
        check_move(now, stationary);
        break;
    case SETTLE:
        if (age < SETTLE_MS || state.raw) return;
        if (abs(imu_rate_d10()) > 10) {
            stop_with(FAILED, "ROTATING", now);
        } else if (state.leg < sizeof path / sizeof path[0]) {
            drive_next(now);
        } else {
            begin_scan(now);
        }
        break;
    case READ_QR: {
        if (competition_scan_pending()) return;
        task_code_t task;
        if (competition_get_task(&task)) {
            stop_with(QR_READY, "QR_OK", now);
        } else {
            ++state.resets;
            esp_reset_assert();
            enter(RESET_LOW, now);
        }
        break;
    }
    case RESET_LOW:
        if (age < RESET_MS) return;
        esp_reset_release();
        enter(RESET_WAIT, now);
        break;
    case RESET_WAIT:
        if (age >= REBOOT_MS && !state.raw) begin_scan(now);
        break;
    case QR_READY:
    case ZONE2_STOP:
    case FAILED:
        break;
    }
}
