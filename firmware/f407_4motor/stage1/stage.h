#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BOOT_GIMBAL, BOOT_GRIP, BOOT_TRAY, WAIT_DRIVER, SET_HEIGHT, WAIT_IMU,
    STANDBY, OPEN_GIMBAL, SET_TRAY, OPEN_GRIP, WAIT_RELEASE, SYNC_CAMERA,
    READ_ZONE, DRIVE, SETTLE, READ_QR, RESET_LOW, RESET_WAIT,
    QR_READY, ZONE2_STOP, FAILED
} stage_phase_t;

void stage_init(uint32_t now);
void stage_poll(uint32_t now, bool pressed, bool stationary);
stage_phase_t stage_phase(void);
bool stage_light(void);
bool stage_ready(bool stationary);
void stage_report(uint32_t now);
void stage_stop(uint32_t now);
void stage_serial_poll(void);
void stage_serial_init(void);
