#pragma once
#include <stdint.h>
#include <stdbool.h>
typedef struct { float up[3], forward[3]; } mounting_t;

typedef enum {
    INERTIAL_FAULT_NONE = 0,
    INERTIAL_FAULT_SAMPLE_INTERVAL,
    INERTIAL_FAULT_SAMPLE_IO,
    INERTIAL_FAULT_SAMPLE_REPEATED,
    INERTIAL_FAULT_ACCEL_RANGE,
    INERTIAL_FAULT_GYRO_RANGE,
    INERTIAL_FAULT_ATTITUDE,
    INERTIAL_FAULT_HEADING_RANGE,
    INERTIAL_FAULT_DISPLACEMENT_RANGE,
} inertial_fault_t;

typedef struct {
    mounting_t mount;
    float gravity, bias[3], up[3], x,y,vx,vy,ax,ay,yaw,rate;
    unsigned quiet_ms, repeated_ms;
    unsigned leg_ms;
    float trim_x,trim_y;
    bool tracking;
    int16_t last[6];
    bool ready;              /* 兼容旧调用，等同于 heading_valid */
    bool heading_valid;
    bool displacement_valid;
    bool translation_inhibit;
    inertial_fault_t last_fault;
} inertial_t;

/* Board acceleration in raw +/-4g units, calibrated on a level chassis.
 * Tilt nose UP by 5..30 deg (prefer 10..15), keeping the rear axle
 * horizontal, to identify vehicle +X. */
bool inertial_mount(mounting_t *out, const float level[3], const float raised[3]);
bool inertial_level(inertial_t *s, const mounting_t *m, const float level[3], const float bias[3]);
/** Re-level the saved mount against current static gravity (within 5 deg). */
bool inertial_relevel(mounting_t *out, const mounting_t *saved, const float gravity[3]);
bool inertial_restore(inertial_t *s, const mounting_t *m, float gravity, const float bias[3]);
bool inertial_step(inertial_t *s, const int16_t raw[6], unsigned ms, bool neutral);
void inertial_zero(inertial_t *s);
void inertial_begin(inertial_t *s);
void inertial_set_translation_inhibit(inertial_t *s, bool inhibited);
const char *inertial_fault_name(inertial_fault_t fault);
