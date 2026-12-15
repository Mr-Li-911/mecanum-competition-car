#pragma once
#include <stdint.h>
#include <stdbool.h>
typedef struct { float up[3], forward[3]; } mounting_t;
typedef struct {
    mounting_t mount;
    float gravity, bias[3], up[3], x,y,vx,vy,ax,ay,yaw,rate;
    unsigned quiet_ms, repeated_ms;
    unsigned leg_ms;
    float trim_x,trim_y;
    bool tracking;
    int16_t last[6];
    bool ready;
} inertial_t;

/* Board acceleration in raw +/-4g units, calibrated on a level chassis.
 * Tilt nose UP, keeping the rear axle horizontal, to identify vehicle +X. */
bool inertial_mount(mounting_t *out, const float level[3], const float raised[3]);
bool inertial_level(inertial_t *s, const mounting_t *m, const float level[3], const float bias[3]);
bool inertial_step(inertial_t *s, const int16_t raw[6], unsigned ms, bool neutral);
void inertial_zero(inertial_t *s);
void inertial_begin(inertial_t *s);
