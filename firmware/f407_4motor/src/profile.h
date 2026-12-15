#ifndef PROFILE_H
#define PROFILE_H
#include <stdint.h>
#include <stdbool.h>
typedef struct {
    int32_t move_rpm, path_rpm, accel, decel, kp100;
} profile_config_t;
#define PROFILE_DEFAULT {96, 144, 140, 220, 400}
extern profile_config_t profile_config;
int32_t profile_slew(float *rpm, float goal, uint32_t ms);
bool profile_valid(const profile_config_t *p);
/* error in mm or tenths of degrees; scale converts one chassis RPM to units/s. */
int32_t profile_step(float *rpm, float error, float scale, int cap, int crawl, uint32_t ms);
#endif
