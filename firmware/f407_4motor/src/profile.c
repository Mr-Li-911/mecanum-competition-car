#include "profile.h"
#include <math.h>

profile_config_t profile_config = PROFILE_DEFAULT;

bool profile_valid(const profile_config_t *p)
{
    return p->move_rpm >= 5 && p->move_rpm <= 240 &&
           p->path_rpm >= 5 && p->path_rpm <= 240 &&
           p->accel >= 10 && p->accel <= 800 && p->decel >= 10 && p->decel <= 1000 &&
           p->kp100 >= 10 && p->kp100 <= 2000;
}

int32_t profile_step(float *rpm, float error, float scale, int cap, int crawl, uint32_t ms)
{
    float dt = (float)ms / 1000.0f;
    float distance = fabsf(error) / scale;
    float decel = (float)profile_config.decel;
    /* Reserve one control interval for detection and braking. */
    float margin = decel * dt;
    float brake = sqrtf(margin * margin + 2.0f * decel * distance) - margin;
    float goal = distance * (float)profile_config.kp100 / 100.0f;
    if (goal > brake) goal = brake;
    if (error != 0 && goal < crawl) goal = (float)crawl;
    if (goal > cap) goal = (float)cap;
    if (error < 0) goal = -goal;

    return profile_slew(rpm, goal, ms);
}

int32_t profile_slew(float *rpm, float goal, uint32_t ms)
{
    float dt = (float)ms / 1000.0f;
    /* Decelerate to zero before changing direction. */
    if (goal * *rpm < 0) goal = 0;
    float delta = goal - *rpm;
    float limit = (fabsf(goal) > fabsf(*rpm) ? (float)profile_config.accel : (float)profile_config.decel) * dt;
    if (delta > limit) delta = limit;
    if (delta < -limit) delta = -limit;
    *rpm += delta;
    return (int32_t)(*rpm + (*rpm >= 0 ? 0.5f : -0.5f));
}
