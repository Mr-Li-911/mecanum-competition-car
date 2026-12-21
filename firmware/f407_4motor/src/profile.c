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
/* Reserve one control cycle plus sensor and actuator delay; derate the
 * nominal deceleration. Units match error (mm or tenths of degrees).
 * Stop is irreversible for this leg, even if the estimate later drifts. */
int32_t profile_approach(approach_t *plan,float remaining,float velocity,float scale,
                         int cap,int crawl,unsigned ms,bool angular)
{
    if(scale<.01f) scale=.01f;
    float speed=fmaxf(0,velocity);
    /* Bench sensitivity sweep: 40..160 ms first-order speed response.
       These are conservative model assumptions, not measured constants. */
    float lag=ms*.001f+.160f;
    float decel=fmaxf(1,profile_config.decel*scale*.40f);
    /* Invert d = v * lag + v^2 / (2a) for the NEXT setpoint.
       Reserve extra room if the measured speed exceeds that envelope. */
    float reserve=angular?2.0f:.5f;
    if (remaining<=reserve+speed*(ms*.001f+.110f)) {
        plan->rpm=0;
        plan->slowing=true;
        return 0;
    }
    float delay_loss=decel*lag;
    float allowed=sqrtf(delay_loss*delay_loss+2*decel*(remaining-reserve))-delay_loss;
    if(speed>allowed) allowed=fmaxf(0,allowed-(speed-allowed)*.5f);
    int limit=(int)(allowed/scale);
    if(limit<crawl) limit=crawl;
    if(limit<cap) cap=limit;
    float prior=plan->rpm;
    int32_t next=profile_step(&plan->rpm,remaining,scale,cap,crawl,ms);
    if(plan->rpm<prior) plan->slowing=true;
    if(plan->slowing && plan->rpm>prior) {
        plan->rpm=prior;
        return (int32_t)(prior+.5f);
    }
    return next;
}
