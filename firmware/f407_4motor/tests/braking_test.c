/* 1D comparison, ideal IMU. First-order plant with a finite deceleration.
 * This is a sensitivity check, not a prediction of real floor traction. */
#include "profile.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>
typedef struct {
    int count, reverse, misses;
    float min, max, peak;
} stats_t;

static void run(stats_t *stats, int cap, int target, float lag, float grip, bool candidate) {
    const float scale=4.224f; /* 1320 CPR, historical KX=48, mm/s/RPM */
    float x=0,v=0,peak=0;
    int old=0;
    bool stopped=false,reverse=false;
    approach_t plan={0};
    for(int i=0;i<900;i++) {
        float remaining=target-roundf(x);
        int demand=0;
        if (!stopped && candidate) {
            bool braking=plan.slowing;
            demand=profile_approach(&plan,remaining,v,scale,cap,8,50,false);
            assert(demand>=0 && demand<=cap);
            if(braking) assert(demand<=old);
            stopped=!demand;
        } else if(!stopped) {
            bool near=fabsf(remaining)<=2;
            stopped=near && fabsf(v)<=12;
            if(!stopped) demand=profile_step(&plan.rpm,near?0:remaining,scale,cap,8,50);
        }
        if(demand<0)reverse=true;
        old=demand;
        /* 10 plant steps per controller tick. Both strategies use the
           same plant, so the comparison isolates the outer loop. */
        for(int j=0;j<10;j++) {
            float a=(demand*scale-v)/lag;
            float bound=scale*profile_config.decel*grip;
            a=fminf(bound,fmaxf(-bound,a));
            x+=.005f*(v+.0025f*a);
            v+=.005f*a;
            peak=fmaxf(peak,x-target);
        }
        if(stopped && fabsf(v)<.02f)break;
    }
    if(candidate) assert(stopped && !reverse);
    float error=x-target;
    if(!stats->count || error<stats->min)stats->min=error;
    if(!stats->count || error>stats->max)stats->max=error;
    if(!stopped || error>5 || error< -5) stats->misses++;
    stats->peak=fmaxf(stats->peak,peak);
    stats->reverse+=reverse;
    stats->count++;
}
int main(void) {
    const int caps[]={24,30,48,96,144},targets[]={200,500,965,1000,2000};
    const float grips[]={.55f,.8f,1};
    puts("RPM strategy   n reverse outside_5mm    min_mm   max_mm peak_over_mm");
    for(int i=0;i<5;i++)for(int m=0;m<=1;m++) {
        stats_t stats={0};
        for(int j=0;j<5;j++)for(int k=0;k<3;k++)for(int t=1;t<=4;t++)
            run(&stats,caps[i],targets[j],.040f*t,grips[k],m);
        if(m) assert(!stats.misses && !stats.reverse && stats.peak<=5);
        printf("%3d %-9s %2d %7d %11d %9.2f %8.2f %10.2f\n",caps[i],
               m?"predict":"baseline",stats.count,stats.reverse,stats.misses,
               stats.min,stats.max,stats.peak);
    }
}
