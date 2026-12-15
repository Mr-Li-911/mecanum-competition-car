#include "inertial.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>

int main(void) {
    float level[]={0,8192,0}, tilt[]={2100,7919,0}, bad[]={0,18300,0};
    float bias[]={0,0,0};
    mounting_t m;
    inertial_t nav={0};
    assert(!inertial_mount(&m,level,level));
    assert(!inertial_mount(&m,bad,tilt));
    assert(inertial_mount(&m,level,tilt));
    assert(!inertial_level(&nav,&m,tilt,bias));
    assert(inertial_level(&nav,&m,level,bias));
    /* 0.5 s accelerate, 0.5 s coast, 0.5 s brake: 500 mm. */
    for(int i=0;i<150;i++) {
        int16_t v[6]={i<50?835:i<100?0:-835,8192+i%2,0,0,0,0};
        assert(inertial_step(&nav,v,10,false));
    }
    assert(fabsf(nav.x-500)<2 && fabsf(nav.y)<.01f && fabsf(nav.vx)<1);
    for(int i=0;i<100;i++) {
        int16_t v[6]={0,8192+i%2,0,0,5895,0};
        assert(inertial_step(&nav,v,10,false));
    }
    assert(fabsf(nav.yaw-90)<.01f);
    for(int i=0;i<50;i++) {
        int16_t v[6]={835,8192+i%2,0,0,0,0};
        assert(inertial_step(&nav,v,10,false));
    }
    assert(fabsf(nav.y-125)<2);
    for(int i=0;i<35;i++) {
        int16_t v[6]={0,8192+i%2,0,0,0,0};
        assert(inertial_step(&nav,v,10,true));
    }
    assert(!nav.vx && !nav.vy);
    /* Inject a constant forward accelerometer offset across the whole leg. */
    assert(inertial_level(&nav,&m,level,bias));
    inertial_begin(&nav);
    for(int i=0;i<176;i++) {
        int16_t v[6]={10+(i<50?835:i<100?0:i<150?-835:0),8192+i%2,0,0,0,0};
        assert(inertial_step(&nav,v,10,i>=150));
    }
    assert(!nav.tracking && nav.trim_x>15 && fabsf(nav.x-500)<2 && nav.vx==0);
    int16_t v[6]={0,8192,0,0,0,0};
    assert(!inertial_step(&nav,v,36,true));
    assert(inertial_level(&nav,&m,level,bias));
    for(int i=0;i<20;i++) inertial_step(&nav,v,10,false);
    assert(!nav.ready);
    puts("PASS: side-mounted gravity, tilt, 500 mm IMU integration, rotated axes, stationary reset, sample faults");
}
