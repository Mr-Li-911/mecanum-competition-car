#include "inertial.h"
#include "imu_mount.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <string.h>

int main(void) {
    float level[]={0,8192,0}, tilt[]={2100,7919,0}, bad[]={0,18300,0};
    float shallow[]={956,8137,0}, too_shallow[]={571,8172,0};
    float bias[]={0,0,0};
    float measured_bias[]={-561,343,94};
    float excessive_bias[]={IMU_GYRO_BIAS_LIMIT+1,0,0};
    mounting_t m;
    inertial_t nav={0};
    inertial_t bias_check={0};
    assert(strcmp(inertial_fault_name(INERTIAL_FAULT_HEADING_RANGE),
                  inertial_fault_name(INERTIAL_FAULT_DISPLACEMENT_RANGE)));
    assert(!inertial_mount(&m,level,level));
    assert(!inertial_mount(&m,bad,tilt));
    assert(inertial_mount(&m,level,shallow));      /* about 6.7 deg */
    assert(!inertial_mount(&m,level,too_shallow)); /* about 4.0 deg */
    assert(inertial_mount(&m,level,tilt));
    inertial_t saved={0};
    assert(inertial_restore(&saved,&m,8192.0f,measured_bias));
    assert(saved.ready && saved.gravity==8192.0f && saved.bias[0]==-561.0f);
    assert(saved.mount.forward[0]>.999f && saved.up[1]>.999f);
    float shifted[]={500,8140,0};
    mounting_t adjusted;
    assert(inertial_relevel(&adjusted,&m,shifted));
    assert(adjusted.up[0]>.061f && adjusted.up[1]>.998f && adjusted.forward[0]>.997f);
    assert(inertial_restore(&saved,&adjusted,8192.0f,measured_bias));
    float moved_too_far[]={1500,8060,0};
    assert(!inertial_relevel(&adjusted,&m,moved_too_far));
    assert(!inertial_restore(&saved,&m,8192.0f,excessive_bias));
    assert(!saved.ready && !inertial_restore(&saved,&m,7000.0f,measured_bias));
    assert(!inertial_level(&nav,&m,tilt,bias));
    assert(inertial_level(&nav,&m,level,bias));
    assert(inertial_level(&bias_check,&m,level,measured_bias));
    assert(!inertial_level(&bias_check,&m,level,excessive_bias));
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
    /* Position integration can saturate while the gyro/attitude solution
       remains usable for heading control. */
    assert(inertial_level(&nav,&m,level,bias));
    float paused_x=nav.x, paused_y=nav.y;
    for(int i=0;i<20;i++) {
        int16_t v[6]={32000,8192+i%2,0,0,5895,0};
        assert(inertial_step(&nav,v,10,false));
    }
    assert(fabsf(nav.x-paused_x)<.01f && fabsf(nav.y-paused_y)<.01f);
    assert(nav.heading_valid && nav.displacement_valid);
    assert(nav.yaw>15.0f);
    for(int i=0;i<60;i++) {
        int16_t v[6]={32000,8192+i%2,0,0,0,0};
        assert(inertial_step(&nav,v,10,false));
    }
    assert(nav.heading_valid && !nav.displacement_valid);
    assert(nav.last_fault==INERTIAL_FAULT_DISPLACEMENT_RANGE);
    for(int i=0;i<30;i++) {
        int16_t v[6]={0,8192+i%2,0,0,0,0};
        assert(inertial_step(&nav,v,10,true));
    }
    assert(nav.heading_valid && nav.displacement_valid);
    float kept_yaw=nav.yaw, kept_x=nav.x, kept_y=nav.y;
    assert(inertial_restore(&nav,&m,8192.0f,bias));
    assert(fabsf(nav.yaw-kept_yaw)<.01f && fabsf(nav.x-kept_x)<.01f &&
           fabsf(nav.y-kept_y)<.01f);
    int16_t v[6]={0,8192,0,0,0,0};
    assert(!inertial_step(&nav,v,36,true));
    assert(!nav.heading_valid && !nav.displacement_valid);
    assert(inertial_level(&nav,&m,level,bias));
    for(int i=0;i<20;i++) inertial_step(&nav,v,10,false);
    assert(!nav.ready);
    puts("PASS: side-mounted gravity, tilt, 500 mm IMU integration, rotated axes, stationary reset, sample faults");
}
