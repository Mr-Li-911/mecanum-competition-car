#include "imu_mount.h"
#include <assert.h>
#include <stdlib.h>
#include <stdio.h>

static void check(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz)
{
    int16_t axes[] = {ax,ay,az,30,-20,90};
    int32_t up[3], bias[3];
    imu_samples_t samples = {0};
    for (int i=0; i<IMU_CAL_SAMPLES; i++) imu_samples_add(&samples,axes);
    assert(imu_mount_fit(&samples,up,bias));
    assert(imu_mount_yaw(axes+3,up,bias)==0);
    int16_t left[] = {30+gx,-20+gy,90+gz};
    int16_t right[] = {30-gx,-20-gy,90-gz};
    assert(abs(imu_mount_yaw(left,up,bias)-6550)<=2);
    assert(abs(imu_mount_yaw(right,up,bias)+6550)<=2);
    samples.high[4]+=120;
    assert(!imu_mount_fit(&samples,up,bias));
}
static void check_flat_mount(void)
{
    /* Measured level means, with small deterministic Z gyro noise. */
    int16_t a[6] = {-11181,-9925,-10792,832,648,52};
    int32_t up[3], bias[3];
    imu_samples_t s = {0};
    for (int i=0; i<IMU_CAL_SAMPLES; i++) {
        a[5] = i%2 ? 54 : 50;
        imu_samples_add(&s,a);
    }
    assert(!imu_mount_fit(&s,up,bias));
    assert(!imu_mount_fit_z(&s,0,up,bias));
    assert(!imu_mount_fit_z(&s,-2,up,bias));
    assert(imu_mount_fit_z(&s,-1,up,bias));
    assert(up[0]==0 && up[1]==0 && up[2]==-16384);
    assert(bias[0]==0 && bias[1]==0 && bias[2]==52);
    int16_t g[3]={-3500,7200,52};
    assert(imu_mount_yaw(g,up,bias)==0);
    g[2] = 52-5895;
    assert(imu_mount_yaw(g,up,bias)==5895);
    g[2] = 52+5895;
    assert(imu_mount_yaw(g,up,bias)==-5895);
    assert(imu_mount_fit_z(&s,1,up,bias));
    assert(imu_mount_yaw(g,up,bias)==5895);
    imu_samples_t bad = s;
    bad.count--;
    assert(!imu_mount_fit_z(&bad,-1,up,bias));
    bad = s; bad.high[5]=bad.low[5]=52;
    assert(!imu_mount_fit_z(&bad,-1,up,bias));
    bad = s; bad.high[1]+=801;
    /* Fixed-axis calibration ignores the accelerometer, so accel swing cannot block it. */
    assert(imu_mount_fit_z(&bad,-1,up,bias));
    bad = s; bad.high[5]+=101;
    assert(!imu_mount_fit_z(&bad,-1,up,bias));
    bad = s; bad.low[5]-=101;
    assert(!imu_mount_fit_z(&bad,-1,up,bias));
    bad = s; bad.sum[5]=-261*IMU_CAL_SAMPLES;
    assert(!imu_mount_fit_z(&bad,-1,up,bias));
    bad.sum[5]=-53*IMU_CAL_SAMPLES+1;
    assert(imu_mount_fit_z(&bad,-1,up,bias) && bias[2]==-53);
}

int main(void)
{
    check_flat_mount();
    check(0,0,-8192,0,0,-6550);
    check(8192,0,0,6550,0,0);
    check(0,5793,5793,0,4632,4632);
    imu_samples_t s = {0}; int32_t up[3], bias[3];
    assert(!imu_mount_fit(&s,up,bias));
    s.count = IMU_CAL_SAMPLES; assert(!imu_mount_fit(&s,up,bias));
    puts("PASS: gravity and fixed Z mounts, yaw polarity, biases, frozen and disturbed samples");
}
