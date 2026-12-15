#include "imu_mount.h"
#include <math.h>
#include <stdlib.h>

void imu_samples_add(imu_samples_t *s, const int16_t axes[6])
{
    for (int k=0; k<6; k++) {
        if (!s->count || axes[k]<s->low[k]) s->low[k] = axes[k];
        if (!s->count || axes[k]>s->high[k]) s->high[k] = axes[k];
        s->sum[k] += axes[k];
    }
    s->count++;
}

static bool samples_still(const imu_samples_t *s)
{
    if (s->count != IMU_CAL_SAMPLES) return false;
    for (int k=0; k<3; k++) {
        if (s->high[k]-s->low[k]>800 || s->high[k+3]-s->low[k+3]>100)
            return false;
    }
    return true;
}

/* Fixed-axis calibration never reads the accelerometer, and this sensor's accel is
 * unreliable, so only the three gyro axes decide whether the car was still. */
static bool samples_still_gyro(const imu_samples_t *s)
{
    if (s->count != IMU_CAL_SAMPLES) return false;
    for (int k=3; k<6; k++) {
        if (s->high[k]-s->low[k] > 100) return false;
    }
    return true;
}

/* Diagnostics for the console: 0=ok 1=not still 2=frozen 3=bias out of range. */
int imu_mount_last_reject;
long imu_mount_last_bias;
long imu_mount_last_range;

bool imu_mount_fit_z(const imu_samples_t *s, int z_sign, int32_t up[3], int32_t bias[3])
{
    /* axes = ax, ay, az, gx, gy, gz. Flat mounting always uses gz. */
    imu_mount_last_range = (long)(s->high[5] - s->low[5]);
    imu_mount_last_bias = (long)(s->sum[5] / IMU_CAL_SAMPLES);
    imu_mount_last_reject = 1;
    if ((z_sign != -1 && z_sign != 1) || !samples_still_gyro(s)) return false;
    if (s->high[5] == s->low[5]) { imu_mount_last_reject = 2; return false; }
    if (abs(s->sum[5]) > 260 * IMU_CAL_SAMPLES) { imu_mount_last_reject = 3; return false; }
    int32_t rounding = s->sum[5] < 0 ? -IMU_CAL_SAMPLES/2 : IMU_CAL_SAMPLES/2;
    up[2] = z_sign * 16384;
    up[0] = up[1] = 0;
    bias[2] = (s->sum[5] + rounding) / IMU_CAL_SAMPLES;
    bias[0] = bias[1] = 0;
    imu_mount_last_reject = 0;
    return true;
}

bool imu_mount_fit(const imu_samples_t *s, int32_t up[3], int32_t bias[3])
{
    if (!samples_still(s)) return false;
    int32_t acc[3], gyro[3];
    float mag2 = 0;
    for (int k=0; k<3; k++) {
        acc[k] = s->sum[k]/IMU_CAL_SAMPLES;
        gyro[k] = s->sum[k+3]/IMU_CAL_SAMPLES;
        if (abs(gyro[k])>260) return false;
        mag2 += (float)acc[k]*acc[k];
    }
    float mag = sqrtf(mag2);
    if (mag < 7400 || mag > 9000) return false; /* +/-4g scale, 8192 LSB/g */
    for (int k=0; k<3; k++) {
        up[k] = (int32_t)(acc[k]*16384.0f/mag);
        bias[k] = gyro[k];
    }
    return true;
}

int32_t imu_mount_yaw(const int16_t raw[3], const int32_t up[3], const int32_t bias[3])
{
    int64_t dot = 0;
    for (int k=0; k<3; k++) dot += (int64_t)(raw[k]-bias[k])*up[k];
    return (int32_t)(dot/16384);
}
