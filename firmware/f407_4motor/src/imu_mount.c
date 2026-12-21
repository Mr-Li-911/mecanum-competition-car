#include "imu_mount.h"

#include <math.h>
#include <stdlib.h>

void imu_samples_add(imu_samples_t *samples, const int16_t axes[6])
{
    for (int k = 0; k < 6; k++) {
        if (samples->count == 0U || axes[k] < samples->low[k]) {
            samples->low[k] = axes[k];
        }
        if (samples->count == 0U || axes[k] > samples->high[k]) {
            samples->high[k] = axes[k];
        }
        samples->sum[k] += axes[k];
    }
    samples->count++;
}

static bool samples_still(const imu_samples_t *samples)
{
    if (samples->count != IMU_CAL_SAMPLES) {
        return false;
    }
    for (int k = 0; k < 3; k++) {
        if (samples->high[k] - samples->low[k] > 800 ||
            samples->high[k + 3] - samples->low[k + 3] > 100) {
            return false;
        }
    }
    return true;
}

bool imu_mount_fit(const imu_samples_t *samples, int32_t up[3], int32_t bias[3])
{
    if (!samples_still(samples)) {
        return false;
    }

    int32_t accel[3];
    float magnitude_squared = 0.0f;
    for (int k = 0; k < 3; k++) {
        accel[k] = samples->sum[k] / IMU_CAL_SAMPLES;
        bias[k] = samples->sum[k + 3] / IMU_CAL_SAMPLES;
        if (abs(bias[k]) > IMU_GYRO_BIAS_LIMIT) {
            return false;
        }
        magnitude_squared += (float)accel[k] * (float)accel[k];
    }

    const float magnitude = sqrtf(magnitude_squared);
    if (magnitude < 7400.0f || magnitude > 9000.0f) { /* +/-4 g, 8192 LSB/g */
        return false;
    }
    for (int k = 0; k < 3; k++) {
        up[k] = (int32_t)(accel[k] * 16384.0f / magnitude);
    }
    return true;
}
