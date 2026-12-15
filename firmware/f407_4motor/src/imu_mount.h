#ifndef IMU_MOUNT_H
#define IMU_MOUNT_H

#include <stdbool.h>
#include <stdint.h>

#define IMU_CAL_SAMPLES 160
/* The installed sensor has a large but stable zero-rate offset (about 18 dps
 * total). Reject a frozen or moving sensor, not that static offset. */
#define IMU_GYRO_BIAS_LIMIT 1200

typedef struct {
    int32_t sum[6];
    int16_t low[6];
    int16_t high[6];
    unsigned count;
} imu_samples_t;

void imu_samples_add(imu_samples_t *samples, const int16_t axes[6]);
bool imu_mount_fit(const imu_samples_t *samples, int32_t up[3], int32_t bias[3]);

#endif
