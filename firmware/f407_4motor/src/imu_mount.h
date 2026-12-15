#ifndef IMU_MOUNT_H
#define IMU_MOUNT_H
#include <stdbool.h>
#include <stdint.h>
#define IMU_CAL_SAMPLES 160
typedef struct {
    int32_t sum[6];
    int16_t low[6], high[6];
    unsigned count;
} imu_samples_t;
void imu_samples_add(imu_samples_t *samples, const int16_t axes[6]);
bool imu_mount_fit(const imu_samples_t *samples, int32_t up[3], int32_t bias[3]);
/* Explicit flat mounting only. +1 = chip facing up, -1 = chip facing down. */
bool imu_mount_fit_z(const imu_samples_t *samples, int z_sign, int32_t up[3], int32_t bias[3]);
int32_t imu_mount_yaw(const int16_t raw[3], const int32_t up[3], const int32_t bias[3]);
/* Diagnostics of the last imu_mount_fit_z() call: 0=ok 1=not still 2=frozen 3=bias. */
extern int  imu_mount_last_reject;
extern long imu_mount_last_bias;
extern long imu_mount_last_range;
#endif
