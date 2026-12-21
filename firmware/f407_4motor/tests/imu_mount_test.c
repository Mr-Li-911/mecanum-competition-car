#include "imu_mount.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static void check_fit(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz)
{
    const int16_t sample[6] = {ax, ay, az, gx, gy, gz};
    imu_samples_t samples = {0};
    for (int i = 0; i < IMU_CAL_SAMPLES; i++) {
        imu_samples_add(&samples, sample);
    }
    int32_t up[3], bias[3];
    assert(imu_mount_fit(&samples, up, bias));
    assert(bias[0] == gx && bias[1] == gy && bias[2] == gz);
    assert(llabs((long)up[0] * up[0] + (long)up[1] * up[1] + (long)up[2] * up[2] -
                 16384L * 16384L) < 200000L);
}

int main(void)
{
    check_fit(0, 0, -8192, 0, 0, -65);
    check_fit(8192, 0, 0, 65, 0, 0);
    check_fit(0, 5793, 5793, 0, 46, 46);

    /* Installed side mount: static offsets above the old 260-count limit. */
    int16_t side[6] = {-8172, 64, -409, -561, 343, 94};
    imu_samples_t samples = {0};
    for (int i = 0; i < IMU_CAL_SAMPLES; i++) {
        side[0] = (int16_t)(-8172 + ((i & 1) ? 3 : -3));
        side[4] = (int16_t)(343 + ((i & 1) ? 1 : -1));
        imu_samples_add(&samples, side);
    }
    int32_t up[3], bias[3];
    assert(imu_mount_fit(&samples, up, bias));
    assert(bias[0] == -561 && bias[1] == 343 && bias[2] == 94);

    imu_samples_t disturbed = samples;
    disturbed.high[5] += 120;
    assert(!imu_mount_fit(&disturbed, up, bias));
    imu_samples_t over = samples;
    over.sum[3] = (IMU_GYRO_BIAS_LIMIT + 1) * IMU_CAL_SAMPLES;
    assert(!imu_mount_fit(&over, up, bias));

    imu_samples_t empty = {0};
    assert(!imu_mount_fit(&empty, up, bias));
    empty.count = IMU_CAL_SAMPLES; /* count without samples: frozen / invalid */
    assert(!imu_mount_fit(&empty, up, bias));
    puts("PASS: gravity fit, installed bias, stillness, range and incomplete samples");
}
