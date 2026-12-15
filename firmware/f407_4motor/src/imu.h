/**
 * imu.h -- MPU-6050 (GY-521) 驱动接口
 *
 * 硬件连接（I2C2）：
 *   PB10 -> SCL
 *   PB11 -> SDA
 *   3V3  -> VCC
 *   GND  -> GND
 *   AD0  -> GND（地址 0x68）
 */
#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

/* 初始化 I2C + MPU6050。返回 false 表示没检测到器件 */
bool imu_init(void);

#include "inertial.h"
/* Stage 0 level, 1 nose up, 2 level again or refresh bias on a known mount. */
bool imu_setup(unsigned stage);
/** Restore the saved mount and zero-rate bias when still on the calibrated level pose. */
bool imu_restore_saved(void);
void imu_set_mount(const mounting_t *mount);
const mounting_t *imu_mount(void);
const inertial_t *imu_data(void);
void imu_poll(bool neutral);
void imu_reset_pose(void);
void imu_begin_leg(void);
bool imu_sample(int16_t axes[6]);
/* 航向角，单位 0.01 度，累加值 */
int32_t imu_yaw_cd(void);

/* 航向角，单位 0.1 度（给上层用）*/
int32_t imu_yaw_d10(void);

/* 车体偏航角速度，单位 0.1 度/秒 */
int32_t imu_rate_d10(void);

/* 是否可用 */
bool imu_ok(void);

/* 零点重置（不清零偏）*/
void imu_zero_yaw(void);

#endif /* IMU_H */
