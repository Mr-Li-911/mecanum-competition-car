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

typedef struct {
    bool sensor_ok;
    bool heading_valid;
    bool displacement_valid;
    uint32_t sample_interval_ms;
    inertial_fault_t first_fault;
    uint32_t first_fault_ms;
    uint32_t first_fault_interval_ms;
    const char *first_fault_phase;
    inertial_fault_t last_fault;
    uint32_t last_fault_ms;
    uint32_t fault_count;
    uint32_t sample_duration_us;
    uint32_t sample_duration_max_us;
    uint32_t sample_duration_avg_us;
    uint32_t sample_count;
    uint32_t delayed_intervals;
    uint32_t skipped_intervals;
    bool recovered;
} imu_health_t;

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
void imu_set_translation_inhibit(bool inhibited);
bool imu_sample(int16_t axes[6]);
/* 航向角，单位 0.01 度，累加值 */
int32_t imu_yaw_cd(void);

/* 航向角，单位 0.1 度（给上层用）*/
int32_t imu_yaw_d10(void);

/* 车体偏航角速度，单位 0.1 度/秒 */
int32_t imu_rate_d10(void);

/* 是否可用 */
bool imu_ok(void);
bool imu_displacement_ok(void);
const imu_health_t *imu_health(void);
const char *imu_heading_fault_name(void);
const char *imu_displacement_fault_name(void);
void imu_set_motion_phase(const char *phase);
const char *imu_motion_phase(void);

/* 零点重置（不清零偏）*/
void imu_zero_yaw(void);

#endif /* IMU_H */
