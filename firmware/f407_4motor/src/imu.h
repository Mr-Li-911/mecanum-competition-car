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

/* 水平静置标定。z_sign=0 由重力确定竖直方向，平装时可显式指定 +1 或 -1。 */
bool imu_calibrate(int z_sign);

/* 仅在读到本周期三轴陀螺数据时返回 true，delta_cd 为该周期的转角（0.01°）。 */
bool imu_update(uint32_t dt_ms, int32_t *delta_cd);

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

/* 原始加速度/温度，调试用 */
bool imu_read_accel(int16_t *ax, int16_t *ay, int16_t *az);
int16_t imu_temperature_c100(void);

/** 读 WHO_AM_I，返回值；失败返回 -1 */
int  imu_whoami(void);

/** I2C 总线扫描：addr 0x08~0x77，返回找到的个数，found[] 填地址 */
int  imu_i2c_scan(uint8_t *found, int max_n);

/** 总线恢复（SCL 打 9 个时钟解开卡死） */
void imu_i2c_recover(void);

/** 最近一次失败原因：1=SB超时 2=ADDR NACK 3=TXE超时 4=BTF超时 */
int  imu_i2c_last_error(void);

#endif /* IMU_H */
