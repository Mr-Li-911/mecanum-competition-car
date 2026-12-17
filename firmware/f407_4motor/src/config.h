/**
 * config.h -- 参数与路径的掉电保存（STM32F407 内部 Flash 最后扇区）
 *
 * 存放内容：
 *   - 里程计标定系数 KX / KY / KW
 *   - 是否上电自动跑
 *   - 是否循环跑
 *   - 路径点（最多 16 个）
 *   - 最近一次成功的 IMU 安装方向与陀螺仪零偏
 *
 * Flash 地址：0x080E0000（扇区 11，128KB）。
 */
#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>
#include <stdbool.h>
#include "profile.h"
#include "servo.h"

#define CFG_MAX_POINTS   16
#define CFG_MAGIC        0x314E4156UL   /* 'VAN1' */
#define CFG_IMU_MAGIC    0x314D5549UL   /* 'IUM1' */

/** Appended after the servo block so earlier configuration bytes stay readable. */
typedef struct {
    uint32_t magic;
    float up[3], forward[3], gravity, bias[3];
    uint32_t crc;
} cfg_imu_t;

typedef struct {
    int32_t x_mm;
    int32_t y_mm;
    int32_t deg10;
    int32_t dwell_ms;       /* 到达该点后停留时间 */
} cfg_point_t;

typedef struct {
    uint32_t magic;
    int32_t  kx;            /* 里程计标定 x1000 */
    int32_t  ky;
    int32_t  kw;
    uint8_t  auto_run;      /* 1 = 上电自动跑路径 */
    uint8_t  loop_run;      /* 1 = 跑完循环重复 */
    uint8_t  path_len;
    uint8_t  reserved;
    cfg_point_t pts[CFG_MAX_POINTS];
    uint32_t crc;           /* 简单校验（累加） */
    uint32_t ext_version;
    profile_config_t profile;
    int32_t wheel_kp100, wheel_ki100;
    int32_t up_q14[3], gyro_bias[3];   /* Level installation vector and stationary biases */
    int32_t step_limit_ma;             /* 0 until the motor rating is supplied */
    uint32_t ext_crc;
    /* Keep the complete v1.1 prefix and checksum readable by earlier builds. */
    servo_limits_t servo[SERVO_COUNT];
    int16_t gimbal_boot_deg;
    uint32_t servo_crc;
    cfg_imu_t imu_cal;
} cfg_t;

/** 从 Flash 读取；magic/crc 不对则填默认值并返回 false */
bool config_load(void);

/** 写回 Flash；返回 true 表示成功 */
bool config_save(void);

/* Separate from cfg_t so legacy calibration CRCs and offsets stay intact.
 * offset = encoder counts to the camera setpoint, positive for descent. */
typedef struct {
    int32_t position, offset;
} lift_checkpoint_t;
bool config_lift_read(lift_checkpoint_t *out);
bool config_lift_write(const lift_checkpoint_t *point);

cfg_t *config_get(void);

/** 恢复出厂默认（路径=空，自动跑=关，标定=48/47/14） */
void config_reset_default(void);

#endif /* CONFIG_H */
