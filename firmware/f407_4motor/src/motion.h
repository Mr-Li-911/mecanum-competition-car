/**
 * motion.h -- 里程计（世界坐标位姿）与定距/定角运动
 *
 * 位姿（世界坐标系，右手系）：
 *   x+ = 上电时的车头方向     y+ = 上电时的车左侧
 *   θ+ = 逆时针（左转）       单位 0.1°
 *
 * 累计方式：每个控制周期取编码器增量（车体系），
 *           按当前航向旋转到世界系后累加。
 */
#ifndef MOTION_H
#define MOTION_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    MOTION_NONE = 0,
    MOTION_MOVE_X,      /* 沿车头方向平移（定距） */
    MOTION_MOVE_Y,      /* 沿车左方向平移（定距） */
    MOTION_TURN,        /* 原地转（定角） */
} motion_kind_t;

void motion_init(void);

/** 定距/定角（车体坐标系，相对当前姿态） */
void motion_move(int32_t mm_x, int32_t mm_y);
void motion_turn(int32_t deg);

/** 周期调用（50ms） */
void motion_update(uint32_t elapsed_ms);

bool motion_busy(void);
void motion_stop(void);

/** 世界坐标位姿（mm / 0.1°） */
void motion_get_pose(int32_t *x_mm, int32_t *y_mm, int32_t *deg10);
void motion_reset_pose(void);

/** 兼容旧接口：返回整数度 */
void motion_get_odom(int32_t *mm_x, int32_t *mm_y, int32_t *deg);

/** 标定系数（x1000） */
void motion_set_cal(int32_t kx, int32_t ky, int32_t kw);
void motion_get_cal(int32_t *kx, int32_t *ky, int32_t *kw);

float motion_translation_scale(int32_t cos1000, int32_t sin1000);
float motion_turn_scale(void);
motion_kind_t motion_kind(void);

extern int32_t g_motion_kind, g_motion_target, g_motion_done;
extern int32_t g_motion_remain_mm, g_motion_spd, g_motion_valong;
extern bool g_motion_using_imu;
extern bool g_motion_turn_timeout;
extern bool g_motion_move_stalled;
extern volatile int32_t g_body_w;  /* 自 zero 以来的原始转向编码器单位，供 KW 标定 */

/** 平移时的航向 / 横向偏差反馈，返回限幅后的 RPM 指令。 */
int16_t motion_heading_hold(int32_t reference_d10);
int16_t motion_cross_correction(int32_t offset_mm, int32_t velocity_mm_s);

/** 实测车体速度 mm/s（低通后），供位置控制器阻尼用 */
void motion_get_body_speed(int32_t *vx_mm_s, int32_t *vy_mm_s);

/** IMU 航向被外部清零后，重新对齐融合基准 */
void motion_resync_imu(void);

/** 三角函数（角度 x0.1°，结果 x1000），供 nav 使用 */
int32_t motion_sin_d10(int32_t d10);
int32_t motion_cos_d10(int32_t d10);

#endif /* MOTION_H */
