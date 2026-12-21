/**
 * motion.h -- 里程计（世界坐标位姿）与定距/定角运动
 *
 * 位姿（世界坐标系，右手系）：
 *   x+ = 清零时的车头方向     y+ = 清零时的车左侧
 *   θ+ = 逆时针（左转）       单位 0.1°
 *
 * 编码器测位移，IMU 提供航向。
 */
#ifndef MOTION_H
#define MOTION_H

#include <stdint.h>
#include <stdbool.h>

void motion_init(void);

/** 定距/定角（车体坐标系，相对当前姿态） */
void motion_move(int32_t mm_x, int32_t mm_y);
/* Route-only four-direction measured-speed braking. */
void motion_route_move(int32_t mm_x, int32_t mm_y);
void motion_turn(int32_t deg);
/* 路线航向相对于发车时的 0°，保留连续转角和指定的 180° 转向。 */
void motion_route_move_at(int32_t mm_x, int32_t mm_y, int32_t heading_deg);
void motion_center_move(int32_t mm_x, int32_t mm_y, int32_t heading_deg);
void motion_route_turn_to(int32_t heading_deg);

/** 周期调用（50ms） */
void motion_update(uint32_t elapsed_ms);
/* Call before encoder_poll, passing time since the previous encoder_poll. */
void motion_check_left_brake(uint32_t elapsed_ms);

bool motion_busy(void);
void motion_stop(void);

/** 世界坐标位姿（mm / 0.1°） */
void motion_get_pose(int32_t *x_mm, int32_t *y_mm, int32_t *deg10);
void motion_reset_pose(void);

/** 标定系数（x1000） */
void motion_set_cal(int32_t kx, int32_t ky, int32_t kw);
void motion_get_cal(int32_t *kx, int32_t *ky, int32_t *kw);

float motion_translation_scale(int32_t cos1000, int32_t sin1000);
float motion_turn_scale(void);

/** 最近一次定距/定角结果，供状态查询与回归验证。 */
extern int32_t g_motion_done;
extern bool g_motion_using_imu;
extern bool g_motion_turn_timeout;
extern bool g_motion_move_stalled;
int32_t motion_remaining_mm(void);

/** 最近一次定距短接制动记录（mm）；recorded 表示停稳里程已采集。 */
void motion_get_brake_record(int32_t *brake_mm, int32_t *settled_mm, bool *recorded);

/** 最近一次相对转向的停稳复核结果；角度误差单位 0.001°。 */
void motion_get_turn_record(int32_t *error_mdeg, uint32_t *fine_cycles, bool *settled);
void motion_get_turn_status(int32_t *target_mdeg, int32_t *actual_mdeg,
                            int32_t *error_mdeg, uint32_t *fine_cycles,
                            bool *settled);
const char *motion_get_last_stop_reason(void);


/** 平移时的航向 / 横向偏差反馈，返回限幅后的 RPM 指令。 */
int16_t motion_heading_hold(int32_t reference_d10);
int16_t motion_cross_correction(int32_t offset_mm, int32_t velocity_mm_s);

/** 实测车体速度 mm/s（IMU 投影），供位置控制器阻尼用 */
void motion_get_body_speed(int32_t *vx_mm_s, int32_t *vy_mm_s);

/** IMU 航向被外部清零后，重新对齐角度基准 */
void motion_resync_imu(void);

/** 三角函数（角度 x0.1°，结果 x1000），供 nav 使用 */
int32_t motion_sin_d10(int32_t d10);
int32_t motion_cos_d10(int32_t d10);

#endif /* MOTION_H */
