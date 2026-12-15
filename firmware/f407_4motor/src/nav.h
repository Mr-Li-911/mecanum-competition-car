/**
 * nav.h -- 绝对坐标导航与固定路径
 *
 * 世界坐标系（右手系）：
 *   x+ = 上电时的车头方向
 *   y+ = 上电时的车左侧
 *   θ+ = 逆时针（左转），单位 0.1°
 *
 * 位姿来自编码器里程计积分，精度取决于标定系数 KX/KY/KW。
 */
#ifndef NAV_H
#define NAV_H

#include <stdint.h>
#include <stdbool.h>

#define NAV_MAX_POINTS   16

typedef enum {
    NAV_IDLE = 0,
    NAV_GOTO,        /* 正在走向目标点 */
    NAV_TURN,        /* 到位后正在纠正航向 */
    NAV_PATH,        /* 正在按路径逐点执行 */
} nav_mode_t;

void nav_init(void);
void nav_update(uint32_t ms);          /* 与控制周期一致，50ms */

/** 当前位姿（mm / 0.1°） */
void nav_get_pose(int32_t *x_mm, int32_t *y_mm, int32_t *deg10);

/** 把当前位置与航向设为原点 (0,0,0) */
void nav_zero(void);

/**
 * 走到绝对坐标。use_heading=true 时到位后再转到 deg10。
 * 返回 false 表示正在执行别的动作。
 */
bool nav_goto(int32_t x_mm, int32_t y_mm, bool use_heading, int32_t deg10);

/** 原地转到绝对航向（0.1°） */
bool nav_turn_to(int32_t deg10);

/** 停止一切导航动作 */
void nav_stop(void);
bool nav_busy(void);
nav_mode_t nav_mode(void);

/* ---------------- 路径 ---------------- */
bool nav_add_point(int32_t x_mm, int32_t y_mm, int32_t deg10, uint32_t dwell_ms);
void nav_clear_path(void);
uint8_t nav_path_len(void);
uint8_t nav_path_index(void);
uint8_t nav_path_completed(void);
bool nav_path_get(uint8_t i, int32_t *x_mm, int32_t *y_mm, int32_t *deg10, uint32_t *dwell_ms);
void nav_run_path(void);

/** 段间停留时间（ms），默认 2000 */
void nav_set_dwell(uint32_t ms);
uint32_t nav_get_dwell(void);

/** 上次单点/路径执行的最终误差（mm / 0.1°），供精度验证 */
void nav_get_last_error(int32_t *err_mm, int32_t *err_deg10);

#endif /* NAV_H */
