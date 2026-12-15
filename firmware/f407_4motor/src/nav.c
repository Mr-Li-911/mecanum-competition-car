/**
 * nav.c -- 绝对坐标导航 + 到位微调补偿
 *
 * 定位流程（带补偿）：
 *   阶段0 粗定位：正常速度朝目标走，直到剩余距离 < COARSE_TOL_MM
 *   阶段1 停稳  ：停车，等 SETTLE_MS 让机械结构/齿轮间隙稳定下来
 *   阶段2 精定位：低速（FINE_SPEED_RPM）趋近，直到 < FINE_TOL_MM
 *   阶段3 完成  ：若还超差且未超轮次，回到阶段1 再补偿一次
 *
 * 转向也走同样的"粗转 -> 停稳 -> 精转 -> 确认"流程。
 *
 * 这套补偿能显著消除：
 *   - 刹车过冲
 *   - 齿轮间隙（backlash）
 *   - 停车后的弹性回位
 */
#include <stddef.h>

#include "board_config.h"
#include "nav.h"
#include "motion.h"
#include "profile.h"
#include "chassis.h"

/* ---------------- 参数 ---------------- */
#define POS_COARSE_MM     25        /* 粗定位到位阈值 */
#define POS_FINE_MM        3        /* 精定位目标阈值 */
#define SETTLE_MS         200UL     /* 停稳等待 */
#define FINE_ROUNDS        4        /* 最多补偿轮次 */

#define FINE_SPEED_RPM    20
#define SPD_MIN_RPM        8

#define ANG_COARSE_D10    40        /* 4.0° */
#define ANG_FINE_D10      10        /* 1.0° */
#define TURN_MAX_RPM      70
#define TURN_MIN_RPM      15
#define FINE_TURN_RPM     14

#define WP_TIMEOUT_MS     40000UL
#define PATH_TIMEOUT_MS   400000UL

/* 定位子阶段 */
typedef enum {
    PH_COARSE = 0,      /* 粗定位 */
    PH_SETTLE,          /* 停稳等待 */
    PH_FINE,            /* 精定位 */
    PH_DONE,            /* 本点完成 */
} phase_t;

/* ---------------- 内部状态 ---------------- */
typedef struct {
    int32_t x_mm;
    int32_t y_mm;
    int32_t deg10;
    uint32_t dwell_ms;      /* 到达后停留 */
} wp_t;

static wp_t s_path[NAV_MAX_POINTS];
static uint8_t s_path_len;
static uint8_t s_path_idx;
static uint8_t s_completed;

static nav_mode_t s_mode = NAV_IDLE;
static wp_t s_target;
static int32_t s_travel_heading;       /* 平移阶段保持起步朝向 */
static int32_t s_start_x, s_start_y;
static int32_t s_line_x, s_line_y;      /* 世界系线段单位向量 ×1000 */
static bool s_use_heading;
static bool s_turning;

static float s_profile_rpm, s_side_rpm;
static phase_t s_phase = PH_COARSE;
static uint8_t s_round;
static uint32_t s_settle_ms;

static int32_t s_err_mm;
static int32_t s_err_deg10;
static uint32_t s_elapsed_ms;
static uint32_t s_dwell_ms;
static uint32_t s_dwell_cfg = 2000UL;

/* 遥测：SWD / 上位机可读 */
volatile uint8_t  g_nav_mode;
volatile uint8_t  g_nav_phase;
volatile uint8_t  g_nav_round;
volatile uint8_t  g_nav_path_len;
volatile uint8_t  g_nav_path_idx;
volatile int32_t  g_nav_target_x_mm;
volatile int32_t  g_nav_target_y_mm;
volatile int32_t  g_nav_target_deg10;
volatile int32_t  g_nav_err_mm;
volatile int32_t  g_nav_err_deg10;
volatile uint32_t g_nav_dwell_ms;

static void stop_profile(void)
{
    s_side_rpm = s_profile_rpm = 0;
    chassis_stop();
}

static void nav_sync(void)
{
    g_nav_mode = (uint8_t)s_mode;
    g_nav_phase = (uint8_t)s_phase;
    g_nav_round = s_round;
    g_nav_path_len = s_path_len;
    g_nav_path_idx = s_path_idx;
    g_nav_target_x_mm = s_target.x_mm;
    g_nav_target_y_mm = s_target.y_mm;
    g_nav_target_deg10 = s_target.deg10;
    g_nav_err_mm = s_err_mm;
    g_nav_err_deg10 = s_err_deg10;
    g_nav_dwell_ms = s_dwell_ms;
}

/* ---------------- 数学 ---------------- */
static int32_t iabs32(int32_t v) { return (v < 0) ? -v : v; }

static int32_t distance_mm(int32_t dx, int32_t dy)
{
    int64_t v = (int64_t)dx * dx + (int64_t)dy * dy;
    if (v <= 0) {
        return 0;
    }
    int64_t x = v;
    int64_t y = (x + 1) / 2;
    while (y < x) {
        x = y;
        y = (x + v / x) / 2;
    }
    return (int32_t)x;
}

static int32_t norm_deg10(int32_t d)
{
    while (d > 1800)  { d -= 3600; }
    while (d < -1800) { d += 3600; }
    return d;
}

/* ---------------- 位姿 ---------------- */
void nav_get_pose(int32_t *x_mm, int32_t *y_mm, int32_t *deg10)
{
    motion_get_pose(x_mm, y_mm, deg10);
}

void nav_get_last_error(int32_t *err_mm, int32_t *err_deg10)
{
    if (err_mm   != NULL) { *err_mm   = s_err_mm; }
    if (err_deg10 != NULL) { *err_deg10 = s_err_deg10; }
}

void nav_zero(void)
{
    motion_reset_pose();
    s_err_mm = 0;
    s_err_deg10 = 0;
}

/* ---------------- 初始化 ---------------- */
void nav_init(void)
{
    s_path_len = 0;
    s_path_idx = 0;
    s_completed = 0;
    s_mode = NAV_IDLE;
    s_use_heading = false;
    s_turning = false;
    s_phase = PH_COARSE;
    s_round = 0;
    s_settle_ms = 0;
    s_err_mm = 0;
    s_err_deg10 = 0;
    s_elapsed_ms = 0;
    s_dwell_ms = 0;
    nav_sync();
}

bool nav_busy(void) { return s_mode != NAV_IDLE; }
nav_mode_t nav_mode(void) { return s_mode; }

void nav_set_dwell(uint32_t ms) { s_dwell_cfg = ms; }
uint32_t nav_get_dwell(void) { return s_dwell_cfg; }

void nav_stop(void)
{
    if (s_mode == NAV_IDLE) { s_completed = 0; }  /* 也能取消两轮自动运行之间的等待 */
    s_mode = NAV_IDLE;
    s_turning = false;
    s_phase = PH_COARSE;
    stop_profile();
}

/* ---------------- 启动 ---------------- */
static void begin_target(int32_t x_mm, int32_t y_mm, bool use_heading, int32_t deg10)
{
    s_side_rpm = s_profile_rpm = 0;
    motion_get_pose(&s_start_x, &s_start_y, &s_travel_heading);
    int32_t dx = x_mm - s_start_x, dy = y_mm - s_start_y;
    int32_t length = distance_mm(dx, dy);
    s_line_x = length > 0 ? dx * 1000 / length : 0;
    s_line_y = length > 0 ? dy * 1000 / length : 0;
    s_target.x_mm = x_mm;
    s_target.y_mm = y_mm;
    s_target.deg10 = norm_deg10(deg10);
    s_use_heading = use_heading;
    s_turning = false;
    s_phase = PH_COARSE;
    s_round = 0;
    s_settle_ms = 0;
    s_elapsed_ms = 0;
    s_dwell_ms = 0;
    s_err_mm = 0;
    s_err_deg10 = 0;
}

bool nav_goto(int32_t x_mm, int32_t y_mm, bool use_heading, int32_t deg10)
{
    if (s_mode != NAV_IDLE || motion_busy()) {
        return false;
    }
    begin_target(x_mm, y_mm, use_heading, deg10);
    s_mode = NAV_GOTO;
    return true;
}

bool nav_turn_to(int32_t deg10)
{
    if (s_mode != NAV_IDLE || motion_busy()) {
        return false;
    }
    int32_t px = 0, py = 0;
    motion_get_pose(&px, &py, NULL);
    begin_target(px, py, true, deg10);
    s_turning = true;
    s_phase = PH_COARSE;
    s_mode = NAV_GOTO;
    return true;
}

/* ---------------- 路径 ---------------- */
bool nav_add_point(int32_t x_mm, int32_t y_mm, int32_t deg10, uint32_t dwell_ms)
{
    if (s_path_len >= NAV_MAX_POINTS) {
        return false;
    }
    s_path[s_path_len].x_mm = x_mm;
    s_path[s_path_len].y_mm = y_mm;
    s_path[s_path_len].deg10 = norm_deg10(deg10);
    s_path[s_path_len].dwell_ms = dwell_ms;
    s_path_len++;
    return true;
}

void nav_clear_path(void)
{
    s_path_len = 0;
    s_path_idx = 0;
    s_completed = 0;
}

uint8_t nav_path_len(void) { return s_path_len; }
uint8_t nav_path_index(void) { return s_path_idx; }
uint8_t nav_path_completed(void) { return s_completed; }

bool nav_path_get(uint8_t i, int32_t *x_mm, int32_t *y_mm, int32_t *deg10, uint32_t *dwell_ms)
{
    if (i >= s_path_len) {
        return false;
    }
    if (x_mm  != NULL) { *x_mm  = s_path[i].x_mm; }
    if (y_mm  != NULL) { *y_mm  = s_path[i].y_mm; }
    if (deg10 != NULL) { *deg10 = s_path[i].deg10; }
    if (dwell_ms != NULL) { *dwell_ms = s_path[i].dwell_ms; }
    return true;
}

void nav_run_path(void)
{
    if (s_path_len == 0U || motion_busy()) {
        return;
    }
    s_path_idx = 0;
    s_completed = 0;
    begin_target(s_path[0].x_mm, s_path[0].y_mm, true, s_path[0].deg10);
    s_mode = NAV_PATH;
    s_dwell_ms = 0U;
}

/* ---------------- 驱动 ---------------- */
static int32_t dist_to_target(void)
{
    int32_t px = 0, py = 0;
    motion_get_pose(&px, &py, NULL);
    int32_t ex = s_target.x_mm - px;
    int32_t ey = s_target.y_mm - py;
    return distance_mm(ex, ey);
}

/** 朝目标走，speed 为轮速上限 */
static void drive_to_point(bool fine, uint32_t ms)
{
    int32_t px = 0, py = 0, pd = 0;
    motion_get_pose(&px, &py, &pd);

    int32_t ex = s_target.x_mm - px;
    int32_t ey = s_target.y_mm - py;
    int32_t dist = distance_mm(ex, ey);
    s_err_mm = dist;
    if (dist <= 0) {
        stop_profile();
        return;
    }

    /* 世界误差 -> 车体误差 */
    int32_t c = motion_cos_d10(pd);
    int32_t s = motion_sin_d10(pd);
    int32_t bx = (ex * c + ey * s) / 1000;
    int32_t by = (-ex * s + ey * c) / 1000;

    int32_t bvx = 0, bvy = 0;
    motion_get_body_speed(&bvx, &bvy);
    int32_t cap = profile_config.path_rpm;
    if (fine && cap > FINE_SPEED_RPM) cap = FINE_SPEED_RPM;
    int32_t spd = profile_step(&s_profile_rpm, dist,
        motion_translation_scale(1000 * bx / dist, 1000 * by / dist),
        cap, SPD_MIN_RPM, ms);

    int32_t vx = (bx * spd) / dist;
    int32_t vy = (by * spd) / dist;
    if (!fine) {
        /* 线段左法向转入车体系，纠正整段的横偏和横向速度。 */
        int32_t nx = (-s_line_y * c + s_line_x * s) / 1000;
        int32_t ny = ( s_line_y * s + s_line_x * c) / 1000;
        int32_t offset = (-(px - s_start_x) * s_line_y + (py - s_start_y) * s_line_x) / 1000;
        int32_t cross_speed = (bvx * nx + bvy * ny) / 1000;
        int32_t side = motion_cross_correction(offset, cross_speed);
        side = profile_slew(&s_side_rpm, side, ms);
        vx += side * nx / 1000;
        vy += side * ny / 1000;
    }
    chassis_set_velocity((int16_t)vx, (int16_t)vy, motion_heading_hold(s_travel_heading));
}

static void drive_to_heading(int32_t rpm_cap, uint32_t ms)
{
    int32_t px = 0, py = 0, pd = 0;
    motion_get_pose(&px, &py, &pd);

    int32_t e = norm_deg10(s_target.deg10 - pd);
    s_err_deg10 = e;
    if (e == 0) {
        stop_profile();
        return;
    }

    int32_t w = profile_step(&s_profile_rpm, e, motion_turn_scale(), rpm_cap, TURN_MIN_RPM, ms);
    chassis_set_velocity(0, 0, (int16_t)w);
}

/* 当前目标完成 */
static void finish_current(void)
{
    stop_profile();

    if (s_mode == NAV_PATH) {
        s_path_idx++;
        s_completed = s_path_idx;
        if (s_path_idx >= s_path_len) {
            s_mode = NAV_IDLE;
            s_path_idx = 0;
            return;
        }
        begin_target(s_path[s_path_idx].x_mm, s_path[s_path_idx].y_mm,
                     true, s_path[s_path_idx].deg10);
        s_mode = NAV_PATH;
        return;
    }

    s_mode = NAV_IDLE;
}

static void arrive_at_target(void)
{
    if (s_mode == NAV_PATH) {
        s_dwell_ms = s_path[s_path_idx].dwell_ms;
        if (s_dwell_ms > 0U) {
            stop_profile();
            return;
        }
    }
    finish_current();
}

/* ---------------- 主循环 ---------------- */
void nav_update(uint32_t ms)
{
    if (s_mode == NAV_IDLE) {
        nav_sync();
        return;
    }

    /* 段间停留 */
    if (s_dwell_ms > 0U) {
        stop_profile();
        s_dwell_ms = (s_dwell_ms <= ms) ? 0U : (s_dwell_ms - ms);
        if (s_dwell_ms == 0U) { finish_current(); }
        nav_sync();
        return;
    }

    /* 超时 */
    s_elapsed_ms += ms;
    uint32_t lim = (s_mode == NAV_PATH) ? PATH_TIMEOUT_MS : WP_TIMEOUT_MS;
    if (s_elapsed_ms > lim) {
        nav_stop();
        return;
    }

    int32_t dist = dist_to_target();
    int32_t px = 0, py = 0, pd = 0;
    motion_get_pose(&px, &py, &pd);
    int32_t herr = norm_deg10(s_target.deg10 - pd);

    /* ============ 平移阶段 ============ */
    if (!s_turning) {
        switch (s_phase) {
        case PH_COARSE:
            if (dist > POS_COARSE_MM) {
                drive_to_point(false, ms);
            } else {
                stop_profile();
                s_phase = PH_SETTLE;
                s_settle_ms = SETTLE_MS;
            }
            break;

        case PH_SETTLE:
            stop_profile();
            if (s_settle_ms > 0U) {
                s_settle_ms = (s_settle_ms <= ms) ? 0U
                                                              : (s_settle_ms - ms);
            } else {
                dist = dist_to_target();
                if (dist <= POS_FINE_MM || s_round >= FINE_ROUNDS) {
                    s_phase = PH_DONE;
                } else {
                    s_round++;
                    s_phase = PH_FINE;
                }
            }
            break;

        case PH_FINE:
            if (dist <= POS_FINE_MM) {
                stop_profile();
                s_phase = PH_SETTLE;
                s_settle_ms = SETTLE_MS;
            } else {
                drive_to_point(true, ms);
            }
            break;

        case PH_DONE:
        default:
            stop_profile();
            s_err_mm = dist;
            if (s_use_heading && iabs32(herr) > ANG_FINE_D10) {
                s_turning = true;
                s_phase = PH_COARSE;
                s_round = 0;
                s_settle_ms = 0;
            } else {
                s_err_deg10 = herr;
                arrive_at_target();
            }
            break;
        }
        nav_sync();
        return;
    }

    /* ============ 转向阶段 ============ */
    switch (s_phase) {
    case PH_COARSE:
        if (iabs32(herr) > ANG_COARSE_D10) {
            drive_to_heading(TURN_MAX_RPM, ms);
        } else {
            stop_profile();
            s_phase = PH_SETTLE;
            s_settle_ms = SETTLE_MS;
        }
        break;

    case PH_SETTLE:
        stop_profile();
        if (s_settle_ms > 0U) {
            s_settle_ms = (s_settle_ms <= ms) ? 0U
                                                          : (s_settle_ms - ms);
        } else {
            herr = norm_deg10(s_target.deg10 - pd);
            if (iabs32(herr) <= ANG_FINE_D10 || s_round >= FINE_ROUNDS) {
                s_phase = PH_DONE;
            } else {
                s_round++;
                s_phase = PH_FINE;
            }
        }
        break;

    case PH_FINE:
        if (iabs32(herr) <= ANG_FINE_D10) {
            stop_profile();
            s_phase = PH_SETTLE;
            s_settle_ms = SETTLE_MS;
        } else {
            drive_to_heading(FINE_TURN_RPM, ms);
        }
        break;

    case PH_DONE:
    default:
        stop_profile();
        s_err_deg10 = norm_deg10(s_target.deg10 - pd);
        arrive_at_target();
        break;
    }

    nav_sync();
}
