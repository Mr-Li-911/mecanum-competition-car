/**
 * motion.c -- 里程计（世界坐标位姿）+ 定距 / 定角运动
 *
 * 里程计：
 *   每个控制周期读 4 路编码器增量，按本项目运动学分解成车体系的 dx/dy/dθ：
 *       dx_body = -dc1 + dc2 + dc3 - dc4
 *       dy_body = +dc1 + dc2 - dc3 - dc4
 *       dθ      = +dc1 + dc2 + dc3 + dc4
 *   再按当前航向旋转到世界系后累加：
 *       X += dx*cosθ - dy*sinθ
 *       Y += dx*sinθ + dy*cosθ
 *
 * 定距按起点到目标的直线跟踪。定角累计每周期的陀螺转角，缺样时用轮速里程计。
 */
#include <stddef.h>

#include "board_config.h"
#include "motion.h"
#include "imu.h"
#include "profile.h"
#include "chassis.h"
#include "encoder.h"

/* 运动速度 */
static float s_profile_rpm, s_side_rpm;
#define TURN_RPM      35
#define TURN_CRAWL         6   /* 末端 6 RPM，经底盘混控后每轮 12 RPM */
#define TURN_TOL_D10       5   /* 停稳容差 0.5° */
#define TURN_SETTLE_MS   150U
#define TURN_TIMEOUT_MS 30000U

/* 末端静摩擦补偿及横向纠偏 */
#define MOVE_SPD_MIN     8          /* 最小有效正速度 */
#define MOVE_ASSIST_MS  400U       /* 位移未满 2 mm 时等待，再尝试克服静摩擦 */
#define MOVE_ASSIST_RPM  18
#define MOVE_STALL_MS  2500U
#define CROSS_TOL_MM     2
#define CROSS_MAX_RPM   20
#define CROSS_CRAWL_RPM  6
#define HEAD_HOLD_K1K    200      /* 每 0.1 度误差 -> 0.2 RPM 修正 */
#define HEAD_HOLD_MAX     25      /* 修正量上限 RPM */
#define HEAD_HOLD_DEAD    5       /* 死区 0.5 度 */

/* 标定系数（x1000） */
static int32_t s_kx = 54;      /* 微米 / 车体 x 单位 */
static int32_t s_ky = 54;      /* 微米 / 车体 y 单位 */
static int32_t s_kw = 14;      /* 0.014 °/ 转向单位（实测标定） */

/* ---------------- 三角函数（sin 0..90 度表） ---------------- */
static const int16_t s_sin_tab[91] = {
       0,   17,   35,   52,   70,   87,  105,  122,  139,  156,
     174,  191,  208,  225,  242,  259,  276,  292,  309,  326,
     342,  358,  375,  391,  407,  423,  438,  454,  469,  485,
     500,  515,  530,  545,  559,  574,  588,  602,  616,  629,
     643,  656,  669,  682,  695,  707,  719,  731,  743,  755,
     766,  777,  788,  799,  809,  819,  829,  839,  848,  857,
     866,  875,  883,  891,  899,  906,  914,  921,  927,  934,
     940,  946,  951,  956,  961,  966,  970,  974,  978,  982,
     985,  988,  990,  993,  995,  996,  998,  999,  999, 1000,
    1000,
};

static int32_t sin_pos_0_1800(int32_t d10)
{
    if (d10 > 900) {
        d10 = 1800 - d10;
    }
    int32_t idx = d10 / 10;
    int32_t frac = d10 % 10;
    if (idx == 90) { return s_sin_tab[90]; }
    return s_sin_tab[idx] + ((s_sin_tab[idx + 1] - s_sin_tab[idx]) * frac) / 10;
}

/** sin(角度 x0.1°)，x1000 */
int32_t motion_sin_d10(int32_t d10)
{
    d10 %= 3600;
    if (d10 > 1800)  { d10 -= 3600; }
    if (d10 < -1800) { d10 += 3600; }
    if (d10 < 0) {
        return -sin_pos_0_1800(-d10);
    }
    return sin_pos_0_1800(d10);
}

/** cos(角度 x0.1°)，x1000 */
int32_t motion_cos_d10(int32_t d10)
{
    return motion_sin_d10(d10 + 900);
}

/* ---------------- 状态 ---------------- */
static motion_kind_t s_kind = MOTION_NONE;
static int32_t s_target;       /* 有符号的目标距离 mm 或相对转角 0.1° */
static int32_t s_start_x_mm, s_start_y_mm;
static int32_t s_last_move_x, s_last_move_y;
static uint32_t s_still_ms;
static int32_t s_turn_done_mdeg;
static int32_t s_last_turn_error;
static uint32_t s_turn_settle_ms;
static uint32_t s_turn_elapsed_ms;

/* 世界坐标位姿 */
static int64_t s_world_x_nm, s_world_y_nm; /* 保留每周期不足 1 mm 的分量 */
static int64_t s_heading_mdeg;
static int32_t s_pose_deg10;
static int32_t s_hdg_ref;         /* 直线运动起始航向 0.1度 */
static int32_t s_vx_mm_s;         /* 实测车体速度 mm/s（低通）*/
static int32_t s_vy_mm_s;

/* ---- 遥测（console ms 命令）---- */
int32_t g_motion_kind   = 0;
int32_t g_motion_target = 0;
int32_t g_motion_done   = 0;
int32_t g_motion_remain_mm = 0;
int32_t g_motion_spd    = 0;
int32_t g_motion_valong = 0;
bool g_motion_using_imu;
bool g_motion_turn_timeout;
bool g_motion_move_stalled;

static int32_t s_last_c[4];

/* 遥测：SWD/上位机可读 */
volatile int32_t g_pose_x_mm;
volatile int32_t g_pose_y_mm;
volatile int32_t g_pose_deg10;
volatile int32_t g_body_w;

static int32_t abs32(int32_t v) { return (v < 0) ? -v : v; }

/* 读 4 路编码器，算车体系增量 */
static void read_delta(int32_t *dx, int32_t *dy, int32_t *dw)
{
    int32_t c0 = encoder_get_count(0);   /* ① 左前 */
    int32_t c1 = encoder_get_count(1);   /* ② 右前 */
    int32_t c2 = encoder_get_count(2);   /* ③ 右后 */
    int32_t c3 = encoder_get_count(3);   /* ④ 左后 */

    int32_t d0 = c0 - s_last_c[0];
    int32_t d1 = c1 - s_last_c[1];
    int32_t d2 = c2 - s_last_c[2];
    int32_t d3 = c3 - s_last_c[3];
    s_last_c[0] = c0; s_last_c[1] = c1; s_last_c[2] = c2; s_last_c[3] = c3;

    *dx = -d0 + d1 + d2 - d3;
    *dy =  d0 + d1 - d2 - d3;
    *dw =  d0 + d1 + d2 + d3;
}

/* ---------------- 接口 ---------------- */
void motion_init(void)
{
    s_kind = MOTION_NONE;
    motion_reset_pose();
}

void motion_get_body_speed(int32_t *vx_mm_s, int32_t *vy_mm_s)
{
    if (vx_mm_s != NULL) { *vx_mm_s = s_vx_mm_s; }
    if (vy_mm_s != NULL) { *vy_mm_s = s_vy_mm_s; }
}

void motion_resync_imu(void)
{
    s_heading_mdeg = (int64_t)imu_yaw_cd() * 10;
    s_pose_deg10 = (int32_t)(s_heading_mdeg / 100);
    g_pose_deg10 = s_pose_deg10;
}

void motion_reset_pose(void)
{
    s_world_x_nm = 0;
    s_world_y_nm = 0;
    imu_zero_yaw();
    motion_resync_imu();
    s_vx_mm_s = 0;
    s_vy_mm_s = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        s_last_c[i] = encoder_get_count(i);
    }
    g_pose_x_mm = 0;
    g_pose_y_mm = 0;
    g_pose_deg10 = 0;
    g_body_w = 0;
}

void motion_get_pose(int32_t *x_mm, int32_t *y_mm, int32_t *deg10)
{
    if (x_mm  != NULL) { *x_mm  = g_pose_x_mm; }
    if (y_mm  != NULL) { *y_mm  = g_pose_y_mm; }
    if (deg10 != NULL) { *deg10 = s_pose_deg10; }
}

void motion_get_odom(int32_t *mm_x, int32_t *mm_y, int32_t *deg)
{
    if (mm_x != NULL) { *mm_x = g_pose_x_mm; }
    if (mm_y != NULL) { *mm_y = g_pose_y_mm; }
    if (deg  != NULL) { *deg  = s_pose_deg10 / 10; }
}

void motion_set_cal(int32_t kx, int32_t ky, int32_t kw)
{
    if (kx > 0) { s_kx = kx; }
    if (ky > 0) { s_ky = ky; }
    if (kw > 0) { s_kw = kw; }
}

void motion_get_cal(int32_t *kx, int32_t *ky, int32_t *kw)
{
    if (kx != NULL) { *kx = s_kx; }
    if (ky != NULL) { *ky = s_ky; }
    if (kw != NULL) { *kw = s_kw; }
}

motion_kind_t motion_kind(void) { return s_kind; }
bool motion_busy(void) { return s_kind != MOTION_NONE; }

void motion_stop(void)
{
    s_kind = MOTION_NONE;
    g_motion_spd = 0;
    chassis_stop();
}

int16_t motion_heading_hold(int32_t reference_d10)
{
    int32_t error = (reference_d10 - s_pose_deg10) % 3600;
    if (error > 1800) { error -= 3600; }
    if (error < -1800) { error += 3600; }
    if (abs32(error) <= HEAD_HOLD_DEAD) { return 0; }
    int32_t rpm = error * HEAD_HOLD_K1K / 1000;
    if (rpm > HEAD_HOLD_MAX) { rpm = HEAD_HOLD_MAX; }
    if (rpm < -HEAD_HOLD_MAX) { rpm = -HEAD_HOLD_MAX; }
    return (int16_t)rpm;
}

int16_t motion_cross_correction(int32_t offset_mm, int32_t velocity_mm_s)
{
    /* 正横偏 / 正横向速度均需要负向修正。 */
    if (abs32(offset_mm) <= CROSS_TOL_MM) { offset_mm = 0; }
    int32_t rpm = -offset_mm * 3 / 4 - velocity_mm_s / 5;
    if (offset_mm != 0 && abs32(velocity_mm_s) <= 4 && abs32(rpm) < CROSS_CRAWL_RPM) {
        rpm = offset_mm > 0 ? -CROSS_CRAWL_RPM : CROSS_CRAWL_RPM;
    }
    if (rpm > CROSS_MAX_RPM) { rpm = CROSS_MAX_RPM; }
    if (rpm < -CROSS_MAX_RPM) { rpm = -CROSS_MAX_RPM; }
    return (int16_t)rpm;
}

float motion_translation_scale(int32_t cos1000, int32_t sin1000)
{
    /* Encoder units: four wheels, KX/KY in micrometres per body count. */
    float c = cos1000 * 0.001f, s = sin1000 * 0.001f;
    return (4.0f * ENCODER_CPR / 60000.0f) * (c*c*s_kx + s*s*s_ky);
}

float motion_turn_scale(void)
{
    /* Mixer sends two wheel RPM per chassis turning RPM; output in 0.1 deg/s. */
    return 8.0f * ENCODER_CPR * s_kw / 6000.0f;
}

void motion_move(int32_t mm_x, int32_t mm_y)
{
    if (mm_x == 0 && mm_y == 0) { return; }
    s_side_rpm = s_profile_rpm = 0;
    s_kind = mm_x != 0 ? MOTION_MOVE_X : MOTION_MOVE_Y;
    s_target = mm_x != 0 ? mm_x : mm_y;
    s_hdg_ref = s_pose_deg10;
    s_start_x_mm = g_pose_x_mm;
    s_start_y_mm = g_pose_y_mm;
    s_last_move_x = s_start_x_mm;
    s_last_move_y = s_start_y_mm;
    s_still_ms = 0;
    g_motion_move_stalled = false;
    g_motion_kind = s_kind;
    g_motion_target = s_target;
    g_motion_done = 0;
}

void motion_turn(int32_t deg)
{
    s_side_rpm = s_profile_rpm = 0;
    s_kind = MOTION_TURN;
    s_target = deg * 10;
    s_turn_done_mdeg = 0;
    s_last_turn_error = s_target * 100;
    s_turn_settle_ms = 0;
    s_turn_elapsed_ms = 0;
    g_motion_kind = s_kind;
    g_motion_target = s_target;
    g_motion_done = 0;
    g_motion_spd = 0;
    g_motion_turn_timeout = false;
}

static void update_turn(int32_t delta_mdeg, uint32_t elapsed_ms)
{
    s_turn_done_mdeg += delta_mdeg;
    g_motion_done = s_turn_done_mdeg / 100;
    int32_t error = s_target * 100 - s_turn_done_mdeg; /* 毫度，避免到位判断提前取整 */
    bool crossed = (error > 0 && s_last_turn_error < 0) ||
                   (error < 0 && s_last_turn_error > 0);
    s_last_turn_error = error;
    s_turn_elapsed_ms += elapsed_ms;
    g_motion_spd = 0;

    if (s_turn_elapsed_ms >= TURN_TIMEOUT_MS) {
        g_motion_turn_timeout = true;
        motion_stop();
        return;
    }

    /* 首次进窗或越过目标先停车，留出滑行时间，再用实际角度判断是否需回调。 */
    if (s_turn_settle_ms > 0) {
        chassis_stop();
        if (elapsed_ms < s_turn_settle_ms) {
            s_turn_settle_ms -= elapsed_ms;
            return;
        }
        s_turn_settle_ms = 0;
        if (abs32(error) <= TURN_TOL_D10 * 100 && (uint32_t)abs32(delta_mdeg) <= 3U * elapsed_ms) {
            motion_stop();
            return;
        }
    }
    if (abs32(error) <= TURN_TOL_D10 * 100 || crossed) {
        chassis_stop();
        s_side_rpm = s_profile_rpm = 0;
        s_turn_settle_ms = TURN_SETTLE_MS;
        return;
    }

    g_motion_spd = profile_step(&s_profile_rpm, error / 100.0f, motion_turn_scale(),
                                TURN_RPM, TURN_CRAWL, elapsed_ms);
    chassis_set_velocity(0, 0, (int16_t)g_motion_spd);
}

static void update_move(uint32_t elapsed_ms)
{
    /* 轨迹坐标系：沿线正方向为起步时的 +x 或 +y，横向正方向为其左侧。 */
    int32_t line_heading = s_hdg_ref + (s_kind == MOTION_MOVE_Y ? 900 : 0);
    int32_t c = motion_cos_d10(line_heading), s = motion_sin_d10(line_heading);
    int32_t dx = g_pose_x_mm - s_start_x_mm, dy = g_pose_y_mm - s_start_y_mm;
    g_motion_done = (dx * c + dy * s) / 1000;
    int32_t cross_mm = (-dx * s + dy * c) / 1000;
    int32_t sign = s_target >= 0 ? 1 : -1;
    int32_t remain = (s_target - g_motion_done) * sign;

    /* 把实测速度投影到同一条线，输出再转回当前车体系。 */
    c = motion_cos_d10(line_heading - s_pose_deg10);
    s = motion_sin_d10(line_heading - s_pose_deg10);
    int32_t along_speed = (s_vx_mm_s * c + s_vy_mm_s * s) / 1000 * sign;
    int32_t cross_speed = (-s_vx_mm_s * s + s_vy_mm_s * c) / 1000;
    g_motion_remain_mm = remain;
    g_motion_valong = along_speed;

    if (abs32(remain) <= 2 && abs32(cross_mm) <= 3 &&
        abs32(along_speed) <= 12 && abs32(cross_speed) <= 12) {
        g_motion_spd = 0;
        motion_stop();
        return;
    }
    if (abs32(g_pose_x_mm - s_last_move_x) >= 2 || abs32(g_pose_y_mm - s_last_move_y) >= 2) {
        s_last_move_x = g_pose_x_mm;
        s_last_move_y = g_pose_y_mm;
        s_still_ms = 0;
    } else {
        s_still_ms += elapsed_ms;
    }
    if (s_still_ms >= MOVE_STALL_MS) {
        g_motion_move_stalled = true;
        motion_stop();
        return;
    }
    int crawl = s_still_ms >= MOVE_ASSIST_MS ? MOVE_ASSIST_RPM : MOVE_SPD_MIN;
    int32_t rpm = profile_step(&s_profile_rpm, abs32(remain) <= 2 ? 0 : remain,
                               motion_translation_scale(c, s), profile_config.move_rpm, crawl, elapsed_ms);
    int32_t side = motion_cross_correction(cross_mm, cross_speed);
    if (s_still_ms >= MOVE_ASSIST_MS) {
        if (abs32(cross_mm) > 3 && abs32(cross_speed) <= 4 && abs32(side) < MOVE_ASSIST_RPM) {
            side = cross_mm > 0 ? -MOVE_ASSIST_RPM : MOVE_ASSIST_RPM;
        }
    }
    side = profile_slew(&s_side_rpm, side, elapsed_ms);
    g_motion_spd = rpm * sign;
    int16_t vx = (int16_t)((g_motion_spd * c - side * s) / 1000);
    int16_t vy = (int16_t)((g_motion_spd * s + side * c) / 1000);
    chassis_set_velocity(vx, vy, motion_heading_hold(s_hdg_ref));
}

void motion_update(uint32_t elapsed_ms)
{
    int32_t dx, dy, dw, gyro_cd;
    read_delta(&dx, &dy, &dw);
    g_body_w += dw;
    g_motion_using_imu = imu_update(elapsed_ms, &gyro_cd);
    int32_t delta_mdeg = g_motion_using_imu ? gyro_cd * 10 : dw * s_kw;

    /* 用周期中点航向旋转；两种角源都只贡献本周期增量，掉线和恢复不会跳角。 */
    int32_t mid_d10 = (int32_t)((s_heading_mdeg + delta_mdeg / 2) / 100);
    s_heading_mdeg += delta_mdeg;
    s_pose_deg10 = (int32_t)(s_heading_mdeg / 100);
    int32_t c = motion_cos_d10(mid_d10), s = motion_sin_d10(mid_d10);
    int64_t dx_um = (int64_t)dx * s_kx, dy_um = (int64_t)dy * s_ky;
    s_world_x_nm += dx_um * c - dy_um * s;
    s_world_y_nm += dx_um * s + dy_um * c;
    g_pose_x_mm = (int32_t)(s_world_x_nm / 1000000);
    g_pose_y_mm = (int32_t)(s_world_y_nm / 1000000);
    g_pose_deg10 = s_pose_deg10;
    s_vx_mm_s += ((int32_t)(dx_um / elapsed_ms) - s_vx_mm_s) / 3;
    s_vy_mm_s += ((int32_t)(dy_um / elapsed_ms) - s_vy_mm_s) / 3;

    if (s_kind == MOTION_TURN) {
        update_turn(delta_mdeg, elapsed_ms);
    } else if (s_kind != MOTION_NONE) {
        update_move(elapsed_ms);
    }
}
