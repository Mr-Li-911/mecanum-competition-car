/**
 * console.c -- 麦克纳姆轮底盘调试控制台（USART1 PA9/PA10，115200）
 *
 * 命令（大写 = 运动预设，小写 = 参数命令）：
 *   F / B              前进 / 后退（用当前设定速度）
 *   L / R              左平移 / 右平移
 *   Q / E              左转 / 右转
 *   S                  停止
 *   v <vx> <vy> <w>    速度向量（各 -1000~1000）
 *   r <speed>          设定运动速度 1~1000
 *   m <ch> <duty>      单轮直调（ch=1~4，调试用）
 *   a <d1> <d2> <d3> <d4>  四轮直调（调试用）
 *   e                  查看编码器
 *   z                  编码器清零
 *   i <ch>             反转某轮方向（校准用）
 *   t                  状态
 *   ?  / h             帮助
 */
#include <string.h>
#include <ctype.h>
#include <stdlib.h>
#include <stddef.h>

#include "board_config.h"
#include "uart.h"
#include "log.h"
#include "motor.h"
#include "encoder.h"
#include "chassis.h"
#include "speed_ctrl.h"
#include "motion.h"
#include "nav.h"
#include "imu.h"
#include "imu_mount.h"
#include "config.h"
#include "stepper.h"
#include "servo.h"
#include "k230.h"
#include "competition.h"
#include "trial.h"
#include "console.h"

static char s_line[CONSOLE_LINE_MAX];
static uint8_t s_line_len;
static bool s_overflow;
static uint32_t s_drops;

/* 当前运动速度设定（1~1000） */
static int16_t s_speed = 100;   /* 运动速度（RPM） */

/* ============================================================================
 * 工具
 * ==========================================================================*/
static void echo(const char *s)
{
    uart_write_str(CONSOLE_UART, s);
}

static bool parse_long(const char *s, long min, long max, long *out)
{
    if (s == NULL || *s == '\0') {
        return false;
    }
    char *end = NULL;
    long v = strtol(s, &end, 10);
    if (end == s || *end != '\0') {
        return false;
    }
    if (v < min || v > max) {
        return false;
    }
    *out = v;
    return true;
}

/** 判断是否以 word 开头且其后是空白或结束 */
static bool match_word(const char *s, const char *word)
{
    size_t n = strlen(word);
    if (strncmp(s, word, n) != 0) {
        return false;
    }
    return (s[n] == '\0' || s[n] == ' ' || s[n] == '\t');
}

static const char *next_token(char **p)
{
    char *s = *p;
    while (*s == ' ' || *s == '\t') {
        s++;
    }
    if (*s == '\0') {
        *p = s;
        return NULL;
    }
    char *start = s;
    while (*s != '\0' && *s != ' ' && *s != '\t') {
        s++;
    }
    if (*s != '\0') {
        *s = '\0';
        s++;
    }
    *p = s;
    return start;
}

/* ============================================================================
 * 帮助 / 状态
 * ==========================================================================*/
void console_print_help(void)
{
    echo("\r\n=== 麦克纳姆轮底盘控制台 ===\r\n");
    echo("  trial [ping | X mm | Y mm | T deg]  跑图单段，450ms 无心跳停，S 急停\r\n");
    echo("  J <1..3> <0..270>  1云台 2载物台 3夹爪；J S 查看状态\r\n");
    echo("  J C [ch] / J R [ch]  回中 / 释放；J U <ch> <us> 直接给脉宽\r\n");
    echo("  J M <ch> <us> <ms>  已输出通道本地 50Hz 平滑斜坡（20..60000ms）\r\n");
    echo("  J P <ch> <min> <max> <center>  标定脉宽；J B <-1..270> 云台启动角，-1释放\r\n");
    echo("  k230 [TRA1|TRA2|TRA3|YOLO|STOP]  查看或测试视觉接口\r\n");
    echo("  qr [scan|plan]  查看任务码、通知 ESP32 扫码、预览取放顺序\r\n");
    echo("  prof [G_RPM path_RPM accel decel Kp100]   RPM, RPM/s, 1/s x100\r\n");
    echo("  imucal / imu     重力标定 / 查看安装轴和零偏\r\n");
    echo("  imucal z- | z+   仅平装，芯片朝下用 z-，朝上用 z+，水平静置\r\n");
    echo("  step [info | limit mA | move pulses rpm | stop | reset]   X42S\r\n");
    echo("  F / R / B / L    前进/右/后/左（按键坐标，已旋转90°）\r\n");
    echo("  G <f|b|l|r> <mm> 定距移动（车体系）\r\n");
    echo("      G l=前进(+x)  G r=后退(-x)  G b=左移(+y)  G f=右移(-y)\r\n");
    echo("  T <deg>          定角度转向 例: T 90 / T -90\r\n");
    echo("  cal [kx ky kw]   查看/设置标定系数\r\n");
    echo("  goto <x> <y> [d] 走到绝对坐标（mm / 度）\r\n");
    echo("  pose / zero      查看位姿 / 设当前位置为原点\r\n");
    echo("  pt <x> <y> [d]   路径加点（最多16）\r\n");
    echo("  plist / pclear   查看路径 / 清空路径\r\n");
    echo("  prun / pstop     执行路径 / 停止\r\n");
    echo("  dwell [ms]       查看/设置段间停留（默认2000）\r\n");
    echo("  auto <0|1>       上电自动跑路径\r\n");
    echo("  loop <0|1>       跑完循环重复\r\n");
    echo("  save             把标定+路径写入 Flash\r\n");
    echo("  restore          恢复出厂默认\r\n");
    echo("  Q / E            左转 / 右转\r\n");
    echo("  S                停止\r\n");
    echo("  v <vx> <vy> <w>  速度向量 (-1000~1000)\r\n");
    log_printf("  r <speed>        设定速度 1~1000（当前 %d）\r\n", (int)s_speed);
    echo("  m <ch> <duty>    单轮直调 ch=1~4（调试）\r\n");
    echo("  a <d1> <d2> <d3> <d4>   四轮直调\r\n");
    echo("  w <r1> <r2> <r3> <r4>   直接设四轮目标转速（RPM，闭环）\r\n");
    echo("  c                开关闭环（当前 ");
    echo(speed_ctrl_is_enabled() ? "开" : "关");
    echo("）\r\n");
    echo("  k <kp> <ki>      设置 PI 增益（x100，默认 400 / 50）\r\n");
    echo("  e / z            看编码器 / 清零\r\n");
    echo("  i <ch>           反转某轮（校准方向）\r\n");
    echo("  sx/sy/sw +1|-1  调轴符号（前后/平移/转向）\r\n");
    echo("  t                状态\r\n");
    echo("  轮子: 1=左前 2=右前 3=右后 4=左后\r\n");
    echo("===========================\r\n> ");
}

static void cmd_status(void)
{
    int16_t vx = 0, vy = 0, w = 0;
    chassis_get_velocity(&vx, &vy, &w);
    log_printf("[底盘] 速度=%d  vx=%d vy=%d w=%d\r\n", (int)s_speed, (int)vx, (int)vy, (int)w);
    int32_t kp = 0, ki = 0;
    speed_ctrl_get_gains(&kp, &ki);
    int32_t mx = 0, my = 0, md10 = 0;
    nav_get_pose(&mx, &my, &md10);
    log_printf("[位姿] X=%ld mm  Y=%ld mm  航向=%ld.%ld 度\r\n",
               (long)mx, (long)my, (long)(md10 / 10),
               (long)((md10 < 0 ? -md10 : md10) % 10));
    int sx = 1, sy = 1, sw = 1;
    chassis_get_axis_signs(&sx, &sy, &sw);
    log_printf("[闭环] %s  Kp=%ld.%02ld Ki=%ld.%02ld   轴符号 SX=%+d SY=%+d SW=%+d\r\n",
               speed_ctrl_is_enabled() ? "开" : "关",
               (long)(kp / 100), (long)(kp % 100),
               (long)(ki / 100), (long)(ki % 100),
               sx, sy, sw);
    echo("  轮子  目标RPM  实际RPM  占空比   计数\r\n");
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        const speed_ctrl_t *c = speed_ctrl_get(i);
        log_printf("   %u    %6ld   %6ld   %6d  %8ld\r\n",
                   (unsigned)(i + 1U),
                   (long)(c ? c->target : 0),
                   (long)encoder_get_rpm(i),
                   (int)(c ? c->duty : 0),
                   (long)encoder_get_count(i));
    }
}

static void cmd_speed_view(void)
{
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        log_printf("[电机%u] duty=%ld  rpm=%ld  count=%ld\r\n",
                   (unsigned)(i + 1U),
                   (long)motor_get_duty(i),
                   (long)encoder_get_rpm(i),
                   (long)encoder_get_count(i));
    }
}

/* ============================================================================
 * 命令实现
 * ==========================================================================*/
static void cmd_velocity(char *args)
{
    char *p = args;
    long vx = 0, vy = 0, w = 0;
    if (!parse_long(next_token(&p), -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX, &vx) ||
        !parse_long(next_token(&p), -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX, &vy) ||
        !parse_long(next_token(&p), -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX, &w)) {
        echo("[错误] 用法: v <vx> <vy> <w>，各 -1000~1000\r\n");
        return;
    }
    chassis_set_velocity((int16_t)vx, (int16_t)vy, (int16_t)w);
    log_printf("[底盘] vx=%ld vy=%ld w=%ld\r\n", vx, vy, w);
}

static void cmd_motor(char *args)
{
    char *p = args;
    long ch = 0, duty = 0;
    if (!parse_long(next_token(&p), 1, (long)MOTOR_COUNT, &ch) ||
        !parse_long(next_token(&p), -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX, &duty)) {
        echo("[错误] 用法: m <ch 1-4> <duty -1000~1000>\r\n");
        return;
    }
    motor_set_duty((uint8_t)(ch - 1), (int16_t)duty);
    log_printf("[电机%ld] duty=%ld\r\n", ch, (long)motor_get_duty((uint8_t)(ch - 1)));
}

static void cmd_all(char *args)
{
    char *p = args;
    long d[4] = {0, 0, 0, 0};
    for (uint8_t i = 0U; i < 4U; i++) {
        if (!parse_long(next_token(&p), -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX, &d[i])) {
            echo("[错误] 用法: a <d1> <d2> <d3> <d4>\r\n");
            return;
        }
    }
    for (uint8_t i = 0U; i < 4U; i++) {
        motor_set_duty(i, (int16_t)d[i]);
    }
    log_printf("[电机] 1=%ld 2=%ld 3=%ld 4=%ld\r\n",
               (long)motor_get_duty(0), (long)motor_get_duty(1),
               (long)motor_get_duty(2), (long)motor_get_duty(3));
}

static void cmd_set_speed(char *args)
{
    char *p = args;
    long spd = 0;
    if (!parse_long(next_token(&p), 1, 300, &spd)) {
        echo("[错误] 用法: r <rpm 1-300>\r\n");
        return;
    }
    s_speed = (int16_t)spd;
    log_printf("[底盘] 速度设定为 %ld\r\n", spd);
}

static void cmd_go(char *args)
{
    char *p = args;
    char *dir = (char *)next_token(&p);
    long mm = 0;
    if (dir == NULL || dir[1] != '\0' ||
        !parse_long(next_token(&p), 1, 20000, &mm)) {
        echo("[错误] 用法: G <f|b|l|r> <mm>  例: G f 3000\r\n");
        return;
    }
    /* 方向按操作者坐标系（与按键映射一致）：
     *   操作者前方 = 车体右移   操作者右方 = 车体后退
     *   操作者后方 = 车体左移   操作者左方 = 车体前进 */
    switch (dir[0]) {
    case 'f': case 'F': motion_move(0, -(int32_t)mm); break;
    case 'b': case 'B': motion_move(0, (int32_t)mm);  break;
    case 'l': case 'L': motion_move((int32_t)mm, 0);  break;
    case 'r': case 'R': motion_move(-(int32_t)mm, 0); break;
    default:
        echo("[错误] 方向只能是 f/b/l/r\r\n");
        return;
    }
    log_printf("[里程] 开始移动 %c %ldmm\r\n", dir[0], mm);
}

static void cmd_turn_deg(char *args)
{
    char *p = args;
    long deg = 0;
    if (!parse_long(next_token(&p), -360, 360, &deg) || deg == 0) {
        echo("[错误] 用法: T <deg>  例: T 90 / T -90\r\n");
        return;
    }
    motion_turn((int32_t)deg);
    log_printf("[里程] 开始转向 %ld 度\r\n", deg);
}

static void cmd_cal(char *args)
{
    char *p = args;
    char *a1 = (char *)next_token(&p);
    if (a1 == NULL) {
        int32_t kx = 0, ky = 0, kw = 0;
        motion_get_cal(&kx, &ky, &kw);
        int32_t mx = 0, my = 0, md = 0;
        motion_get_odom(&mx, &my, &md);
        log_printf("[标定] KX=%ld KY=%ld KW=%ld（x1000）\r\n", (long)kx, (long)ky, (long)kw);
        log_printf("[里程] 累计 x=%ldmm y=%ldmm 角度=%ld度 转向计数=%ld\r\n",
                   (long)mx, (long)my, (long)md, (long)g_body_w);
        return;
    }
    long kx = 0, ky = 0, kw = 0;
    /* 注意：不能写 p = a1 再把 p 交给 next_token，
     * 因为 a1 尾部已被写成 '\0'，next_token 会认为字符串结束。
     * 直接解析 a1，之后继续用 p 取后续 token。 */
    if (!parse_long(a1, 1, 100000, &kx)) {
        echo("[错误] 用法: cal <kx> <ky> <kw>（x1000）\r\n");
        return;
    }
    char *a2 = (char *)next_token(&p);
    char *a3 = (char *)next_token(&p);
    if (a2 == NULL || a3 == NULL ||
        !parse_long(a2, 1, 100000, &ky) || !parse_long(a3, 1, 100000, &kw)) {
        echo("[错误] 用法: cal <kx> <ky> <kw>\r\n");
        return;
    }
    motion_set_cal((int32_t)kx, (int32_t)ky, (int32_t)kw);
    log_printf("[标定] 已设为 KX=%ld KY=%ld KW=%ld\r\n", kx, ky, kw);
}

/* ---------------- 配置保存 ---------------- */
static void cmd_save(void)
{
    cfg_t *c = config_get();

    c->profile = profile_config;
    speed_ctrl_get_gains(&c->wheel_kp100, &c->wheel_ki100);
    motion_get_cal(&c->kx, &c->ky, &c->kw);

    uint8_t n = nav_path_len();
    if (n > CFG_MAX_POINTS) { n = CFG_MAX_POINTS; }
    c->path_len = n;
    for (uint8_t i = 0U; i < n; i++) {
        uint32_t dw = 0U;
        nav_path_get(i, &c->pts[i].x_mm, &c->pts[i].y_mm, &c->pts[i].deg10, &dw);
        c->pts[i].dwell_ms = (int32_t)dw;
    }

    if (config_save()) {
        log_printf("[Flash] 已保存：KX=%ld KY=%ld KW=%ld  路径 %u 点  自动跑=%s 循环=%s\r\n",
                   (long)c->kx, (long)c->ky, (long)c->kw, (unsigned)n,
                   c->auto_run ? "开" : "关", c->loop_run ? "开" : "关");
    } else {
        echo("[Flash] 保存失败\r\n");
    }
}

static void cmd_auto(char *args)
{
    char *p = args;
    long v = -1;
    cfg_t *c = config_get();
    if (parse_long((char *)next_token(&p), 0, 1, &v)) {
        c->auto_run = (uint8_t)v;
        log_printf("[配置] 上电自动跑 = %s（记得 save）\r\n", v ? "开" : "关");
    } else {
        log_printf("[配置] 上电自动跑 = %s\r\n", c->auto_run ? "开" : "关");
    }
}

static void cmd_loop(char *args)
{
    char *p = args;
    long v = -1;
    cfg_t *c = config_get();
    if (parse_long((char *)next_token(&p), 0, 1, &v)) {
        c->loop_run = (uint8_t)v;
        log_printf("[配置] 循环运行 = %s（记得 save）\r\n", v ? "开" : "关");
    } else {
        log_printf("[配置] 循环运行 = %s\r\n", c->loop_run ? "开" : "关");
    }
}

static void cmd_restore(void)
{
    for (unsigned i = 0; i < SERVO_COUNT; i++) servo_release(i);
    config_reset_default();
    cfg_t *c = config_get();
    motion_set_cal(c->kx, c->ky, c->kw);
    profile_config = c->profile;
    speed_ctrl_set_gains(c->wheel_kp100, c->wheel_ki100);
    imu_init();
    nav_clear_path();
    echo("[配置] 已恢复默认（路径清空，自动跑关闭）\r\n");
}

/* ---------------- 绝对坐标导航 ---------------- */
static void cmd_goto(char *args)
{
    char *p = args;
    long x = 0, y = 0, d = 0;
    int32_t cx = 0, cy = 0, cd = 0;
    nav_get_pose(&cx, &cy, &cd);

    if (!parse_long(next_token(&p), -20000, 20000, &x) ||
        !parse_long(next_token(&p), -20000, 20000, &y)) {
        echo("[错误] 用法: goto <x_mm> <y_mm> [<deg>]\r\n");
        return;
    }
    char *pt = (char *)next_token(&p);
    bool use_deg = false;
    if (pt != NULL && parse_long(pt, -360, 360, &d)) {
        use_deg = true;
    }
    if (!nav_goto((int32_t)x, (int32_t)y, use_deg, (int32_t)(d * 10))) {
        echo("[错误] 正在执行别的动作，先发 ps 停止\r\n");
        return;
    }
    log_printf("[导航] 目标 (%ld, %ld) mm%s\r\n", x, y, use_deg ? " + 转向" : "");
    if (use_deg) {
        log_printf("[导航] 目标航向 %ld 度\r\n", d);
    }
    log_printf("[导航] 当前位姿 (%ld, %ld) mm  %ld.%ld 度\r\n",
               (long)cx, (long)cy, (long)(cd / 10),
               (long)((cd < 0 ? -cd : cd) % 10));
}

/* ---------------- IMU ---------------- */
static void cmd_motion_state(void)
{
    int32_t bvx = 0, bvy = 0;
    motion_get_body_speed(&bvx, &bvy);
    log_printf("[MOTION] kind=%ld  target=%ld  done=%ld\r\n",
               (long)g_motion_kind, (long)g_motion_target, (long)g_motion_done);
    if (g_motion_kind == MOTION_TURN) {
        log_printf("[MOTION] 转角单位=0.1度 角源=%s 输出=%ldRPM 超时=%d\r\n",
                   g_motion_using_imu ? "IMU" : "ENC", (long)g_motion_spd, g_motion_turn_timeout);
    } else {
        log_printf("[MOTION] 剩余=%ldmm  速度沿目标=%ldmm/s  输出=%ldRPM  停滞=%d\r\n",
                   (long)g_motion_remain_mm, (long)g_motion_valong, (long)g_motion_spd,
                   g_motion_move_stalled);
    }
    log_printf("[MOTION] 车体系速度 vx=%ld vy=%ld mm/s  busy=%d\r\n",
               (long)bvx, (long)bvy, motion_busy() ? 1 : 0);
}

static void cmd_i2cscan(void)
{
    uint8_t found[16];
    echo("[I2C] 扫描 PB10/PB11 (I2C2) 0x08~0x77 ...\r\n");
    int n = imu_i2c_scan(found, 16);
    if (n == 0) {
        echo("[I2C] 没有设备应答\r\n");
        int e = imu_i2c_last_error();
        log_printf("[I2C] 最后错误码 = %d  (1=起始超时 2=地址NACK)\r\n", e);
        echo("[I2C] 尝试总线恢复后重扫 ...\r\n");
        imu_i2c_recover();
        n = imu_i2c_scan(found, 16);
        if (n == 0) {
            echo("[I2C] 恢复后仍无应答\r\n");
            return;
        }
    }
    log_printf("[I2C] 找到 %d 个设备：\r\n", n);
    for (int i = 0; i < n && i < 16; i++) {
        log_printf("      0x%02X\r\n", (unsigned)found[i]);
    }
    echo("      （MPU-6050 正常应为 0x68，AD0 接高为 0x69）\r\n");
}

static void cmd_imuinit(void)
{
    echo("[IMU] 重新初始化 ...\r\n");
    if (imu_init()) {
        echo("[IMU] 初始化成功\r\n");
    } else {
        int who = imu_whoami();
        if (who >= 0) {
            log_printf("[IMU] WHO_AM_I = 0x%02X（不在支持列表，但总线通）\r\n", (unsigned)who);
        } else {
            log_printf("[IMU] WHO_AM_I 读取失败，I2C 错误码 = %d\r\n", imu_i2c_last_error());
        }
    }
}

static void cmd_imu(void)
{
    cfg_t *cfg = config_get();
    log_printf("[IMU] ready=%u up_q14=%ld,%ld,%ld bias=%ld,%ld,%ld raw\r\n",
        (unsigned)imu_ok(), (long)cfg->up_q14[0], (long)cfg->up_q14[1], (long)cfg->up_q14[2],
        (long)cfg->gyro_bias[0], (long)cfg->gyro_bias[1], (long)cfg->gyro_bias[2]);
    if (!imu_ok()) {
        echo("[IMU] 请检查接线并水平静置后发送 imucal；当前角源为编码器。\r\n");
        return;
    }
    int16_t ax = 0, ay = 0, az = 0;
    (void)imu_read_accel(&ax, &ay, &az);
    int32_t yaw10 = imu_yaw_d10();
    int32_t rate10 = imu_rate_d10();
    int16_t temp = imu_temperature_c100();

    log_printf("[IMU] 航向=%s%ld.%ld 度  角速度=%s%ld.%ld 度/秒  yaw_cd=%ld src=%s\r\n",
               yaw10 < 0 ? "-" : "", labs(yaw10 / 10), labs(yaw10 % 10),
               rate10 < 0 ? "-" : "", labs(rate10 / 10), labs(rate10 % 10),
               (long)imu_yaw_cd(), g_motion_using_imu ? "IMU" : "ENC");
    log_printf("[IMU] 加速度 ax=%d ay=%d az=%d   温度=%d.%02d C\r\n",
               ax, ay, az, temp / 100, (temp < 0 ? -temp : temp) % 100);
    {
        int32_t px = 0, py = 0, pd = 0;
        motion_get_pose(&px, &py, &pd);
        log_printf("[IMU] 融合航向=%s%ld.%ld 度（位姿用的是这个）\r\n",
                   pd < 0 ? "-" : "", labs(pd / 10), labs(pd % 10));
    }
}

static void cmd_imucal(char *args)
{
    const char *axis = next_token(&args);
    int sign = 0;
    if (axis) {
        if (strcmp(axis, "z-") == 0) sign = -1;
        if (strcmp(axis, "z+") == 0) sign = 1;
        if (!sign || next_token(&args)) {
            echo("[错误] 用法 imucal 或 imucal z- 或 imucal z+，原标定未改。\r\n");
            return;
        }
    }
    if (!imu_calibrate(sign)) {
        if (sign)
            log_printf("[IMU] 标定失败 reason=%d (1未静止 2陀螺冻结 3零偏超限) "
                       "Z轴 bias=%ld range=%ld。当前使用编码器。\r\n",
                       imu_mount_last_reject, imu_mount_last_bias, imu_mount_last_range);
        else
            echo("[IMU] 重力标定失败，检查通信、振动、重力合量和零偏。当前使用编码器。\r\n");
        return;
    }
    motion_resync_imu();
    if (sign)
        log_printf("[IMU] 已标定 %s 零偏，仅用 Z 轴。手动核对左转 +90 度后再 save。\r\n", axis);
    else
        echo("[IMU] 已标定三轴零偏和安装方向，手动核对后再 save。\r\n");
    /* A fresh motion cycle is needed before reporting the live angle source. */
    if (!sign) cmd_imu();
    else echo("[IMU] 发送 imu 查看零偏及当前角源。\r\n");
}

static void cmd_pose(void)
{
    int32_t x = 0, y = 0, d = 0;
    nav_get_pose(&x, &y, &d);

    int32_t ex = 0, ed = 0;
    nav_get_last_error(&ex, &ed);

    const char *m = "空闲";
    switch (nav_mode()) {
    case NAV_GOTO: m = "走向目标"; break;
    case NAV_TURN: m = "纠正航向"; break;
    case NAV_PATH: m = "执行路径"; break;
    default: break;
    }

    log_printf("[位姿] X=%ld mm  Y=%ld mm  航向=%ld.%ld 度\r\n",
               (long)x, (long)y, (long)(d / 10),
               (long)((d < 0 ? -d : d) % 10));
    log_printf("[导航] %s  上次误差 %ld mm / %ld.%ld 度\r\n",
               m, (long)ex, (long)(ed / 10),
               (long)((ed < 0 ? -ed : ed) % 10));
    log_printf("[路径进度] %u/%u\r\n", (unsigned)nav_path_completed(), (unsigned)nav_path_len());
}

static void cmd_path_add(char *args)
{
    char *p = args;
    long x = 0, y = 0, d = 0;
    if (!parse_long(next_token(&p), -20000, 20000, &x) ||
        !parse_long(next_token(&p), -20000, 20000, &y)) {
        echo("[错误] 用法: pt <x_mm> <y_mm> [<deg>]\r\n");
        return;
    }
    char *pd = (char *)next_token(&p);
    if (pd != NULL && !parse_long(pd, -360, 360, &d)) {
        echo("[错误] 角度范围 -360~360\r\n");
        return;
    }
    long dw = 2000;
    char *pw = (char *)next_token(&p);
    if (pw != NULL && !parse_long(pw, 0, 10000, &dw)) {
        echo("[错误] 停留 0~10000 ms\r\n");
        return;
    }
    if (!nav_add_point((int32_t)x, (int32_t)y, (int32_t)(d * 10), (uint32_t)dw)) {
        echo("[错误] 路径已满（最多 16 点）\r\n");
        return;
    }
    log_printf("[路径] 第 %u 点: (%ld, %ld) mm %ld.%ld 度 停 %ldms\r\n",
               (unsigned)nav_path_len(), x, y, (long)(d / 10),
               (long)((d < 0 ? -d : d) % 10), dw);
}

static void cmd_path_list(void)
{
    uint8_t n = nav_path_len();
    if (n == 0U) {
        echo("[路径] 空\r\n");
        return;
    }
    log_printf("[路径] 共 %u 点，当前执行到第 %u 点\r\n",
               (unsigned)n, (unsigned)(nav_path_index() + 1U));
    for (uint8_t i = 0U; i < n; i++) {
        int32_t x = 0, y = 0, d = 0;
        uint32_t dw = 0U;
        nav_path_get(i, &x, &y, &d, &dw);
        log_printf("  %u: (%ld, %ld) mm  %ld.%ld 度 停%lums%s\r\n",
                   (unsigned)(i + 1U), (long)x, (long)y,
                   (long)(d / 10), (long)((d < 0 ? -d : d) % 10), (unsigned long)dw,
                   (i == nav_path_index() && nav_busy()) ? "  <-- 当前" : "");
    }
}

static void cmd_path_run(void)
{
    if (motion_busy()) {
        echo("[路径] 正在执行 G/T，请先发 S 停车\r\n");
        return;
    }
    if (nav_path_len() == 0U) {
        echo("[错误] 路径为空，先用 pt 添加\r\n");
        return;
    }
    nav_run_path();
    log_printf("[路径] 开始执行 %u 个点\r\n", (unsigned)nav_path_len());
}

static void cmd_axis(char *args, char axis)
{
    char *p = args;
    long v = 0;
    if (!parse_long(next_token(&p), -1, 1, &v) || v == 0) {
        echo("[错误] 用法: sx +1 / sx -1（sy、sw 同理）\r\n");
        return;
    }
    int32_t mx = 0, my = 0, md10 = 0;
    nav_get_pose(&mx, &my, &md10);
    log_printf("[位姿] X=%ld mm  Y=%ld mm  航向=%ld.%ld 度\r\n",
               (long)mx, (long)my, (long)(md10 / 10),
               (long)((md10 < 0 ? -md10 : md10) % 10));
    int sx = 1, sy = 1, sw = 1;
    chassis_get_axis_signs(&sx, &sy, &sw);
    if (axis == 'x') { sx = (int)v; }
    else if (axis == 'y') { sy = (int)v; }
    else { sw = (int)v; }
    chassis_set_axis_signs(sx, sy, sw);
    log_printf("[底盘] 符号 SX=%+d SY=%+d SW=%+d\r\n", sx, sy, sw);
}

static void cmd_wheel_rpm(char *args)
{
    char *p = args;
    long r[4] = {0, 0, 0, 0};
    for (uint8_t i = 0U; i < 4U; i++) {
        if (!parse_long(next_token(&p), -500, 500, &r[i])) {
            echo("[错误] 用法: w <r1> <r2> <r3> <r4>，各 -500~500 RPM\r\n");
            return;
        }
    }
    speed_ctrl_set_all((int32_t)r[0], (int32_t)r[1], (int32_t)r[2], (int32_t)r[3]);
    log_printf("[闭环] 目标 1=%ld 2=%ld 3=%ld 4=%ld RPM\r\n", r[0], r[1], r[2], r[3]);
}

static void cmd_gains(char *args)
{
    char *p = args;
    long kp = 0, ki = 0;
    if (!parse_long(next_token(&p), 0, 5000, &kp) ||
        !parse_long(next_token(&p), 0, 1000, &ki)) {
        echo("[错误] 用法: k <kp x100> <ki x100>，例如 k 400 15 表示 Kp=4.00 Ki=0.15\r\n");
        return;
    }
    speed_ctrl_set_gains((int32_t)kp, (int32_t)ki);
    log_printf("[闭环] 增益 Kp=%ld.%02ld Ki=%ld.%02ld\r\n",
               (long)(kp / 100), (long)(kp % 100),
               (long)(ki / 100), (long)(ki % 100));
}

static void cmd_invert(char *args)
{
    char *p = args;
    long ch = 0;
    if (!parse_long(next_token(&p), 1, (long)MOTOR_COUNT, &ch)) {
        echo("[错误] 用法: i <ch 1-4>\r\n");
        return;
    }
    uint8_t idx = (uint8_t)(ch - 1);
    bool now = !motor_get_reversed(idx);
    motor_set_reversed(idx, now);
    log_printf("[电机%ld] 方向已%s\r\n", ch, now ? "反转" : "恢复正常");
}

/* ============================================================================
 * 行处理
 * ==========================================================================*/
static bool stationary(void)
{
    if (nav_busy() || motion_busy() || stepper_busy()) return false;
    for (int ch = 0; ch < 4; ch++) {
        if (speed_ctrl_get(ch)->target || motor_get_duty(ch) || abs(encoder_get_rpm(ch)) > 2) return false;
    }
    return true;
}

static void cmd_profile(char *args)
{
    char *p = args;
    const char *arg = next_token(&p);
    if (arg) {
        long v[5];
        for (int i=0; i<5; i++) {
            if (!parse_long(i ? next_token(&p) : arg, 1, 2000, &v[i])) goto invalid;
        }
        profile_config_t c = {v[0],v[1],v[2],v[3],v[4]};
        if (next_token(&p) || !profile_valid(&c)) goto invalid;
        profile_config = c;
    }
    int32_t kp, ki;
    speed_ctrl_get_gains(&kp, &ki);
    log_printf("[PROF] G=%ld path=%ld RPM accel=%ld decel=%ld RPM/s posKp100=%ld wheelPI100=%ld,%ld\r\n",
        (long)profile_config.move_rpm, (long)profile_config.path_rpm, (long)profile_config.accel,
        (long)profile_config.decel, (long)profile_config.kp100, (long)kp, (long)ki);
    return;
invalid:
    echo("[错误] prof <5..240> <5..240> <10..800> <10..1000> <10..2000>\r\n");
}

static void cmd_step(char *args)
{
    const char *op = next_token(&args);
    if (op) {
        long a,b;
        if (!strcmp(op,"info") && !next_token(&args)) {
            if (!stationary() || !stepper_info()) echo("[STEP INFO] 请先停稳并确认驱动已失能\r\n");
        } else if (!strcmp(op,"limit") && parse_long(next_token(&args),0,5000,&a) &&
            !next_token(&args) && !stepper_busy()) {
            config_get()->step_limit_ma = a;
        } else if (!strcmp(op,"move") && parse_long(next_token(&args),-32000,32000,&a) &&
                   parse_long(next_token(&args),1,120,&b) && !next_token(&args)) {
            if (!stepper_move(a,b)) echo("[STEP] rejected (limit, distance, state or latch)\r\n");
        } else if (!strcmp(op,"stop") && !next_token(&args)) stepper_stop();
        else if (!strcmp(op,"reset") && !next_token(&args)) stepper_reset();
        else echo("[错误] step [info | limit mA | move pulses rpm | stop | reset]\r\n");
    }
    stepper_report();
}

static void servo_status(void)
{
    static const char *const names[] = {"云台", "载物台", "夹爪"};
    const cfg_t *cfg = config_get();
    for (unsigned i = 0; i < SERVO_COUNT; i++) {
        const servo_limits_t *p = &cfg->servo[i];
        log_printf("[J%u %s] %ddeg %uus %u..%u C=%u %s\r\n", i+1, names[i],
                   servo_get_angle(i), servo_get_pulse_us(i), p->min_us, p->max_us,
                   p->center_us, servo_is_released(i) ? "释放" : "输出");
    }
    log_printf("[J] boot=%d (-1=释放) field_inhibit=%u\r\n", cfg->gimbal_boot_deg, FIELD_TEST_BOOT);
}

static void cmd_servo(char *args)
{
    const char *op = next_token(&args);
    if (!op || !op[0] || op[1]) goto invalid;
    int action = tolower((unsigned char)op[0]);
    long channel, value;
    if (action == 's' && !next_token(&args)) {
        servo_status();
        return;
    }
    if (action == 'c' || action == 'r') {
        const char *which = next_token(&args);
        channel = 0;
        if (which && (!parse_long(which, 1, SERVO_COUNT, &channel) || next_token(&args))) goto invalid;
        for (unsigned i = 0; i < SERVO_COUNT; i++) {
            if (channel && channel != (long)i+1) continue;
            if (action == 'c') servo_center(i);
            else servo_release(i);
        }
        servo_status();
        return;
    }
    if (action == 'b') {
        if (!parse_long(next_token(&args), SERVO_BOOT_RELEASE, SERVO_ANGLE_MAX, &value) ||
            next_token(&args)) goto invalid;
        config_get()->gimbal_boot_deg = (int16_t)value;
        log_printf("[J] boot=%ld; save 后下次上电生效\r\n", value);
        return;
    }
    if (action == 'm') {
        long channel_m, target_us, duration_ms;
        if (!parse_long(next_token(&args), 1, SERVO_COUNT, &channel_m) ||
            !parse_long(next_token(&args), 500, 2500, &target_us) ||
            !parse_long(next_token(&args), 20, 60000, &duration_ms) ||
            next_token(&args)) goto invalid;
        uint8_t m_idx = (uint8_t)(channel_m - 1);
        const servo_limits_t *m_limits = &config_get()->servo[m_idx];
        if (target_us < (long)m_limits->min_us || target_us > (long)m_limits->max_us ||
            !servo_ramp_start(m_idx, (uint16_t)target_us, (uint32_t)duration_ms))
            goto invalid;
        log_printf("[J%ld] RAMP %ldus %ldms\r\n", channel_m, target_us, duration_ms);
        return;
    }
    const char *number = (action == 'p' || action == 'u') ? next_token(&args) : op;
    if (!parse_long(number, 1, SERVO_COUNT, &channel)) goto invalid;
    uint8_t idx = (uint8_t)(channel-1);
    if (action == 'p') {
        long lo, hi, mid;
        if (!parse_long(next_token(&args), 500, 2500, &lo) ||
            !parse_long(next_token(&args), 500, 2500, &hi) ||
            !parse_long(next_token(&args), 500, 2500, &mid) || next_token(&args) ||
            !servo_configure(idx, lo, hi, mid)) goto invalid;
        log_printf("[J%ld] %ld..%ldus C=%ldus; save 保存\r\n", channel, lo, hi, mid);
        return;
    }
    if (action == 'u') {
        const servo_limits_t *p = &config_get()->servo[idx];
        if (!parse_long(next_token(&args), p->min_us, p->max_us, &value) || next_token(&args))
            goto invalid;
        servo_set_pulse_us(idx, value);
    } else {
        if (!parse_long(next_token(&args), 0, SERVO_ANGLE_MAX, &value) || next_token(&args))
            goto invalid;
        servo_set_angle(idx, value);
    }
    log_printf("[J%ld] %ddeg %uus\r\n", channel, servo_get_angle(idx), servo_get_pulse_us(idx));
    return;
invalid:
    echo("[错误] J 通道/参数越界或格式错误，J S 查范围，? 查用法\r\n");
}

static void execute(char *line)
{
    char *p = line;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    if (*p == '\0') {
        return;
    }

    if (match_word(p,"trial")) {
        char *args=p+5;
        const char *op=next_token(&args);
        if (!op) { trial_report(); return; }
        if (!strcmp(op,"ping") && !next_token(&args)) { trial_ping(); return; }
        long value;
        if (!op[1] && parse_long(next_token(&args),-2000,2000,&value) &&
            !next_token(&args) && stationary() && trial_begin(op[0],value)) return;
        echo("[TRIAL] REJECT\r\n");
        return;
    }
    if (trial_active() && !match_word(p,"S") && !match_word(p,"s")) {
        if (match_word(p,"pstop")) trial_stop("STOP");
        else echo("[TRIAL] busy, S to stop\r\n");
        return;
    }
    if (match_word(p,"J") || match_word(p,"j")) { cmd_servo(p+1); return; }
    if (*p=='@') { competition_receive(p); return; }
    if (match_word(p,"qr")) {
        char *args=p+2;
        const char *op=next_token(&args);
        if (!op) competition_report();
        else if (next_token(&args)) echo("[QR] qr [scan|plan]\r\n");
        else if (!strcmp(op,"plan")) {
            if (stationary()) competition_preview();
            else echo("[QR] 请先停车\r\n");
        }
        else if (strcmp(op,"scan")) echo("[QR] qr [scan|plan]\r\n");
        else if (!stationary()) echo("[QR] 请先停车\r\n");
        else if (!competition_scan()) echo("[QR] WAIT\r\n");
        return;
    }
    if (match_word(p,"k230")) {
        char *args=p+4;
        const char *op=next_token(&args);
        if (!op) k230_report();
        else if (next_token(&args) || !k230_request(op))
            echo("[K230] 忙或命令无效。超时后发 k230 STOP 等 OK STOP\r\n");
        else log_printf("[K230] TX %s\r\n",op);
        return;
    }
    if (match_word(p,"step")) { cmd_step(p+4); return; }
    if (match_word(p,"prof")) { cmd_profile(p+4); return; }
    if ((match_word(p,"imucal") || match_word(p,"imuinit") || match_word(p,"save") ||
         match_word(p,"restore")) && !stationary()) {
        echo("[错误] 请先停车并等四轮停稳。\r\n"); return;
    }
    if (!speed_ctrl_is_enabled() && (match_word(p,"G") || match_word(p,"T") ||
        match_word(p,"prun") || match_word(p,"goto"))) speed_ctrl_enable(true);
    /* 标定：cal [kx ky kw] */
    if (p[0] == 'c' && p[1] == 'a' && p[2] == 'l' &&
        (p[3] == '\0' || p[3] == ' ' || p[3] == '\t')) {
        cmd_cal(p + 3);
        return;
    }

    /* 配置保存 / 自动运行 */
    if (match_word(p, "save"))    { cmd_save();              return; }
    if (match_word(p, "auto"))    { cmd_auto(p + 4);         return; }
    if (match_word(p, "loop"))    { cmd_loop(p + 4);         return; }
    if (match_word(p, "restore")) { cmd_restore();           return; }

    /* 段间停留时间：dwell <ms> */
    if (match_word(p, "dwell")) {
        char *q = p + 5;
        while (*q == ' ' || *q == '\t') { q++; }
        long ms = -1;
        if (parse_long(q, 0, 10000, &ms)) {
            nav_set_dwell((uint32_t)ms);
            log_printf("[导航] 段间停留设为 %ld ms\r\n", ms);
        } else {
            log_printf("[导航] 段间停留 %lu ms\r\n", (unsigned long)nav_get_dwell());
        }
        return;
    }

    /* 导航命令（多字母，按前缀匹配） */
    if (match_word(p, "goto"))   { cmd_goto(p + 4);          return; }
    if (match_word(p, "ms"))      { cmd_motion_state();       return; }
    if (match_word(p, "i2cscan")) { cmd_i2cscan();           return; }
    if (match_word(p, "imuinit")) { cmd_imuinit();           return; }
    if (match_word(p, "imucal")) { cmd_imucal(p + 6);        return; }
    if (match_word(p, "imuzero")){ imu_zero_yaw(); motion_resync_imu(); echo("[IMU] 航向已清零并重新对齐融合\r\n"); return; }
    if (match_word(p, "imu"))    { cmd_imu();                return; }
    if (match_word(p, "pose"))   { cmd_pose();               return; }
    if (match_word(p, "zero"))   { nav_zero(); echo("[导航] 当前位置已设为原点 (0,0,0)\r\n"); return; }
    if (match_word(p, "pt"))     { cmd_path_add(p + 2);      return; }
    if (match_word(p, "pclear")) { nav_clear_path(); echo("[路径] 已清空\r\n"); return; }
    if (match_word(p, "plist"))  { cmd_path_list();          return; }
    if (match_word(p, "prun"))   { cmd_path_run();           return; }
    if (match_word(p, "pstop"))  { nav_stop(); echo("[导航] 已停止\r\n"); return; }

    /* 距离 / 角度运动：G / T */
    if ((p[0] == 'G' || p[0] == 'T') && (p[1] == ' ' || p[1] == '\t')) {
        if (nav_busy()) { echo("[里程] 正在导航，请先发 pstop\r\n"); return; }
        if (p[0] == 'G') { cmd_go(p + 1); return; }
        cmd_turn_deg(p + 1);
        return;
    }

    /* 三轴符号调整：sx / sy / sw */
    if (p[0] == 's' && p[2] != '\0' && (p[2] == ' ' || p[2] == '\t')) {
        if (p[1] == 'x') { cmd_axis(p + 2, 'x'); return; }
        if (p[1] == 'y') { cmd_axis(p + 2, 'y'); return; }
        if (p[1] == 'w') { cmd_axis(p + 2, 'w'); return; }
    }

    /* 大写运动预设
     * ★ 按键坐标系旋转 90°（用户要求）：
     *      前进信号 -> 实际向右     右信号 -> 实际向后
     *      后信号   -> 实际向左     左信号 -> 实际向前
     *   Q/E 转向不变。
     */
    /* A truncated @QR line must never be interpreted as a 'Q' turn. */
    if (strchr("FRBLQE",*p) && p[1]) {
        echo("[错误] 单键运动命令有多余字符\r\n");
        return;
    }
    switch (*p) {
    case 'F': chassis_strafe_right(s_speed); log_printf("[键] 前进->右移 %d\r\n", (int)s_speed); return;
    case 'R': chassis_backward(s_speed);     log_printf("[键] 右->后退 %d\r\n", (int)s_speed); return;
    case 'B': chassis_strafe_left(s_speed);  log_printf("[键] 后->左移 %d\r\n", (int)s_speed); return;
    case 'L': chassis_forward(s_speed);      log_printf("[键] 左->前进 %d\r\n", (int)s_speed); return;
    case 'Q': chassis_turn_left(s_speed);    log_printf("[底盘] 左转 %d\r\n", (int)s_speed); return;
    case 'E': chassis_turn_right(s_speed);   log_printf("[底盘] 右转 %d\r\n", (int)s_speed); return;
    case 'S': case 's':
        trial_stop("STOP");
        stepper_stop(); nav_stop(); motion_stop();
        competition_cancel();
        if (k230_state()!=K_IDLE) k230_request("STOP");
        echo("[底盘] 停止\r\n");
        return;
    default: break;
    }

    char key = (char)tolower((unsigned char)*p);
    char *args = p + 1;
    while (*args == ' ' || *args == '\t') {
        args++;
    }

    switch (key) {
    case '?':
    case 'h':
        console_print_help();
        break;
    case 'v':
        cmd_velocity(args);
        break;
    case 'm':
        cmd_motor(args);
        break;
    case 'a':
        cmd_all(args);
        break;
    case 'r':
        cmd_set_speed(args);
        break;
    case 'e':
        cmd_speed_view();
        break;
    case 'z':
        encoder_reset_all();
        echo("[编码器] 已清零\r\n");
        break;
    case 'i':
        cmd_invert(args);
        break;
    case 'w':
        cmd_wheel_rpm(args);
        break;
    case 'c':
        if (motion_busy() || nav_busy()) { echo("[错误] 定位中，请先停车。\r\n"); return; }
        speed_ctrl_enable(!speed_ctrl_is_enabled());
        log_printf("[闭环] 已%s\r\n", speed_ctrl_is_enabled() ? "开启" : "关闭");
        break;
    case 'k':
        cmd_gains(args);
        break;
    case 't':
        cmd_status();
        break;
    default:
        log_printf("[控制台] 未知命令 '%c'\r\n", key);
        echo("输入 ? 查看帮助\r\n");
        break;
    }
}

/* ============================================================================
 * 公共接口
 * ==========================================================================*/
void console_init(void)
{
    s_line_len = 0U;
    s_overflow = false;
    s_drops = uart_rx_drop_count(CONSOLE_UART);
    echo("\r\n麦克纳姆轮底盘控制台就绪（输入 ? 查看帮助）\r\n> ");
}

void console_poll(void)
{
    uint8_t b;
    while (uart_read_byte(CONSOLE_UART, &b)) {
        uint32_t drops = uart_rx_drop_count(CONSOLE_UART);
        if (drops != s_drops) {
            s_drops = drops;
            s_overflow = true;
        }
        if (b == '\r' || b == '\n') {
            echo("\r\n");
            if (s_overflow) {
                if (s_line_len==1 && (s_line[0]=='S' || s_line[0]=='s')) {
                    s_line[1]=0;
                    execute(s_line);
                } else echo("[错误] 命令过长或串口丢包，整行已丢弃。\r\n");
                s_overflow = false;
                s_line_len = 0;
            } else if (s_line_len > 0U) {
                s_line[s_line_len] = '\0';
                s_line_len = 0U;
                execute(s_line);
            }
            echo("> ");
            return;
        } else if (b == 0x08U || b == 0x7FU) {
            if (s_line_len > 0U) {
                s_line_len--;
                echo("\b \b");
            }
        } else if (b >= 0x20U && b <= 0x7EU) {
            if (s_line_len < (CONSOLE_LINE_MAX - 1U)) {
                s_line[s_line_len++] = (char)b;
                char tmp[2] = { (char)b, '\0' };
                echo(tmp);
            } else s_overflow = true;
        }
    }
}
