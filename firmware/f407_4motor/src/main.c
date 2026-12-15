/**
 * main.c -- 四路直流电机驱动板（YB-MNT03 ×2）固件入口
 *
 * 功能：
 *   1) 168MHz 时钟、USART1 控制台（PA9/PA10，115200）
 *   2) TIM3 四路 20kHz PWM + 4 个方向脚（AT8236 驱动）
 *   3) TIM2/TIM8/TIM5/TIM4 四路编码器（四倍频计数 + 测速）
 *   4) 串口命令控制（m/a/s/b/v/e/r/i/!）
 *   5) PC13 心跳灯
 *
 * 上电默认：全部电机短接制动，等待串口命令。
 */
#define APP_VERSION     "1.4.0-survey"

#include "board_config.h"
#include "clock.h"
#include "uart.h"
#include "log.h"
#include "motor.h"
#include "encoder.h"
#include "chassis.h"
#include "speed_ctrl.h"
#include "motion.h"
#include "imu.h"
#include "nav.h"
#include "config.h"
#include "console.h"
#include "stepper.h"
#include "servo.h"
#include "k230.h"
#include "trial.h"
#include "teach.h"

#if CONSOLE_UART_SEL == UART_SEL_USART1
#define CONSOLE_DESC    "USART1 (PA9=TX, PA10=RX)"
#elif CONSOLE_UART_SEL == UART_SEL_USART2
#define CONSOLE_DESC    "USART2 (PA2=TX, PA3=RX)"
#else
#define CONSOLE_DESC    "UART4 (PC10=TX, PC11=RX)"
#endif

/* ============================================================================
 * 板载 LED（PC13，低电平点亮）
 * ==========================================================================*/
static void led_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    GPIOC->MODER = (GPIOC->MODER & ~(3UL << (13U * 2U))) | (1UL << (13U * 2U));
    GPIOC->OTYPER &= ~(1UL << 13U);
    GPIOC->OSPEEDR = (GPIOC->OSPEEDR & ~(3UL << (13U * 2U))) | (1UL << (13U * 2U));
    GPIOC->PUPDR &= ~(3UL << (13U * 2U));
    GPIOC->BSRR = (1UL << 13U);          /* 灭 */
}

static void led_poll(void)
{
    static bool on = false;
    bool want = ((millis() / 500U) & 1U) != 0U;
    if (want != on) {
        on = want;
        GPIOC->BSRR = on ? (1UL << (13U + 16U)) : (1UL << 13U);
    }
}

/* ============================================================================
 * 启动横幅
 * ==========================================================================*/
static void print_banner(void)
{
    log_printf("\r\n\r\n");
    log_printf("============================================================\r\n");
    log_printf(" 四路直流电机驱动固件 v" APP_VERSION " (STM32F407ZGT6)\r\n");
    log_printf(" 编译: " __DATE__ " " __TIME__ "\r\n");
    log_printf(" 时钟: %lu Hz %s\r\n",
               (unsigned long)clock_sysclk_hz(),
               clock_hse_ok() ? "(HSE 8MHz -> PLL 168MHz)" : "(HSI -> PLL 168MHz)");
    log_printf(" 控制台: %s, %lu 8N1\r\n", CONSOLE_DESC, (unsigned long)BOARD_UART_BAUD);
    log_printf(" 电机: %u 路 AT8236（YB-MNT03 ×2）PWM %lu Hz\r\n",
               (unsigned)MOTOR_COUNT, (unsigned long)PWM_FREQ_HZ);
    log_printf(" 编码器: %u 路，%d 计数/圈（11线×30×4）\r\n",
               (unsigned)ENCODER_COUNT, ENCODER_CPR);
    log_printf("------------------------------------------------------------\r\n");
    log_printf(" 板1(TIM3): 电机1 IN1/IN2=PA6/PA7   电机2 IN1/IN2=PB0/PB1\r\n");
    log_printf(" 板2(TIM1): 电机3 IN1/IN2=PE9/PE11  电机4 IN1/IN2=PE13/PE14\r\n");
    log_printf("       编码器1=PA0/PA1  编码器2=PC6/PC7\r\n");
    log_printf("       编码器3=PA2/PA3  编码器4=PB6/PB7\r\n");
    log_printf("============================================================\r\n");
}

/* ============================================================================
 * 自动运行倒计时（LED 快闪，任何串口输入中止）
 * ==========================================================================*/
static bool autorun_countdown(uint32_t sec)
{
    uint32_t t0 = millis();
    uint32_t last_blink = t0;
    bool on = false;

    while ((millis() - t0) < (sec * 1000UL)) {
        stepper_poll();
        uint8_t b;
        if (uart_read_byte(CONSOLE_UART, &b)) {
            GPIOC->BSRR = (1UL << 13U);      /* 灭 */
            return false;
        }
        if ((millis() - last_blink) >= 120UL) {
            last_blink = millis();
            on = !on;
            GPIOC->BSRR = on ? (1UL << (13U + 16U)) : (1UL << 13U);
        }
    }
    GPIOC->BSRR = (1UL << 13U);
    return true;
}

/* ============================================================================
 * main
 * ==========================================================================*/
int main(void)
{
    clock_init();
    led_init();
    uart_init(CONSOLE_UART, BOARD_UART_BAUD);

    stepper_init();
    print_banner();

    bool cfg_ok = config_load();
    cfg_t *cfg = config_get();
    profile_config = cfg->profile;

    motor_init();          /* PWM + 方向脚，默认全停 */
    servo_init();
    k230_init();
    encoder_init();        /* 4 路编码器 */
    speed_ctrl_init();     /* 闭环速度控制 */
    speed_ctrl_set_gains(cfg->wheel_kp100, cfg->wheel_ki100);
    motion_init();         /* 里程计运动 */
    if (imu_init()) log_printf("[IMU] sensor online, require level/tilt/level\r\n");
    else log_printf("[IMU] sensor offline, pose disabled\r\n");
    nav_init();            /* 绝对坐标导航 */
    chassis_init();        /* 麦轮底盘运动学 */
    console_init();
    teach_init();

    /* 应用已加载的里程计与路径配置。 */

    motion_set_cal(cfg->kx, cfg->ky, cfg->kw);

    nav_clear_path();
    for (uint8_t i = 0U; i < cfg->path_len && i < CFG_MAX_POINTS; i++) {
        nav_add_point(cfg->pts[i].x_mm, cfg->pts[i].y_mm, cfg->pts[i].deg10,
                      (uint32_t)cfg->pts[i].dwell_ms);
    }
    nav_set_dwell(2000UL);

    log_printf("[配置] %s  KX=%ld KY=%ld KW=%ld  路径 %u 点\r\n",
               cfg_ok ? "已从 Flash 读取" : "无有效配置，用默认值",
               (long)cfg->kx, (long)cfg->ky, (long)cfg->kw,
               (unsigned)cfg->path_len);

    log_printf("[启动] 电机已停止\r\n");

    /* ---- 自动运行 ---- */
    bool autorun_active = false;
    if (!FIELD_TEST_BOOT && cfg->auto_run && cfg->path_len > 0U) {
        log_printf("[自动] 3 秒后开始执行路径（串口输入任意字符可中止）\r\n");
        if (autorun_countdown(3U)) {
            nav_run_path();
            autorun_active = true;
            log_printf("[自动] 开始执行\r\n");
        } else {
            log_printf("[自动] 已中止，进入手动模式\r\n");
        }
    } else {
        log_printf("[提示] 本次启动不自动运行，等待命令（输入 ? 看帮助）\r\n");
    }

    uint32_t last_speed = millis();

    while (1) {
        bool neutral=true;
        for(unsigned i=0;i<4;i++) if(speed_ctrl_get(i)->target || motor_get_duty(i)) neutral=false;
        imu_poll(neutral);
        if (!imu_ok() && (motion_busy() || nav_busy())) {
            trial_stop("IMU");
            motion_stop();
            nav_stop();
        }
        teach_poll();
        stepper_poll();
        console_poll();
        k230_poll();

        uint32_t now = millis();
        uint32_t elapsed_ms = now - last_speed;
        if (elapsed_ms >= SPEED_PERIOD_MS) {
            last_speed = now;
            encoder_poll(elapsed_ms);         /* 先更新编码器测速 */
            motion_update(elapsed_ms);    /* 读取 IMU 位姿，更新位置控制 */
            trial_tick();
            nav_update(elapsed_ms);           /* 绝对坐标导航 + 路径推进 */
            speed_ctrl_update(elapsed_ms);
        }

        /* 自动循环：跑完一轮后等 2 秒重跑 */
        if (autorun_active && cfg->loop_run && !nav_busy() &&
            nav_path_len() > 0U && nav_path_completed() == nav_path_len()) {
            static uint32_t t_idle = 0U;
            if (t_idle == 0U) {
                t_idle = millis();
            } else if ((millis() - t_idle) >= 2000U) {
                t_idle = 0U;
                nav_run_path();
            }
        }

        led_poll();
    }
}
