/**
 * board_config.h -- 四路直流电机驱动（YB-MNT03 稳压板 ×2 + GB37-520 编码电机）
 *
 * ============================ 引脚分配 ============================
 *
 *  板1（电机 1、2）—— TIM3 @20kHz
 *    电机1  IN1 = PA6  (TIM3_CH1)   IN2 = PA7  (TIM3_CH2)
 *    电机2  IN1 = PB0  (TIM3_CH3)   IN2 = PB1  (TIM3_CH4)
 *    编码器1 PA0(TIM2_CH1) / PA1(TIM2_CH2)
 *    编码器2 PC6(TIM8_CH1) / PC7(TIM8_CH2)
 *
 *  板2（电机 3、4）—— TIM1 @20kHz（高级定时器，已使能 MOE）
 *    电机3  IN1 = PE9  (TIM1_CH1)   IN2 = PE11 (TIM1_CH2)
 *    电机4  IN1 = PE13 (TIM1_CH3)   IN2 = PE14 (TIM1_CH4)
 *    编码器3 PA2(TIM5_CH1) / PA3(TIM5_CH2)
 *    编码器4 PB6(TIM4_CH1) / PB7(TIM4_CH2)
 *
 *  控制台：USART1  PA9=TX / PA10=RX，115200 8N1
 *  舵机：PE5/TIM9_CH1 云台，PB9/TIM11_CH1 载物台，PE6/TIM9_CH2 夹爪
 *  K230 预留：USART3 PD8/TX、PD9/RX，115200 8N1
 *  心跳灯：PC13（低电平点亮）
 *
 * 控制方式（正反双向调速）：
 *  正转：IN1 = PWM(d)，IN2 = 0
 *  反转：IN1 = 0，IN2 = PWM(d)
 *  停止：IN1 = IN2 = 0（滑行）
 *  刹车：IN1 = IN2 = 1
 */
#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "stm32f4xx.h"

/* ============================================================================
 * 1. 时钟 / 串口
 * ==========================================================================*/
#define BOARD_HSE_HZ            8000000U
#define BOARD_SYSCLK_HZ         168000000U
#define BOARD_UART_BAUD         115200U

#define K230_UART_BAUD          115200U
/* Field testing: inhibit legacy autorun and servo boot pulses, keep Flash intact. */
#define FIELD_TEST_BOOT         1

#define UART_SEL_USART1         1
#define UART_SEL_USART2         2
#define UART_SEL_UART4          4

#ifndef ZDT_UART_SEL
#define ZDT_UART_SEL            UART_SEL_UART4        /* X42S 自动收发 RS485，PC10/PC11 */
#endif
#ifndef CONSOLE_UART_SEL
#define CONSOLE_UART_SEL        UART_SEL_USART1       /* 调试控制台 PA9/PA10 */
#endif

#if (ZDT_UART_SEL != UART_SEL_USART1) && (ZDT_UART_SEL != UART_SEL_USART2) && (ZDT_UART_SEL != UART_SEL_UART4)
#error "ZDT_UART_SEL 非法"
#endif
#if (CONSOLE_UART_SEL != UART_SEL_USART1) && (CONSOLE_UART_SEL != UART_SEL_USART2) && (CONSOLE_UART_SEL != UART_SEL_UART4)
#error "CONSOLE_UART_SEL 非法"
#endif
#if ZDT_UART_SEL == CONSOLE_UART_SEL
#error "ZDT_UART_SEL 与 CONSOLE_UART_SEL 不能相同"
#endif

#define RS485_DE_ENABLE         0
#define RS485_DE_GPIO_PORT      GPIOB
#define RS485_DE_GPIO_PIN       0U
#define RS485_DE_GPIO_CLK_BIT   RCC_AHB1ENR_GPIOBEN
#define RS485_DE_SETTLE_US      5U
#define RS485_TX_GAP_US         100U

/* ============================================================================
 * 2. 电机 / 编码器参数
 * ==========================================================================*/
#define MOTOR_COUNT             4U
#define ENCODER_COUNT           4U

/* GB37-520：11 线 × 30 减速比 = 330 线（输出轴），四倍频 = 1320 计数/圈 */
#define ENCODER_CPR             1320

/* PWM：TIM3，APB1 定时器时钟 84MHz，目标 20kHz */
#define PWM_TIMER_CLK_HZ        84000000U
#define PWM_FREQ_HZ             20000U
#define PWM_PERIOD              ((PWM_TIMER_CLK_HZ / PWM_FREQ_HZ) - 1U)   /* 4199 */

#define MOTOR_DUTY_MAX          1000        /* 用户占空比：-1000 ~ +1000 */
#define MOTOR_DEADBAND          20          /* 小于该占空比视为停止 */

/* 速度计算周期 */
#define SPEED_PERIOD_MS         50U

/* ============================================================================
 * 3. 控制台
 * ==========================================================================*/
#define CONSOLE_LINE_MAX        64U

#endif /* BOARD_CONFIG_H */
