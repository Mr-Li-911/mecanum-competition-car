/**
 * motor.h -- 4 路直流电机（AT8236）PWM + 方向控制
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include <stdbool.h>

/** 初始化 4 路 PWM（TIM3 CH1-4）和 4 个方向脚。上电默认全停止。 */
void motor_init(void);

/**
 * 设置某个电机的输出。
 * @param idx  0..3（对应电机 1..4）
 * @param duty -1000..+1000，正=正转，负=反转，零输出与低于死区时短接制动
 */
void motor_set_duty(uint8_t idx, int16_t duty);

/** 读取当前设定值（-1000..1000） */
int16_t motor_get_duty(uint8_t idx);

/** 全部停止并短接抱死（IN1=IN2=高） */
void motor_stop_all(void);

/** 全部刹车（两输入皆高） */
void motor_brake_all(void);

/** 单路刹车（两输入皆高），占空比记录清零 */
void motor_brake(uint8_t idx);

/** 方向反转设置（接线红白对调后可用软件纠正） */
void motor_set_reversed(uint8_t idx, bool reversed);
bool motor_get_reversed(uint8_t idx);

#endif /* MOTOR_H */
