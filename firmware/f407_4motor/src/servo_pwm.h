#ifndef SERVO_PWM_H
#define SERVO_PWM_H
#include "servo.h"
void servo_pwm_init(void);
void servo_pwm_write(uint8_t idx, uint16_t pulse_us);
#endif
