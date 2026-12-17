#ifndef STEPPER_H
#define STEPPER_H
#include <stdbool.h>
#include <stdint.h>
void stepper_init(void);
void stepper_poll(void);
bool stepper_ready(void);
bool stepper_move(int32_t pulses, uint16_t rpm);
bool stepper_mark_height(int32_t hundredths_mm);
bool stepper_prepare_camera(void);
bool stepper_camera_ready(void);
void stepper_stop(void);
void stepper_reset(void);
bool stepper_busy(void);
void stepper_report(void);
bool stepper_info(void);
#endif
