#ifndef TRIAL_H
#define TRIAL_H
#include <stdint.h>
#include <stdbool.h>
bool trial_active(void);
bool trial_begin(char axis, int32_t amount);
void trial_ping(void);
void trial_tick(void);
void trial_stop(const char *reason);
void trial_report(void);
#endif
