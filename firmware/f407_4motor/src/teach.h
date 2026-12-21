#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "inertial.h"
void teach_init(void);
void teach_mark_restored(void);
bool teach_active(void);
void teach_stop(const char *reason);
void teach_command(const char *cmd);
void teach_poll(void);
