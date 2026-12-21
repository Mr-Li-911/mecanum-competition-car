#pragma once
#include <stdbool.h>

void led_init(void);
void panel_init(void);
void ring_poll(bool on);
void led_poll(bool ready, bool fault);
