#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

void ble_start(void);
void ble_send(const uint8_t *data, size_t len);
void scanner_start(void);
void scanner_request(uint32_t ticket);
