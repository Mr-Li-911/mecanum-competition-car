#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
void ble_start(void);
void ble_send(const uint8_t *data, size_t len);
bool ble_take_status_request(void);
void scanner_start(void);
void scanner_status(void);
void scanner_request(uint32_t id);
void scanner_snapshot_request(void);
void scanner_stream_set(bool enable);
