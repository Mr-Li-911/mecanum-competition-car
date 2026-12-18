#pragma once
#include "quirc.h"
#include "task_code.h"

enum { QR_WIDTH = 320, QR_HEIGHT = 240 };

/* Single camera worker, one grayscale QVGA frame per call. */
bool qr_decode_frame(struct quirc *decoder, const uint8_t *gray, char task[TASK_LENGTH + 1]);
