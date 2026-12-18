#pragma once
#include "quirc.h"
#include "task_code.h"

/* VGA grayscale gives a small printed code enough pixels to decode; the USB
 * preview still downsamples to 160x120 so the host protocol is unchanged. */
enum { QR_WIDTH = 640, QR_HEIGHT = 480 };

/* Single camera worker, one grayscale QVGA frame per call. */
bool qr_decode_frame(struct quirc *decoder, const uint8_t *gray, char task[TASK_LENGTH + 1]);
