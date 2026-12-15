#ifndef K230_H
#define K230_H
#include <stdbool.h>
#include <stdint.h>
typedef enum {
    K_IDLE, K_WAIT_TRA, K_TRACK, K_WAIT_YOLO, K_WAIT_STOP, K_FAULT
} k230_state_t;
typedef struct {
    int32_t dx10, dy10; /* Camera frame, tenths of mm, right/back positive */
    uint32_t stamp, serial;
    uint8_t color;      /* 0 = YOLO */
    bool moving;
} k230_sample_t;
void k230_init(void);
void k230_poll(void);
void k230_report(void);
bool k230_request(const char *cmd);
k230_state_t k230_state(void);
/* No motion is triggered here. Returns only fresh, stationary observations. */
bool k230_latest(k230_sample_t *out);
#endif
