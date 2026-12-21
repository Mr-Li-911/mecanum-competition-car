#ifndef COMPETITION_H
#define COMPETITION_H
#include "task_code.h"

typedef enum { PICK_RAW, PLACE_PROCESS, PICK_PROCESS, PLACE_STORE } operation_t;
typedef struct {
    operation_t op;
    uint8_t batch, tray, color, slot; /* one-based. slot=0 for raw disk */
    bool stack;
    const char *vision;
} action_t;
#define ACTION_COUNT 24U
/* Logical plan only. No actuator can be started by a serial reply. */
bool competition_action(const task_code_t *task, unsigned index, action_t *action);
bool competition_scan(void);
bool competition_scan_pending(void);
void competition_cancel(void);
void competition_receive(const char *line);
void competition_report(void);
void competition_preview(void);
bool competition_get_task(task_code_t *out);
#endif
