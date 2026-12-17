/** 控制台输出，只使用整型格式，不依赖 printf 浮点支持。 */
#ifndef LOG_H
#define LOG_H

#include <stdint.h>

/** 格式化打印到控制台（支持 %s/%c/%d/%u/%ld/%lu/%X 等整型格式；不支持 %f）。 */
void log_printf(const char *fmt, ...);

/** 打印原始字节。 */
void log_raw(const char *text, uint32_t len);

/** Drain queued console bytes without waiting for the UART. */
void log_poll(void);
uint32_t log_drop_count(void);
uint32_t log_queue_used(void);
uint32_t log_queue_capacity(void);

#endif /* LOG_H */
