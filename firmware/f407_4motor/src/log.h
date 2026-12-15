/** 控制台输出，只使用整型格式，不依赖 printf 浮点支持。 */
#ifndef LOG_H
#define LOG_H

#include <stdint.h>

/** 格式化打印到控制台（支持 %s/%c/%d/%u/%ld/%lu/%X 等整型格式；不支持 %f）。 */
void log_printf(const char *fmt, ...);

/** 打印原始字节。 */
void log_raw(const char *text, uint32_t len);

#endif /* LOG_H */
