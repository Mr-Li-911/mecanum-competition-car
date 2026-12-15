/**
 * log.h -- 调试控制台日志（全部走 CONSOLE_UART）
 *
 * 只使用整型格式，不依赖 printf 浮点支持（无需 -u _printf_float）。
 * 所有协议收发日志都带十六进制原文，便于对照协议笔记逐字节核对。
 */
#ifndef LOG_H
#define LOG_H

#include <stdint.h>

/** 格式化打印到控制台（支持 %s/%c/%d/%u/%ld/%lu/%X 等整型格式；不支持 %f）。 */
void log_printf(const char *fmt, ...);

/** 打印原始字符串（不格式化）。 */
void log_raw(const char *text, uint32_t len);

/** 打印 "<tag> 01 F3 AB 01 00 6B" 形式的一行十六进制日志（自动加换行）。 */
void log_hex(const char *tag, const uint8_t *data, uint16_t len);

#endif /* LOG_H */
