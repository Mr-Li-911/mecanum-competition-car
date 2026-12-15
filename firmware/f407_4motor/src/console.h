/**
 * console.h -- 调试控制台（USART1 PA9/PA10，115200）
 */
#ifndef CONSOLE_H
#define CONSOLE_H

void console_init(void);
void console_poll(void);
void console_print_help(void);

#endif /* CONSOLE_H */
