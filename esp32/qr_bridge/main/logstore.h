#pragma once

#include <stddef.h>

/* Append-only text log in the unused tail of the 4 MB flash.
 * Layout: 4-byte magic, u16 length, u16 CRC16-CCITT, payload padded to 4 bytes. */
void logstore_init(void);
void logstore_write(const char *text, size_t len);
void logstore_printf(const char *format, ...);
