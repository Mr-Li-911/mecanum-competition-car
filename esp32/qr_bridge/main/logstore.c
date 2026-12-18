#include "logstore.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

/* 0x300000 sits above the 1.5 MB factory partition (ends at 0x187000) and is
 * not referenced by the partition table, so the application image can never
 * reach it. One megabyte holds roughly 40k log lines. */
#define LOG_BASE   0x300000U
#define LOG_SIZE   0x100000U
#define SECTOR     4096U
#define MAGIC      0x474F4C52U /* "RLOG" */
#define MAX_TEXT   200U

static uint32_t offset;
static int32_t sector = -1;
static bool ready;
static SemaphoreHandle_t lock;

static uint16_t crc16(const uint8_t *p, size_t n)
{
    uint16_t crc = 0xFFFFU;
    while (n--) {
        crc ^= (uint16_t)(*p++) << 8;
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static bool sector_is_blank(uint32_t at)
{
    uint32_t word = 0;
    if (esp_flash_read(esp_flash_default_chip, &word, LOG_BASE + at, sizeof word) != ESP_OK) {
        return false;
    }
    return word == 0xFFFFFFFFU;
}

void logstore_init(void)
{
    if (!lock) {
        lock = xSemaphoreCreateMutex();
    }
    offset = 0;
    sector = -1;
    ready = false;

    /* Resume after the last used sector. A blank first word means the sector
     * has never been written; a fully used region wraps to the oldest data. */
    for (uint32_t at = 0; at < LOG_SIZE; at += SECTOR) {
        if (sector_is_blank(at)) {
            offset = at;
            ready = true;
            break;
        }
    }
    if (!ready) {
        offset = 0;
        ready = true;
    }
}

static void ensure_sector(void)
{
    const int32_t want = (int32_t)(offset / SECTOR);
    if (want != sector) {
        esp_flash_erase_region(esp_flash_default_chip, LOG_BASE + (uint32_t)want * SECTOR, SECTOR);
        sector = want;
    }
}

void logstore_write(const char *text, size_t len)
{
    if (!ready || text == NULL || len == 0U || !lock) {
        return;
    }
    if (len > MAX_TEXT) {
        len = MAX_TEXT;
    }
    const size_t padded = (len + 3U) & ~(size_t)3U;
    const size_t total = 8U + padded;
    if (offset + total > LOG_SIZE) {
        offset = 0;
        sector = -1;
    }

    uint8_t record[8U + MAX_TEXT + 4U];
    const uint32_t magic = MAGIC;
    const uint16_t length = (uint16_t)len;
    const uint16_t crc = crc16((const uint8_t *)text, len);
    memcpy(record, &magic, sizeof magic);
    memcpy(record + 4, &length, sizeof length);
    memcpy(record + 6, &crc, sizeof crc);
    memcpy(record + 8, text, len);
    if (padded > len) {
        memset(record + 8 + len, 0, padded - len);
    }

    if (xSemaphoreTake(lock, pdMS_TO_TICKS(50)) != pdTRUE) {
        return;
    }
    ensure_sector();
    if (esp_flash_write(esp_flash_default_chip, record, LOG_BASE + offset, total) == ESP_OK) {
        offset += (uint32_t)total;
    }
    xSemaphoreGive(lock);
}

void logstore_printf(const char *format, ...)
{
    char line[256];
    va_list args;
    va_start(args, format);
    const int n = vsnprintf(line, sizeof line, format, args);
    va_end(args);
    if (n > 0) {
        logstore_write(line, (size_t)(n < (int)sizeof line ? n : (int)sizeof line - 1));
    }
}
