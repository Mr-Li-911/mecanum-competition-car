#include "log.h"
#include "uart.h"
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

static bool tx_ready = true;
static char output[4096];
static size_t output_len;

bool uart_try_write_byte(uart_id_t id, uint8_t byte)
{
    (void)id;
    if (!tx_ready || output_len >= sizeof(output)) { return false; }
    output[output_len++] = (char)byte;
    return true;
}

int main(void)
{
    const char first[] = "async-log";
    tx_ready = false;
    log_raw(first, sizeof(first) - 1U);
    assert(output_len == 0U);
    assert(log_queue_used() == sizeof(first) - 1U);
    tx_ready = true;
    log_poll();
    assert(output_len == sizeof(first) - 1U);
    assert(!memcmp(output, first, sizeof(first) - 1U));
    assert(log_queue_used() == 0U);

    char burst[150];
    memset(burst, 'Z', sizeof(burst));
    tx_ready = false;
    log_raw(burst, sizeof(burst));
    tx_ready = true;
    log_poll();
    assert(output_len == sizeof(first) - 1U + 64U);
    while (log_queue_used()) { log_poll(); }
    assert(log_queue_used() == 0U);

    char oversized[3000];
    memset(oversized, 'X', sizeof(oversized));
    uint32_t before = log_drop_count();
    log_raw(oversized, sizeof(oversized));
    assert(log_drop_count() >= before + sizeof(oversized));
    puts("PASS: nonblocking log queue, deferred TX and bounded drop accounting");
    return 0;
}
