/**
 * config.c -- 参数掉电保存（Flash 扇区 11）
 *
 * STM32F407 Flash 操作：
 *   解锁 -> 擦除扇区 -> 按 16 位半字编程 -> 上锁
 */
#include <string.h>
#include <stddef.h>

#include "board_config.h"
#include "config.h"
#include "clock.h"

#define CFG_FLASH_ADDR   0x080E0000UL      /* 扇区 11 起始 */
#define CFG_SECTOR_NUM   11U
#define CFG_FLASH_SIZE   0x20000UL         /* 128KB */

/* Flash 寄存器位定义（避免依赖 HAL）*/
#define FLASH_KEY1       0x45670123UL
#define FLASH_KEY2       0xCDEF89ABUL

#define FLASH_ERR_BITS   (FLASH_SR_OPERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | \
                          FLASH_SR_PGPERR | FLASH_SR_PGSERR)

static cfg_t s_cfg;

/* ------------------------------------------------------------------ 工具 */
static uint32_t calc_crc(const void *c, size_t n)
{
    const uint8_t *p = (const uint8_t *)c;

    uint32_t sum = 0U;
    for (size_t i = 0; i < n; i++) {
        sum = (sum * 131U) + p[i];
    }
    return sum;
}

static bool flash_unlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) == 0U) {
        return true;
    }
    FLASH->KEYR = FLASH_KEY1;
    FLASH->KEYR = FLASH_KEY2;
    return ((FLASH->CR & FLASH_CR_LOCK) == 0U);
}

static void flash_lock(void)
{
    FLASH->CR |= FLASH_CR_LOCK;
    /* The journal search reads the next free slot before programming it.
     * Discard cached erased words before verifying the new contents. */
    if (FLASH->ACR & FLASH_ACR_DCEN) {
        FLASH->ACR &= ~FLASH_ACR_DCEN;
        FLASH->ACR |= FLASH_ACR_DCRST;
        FLASH->ACR &= ~FLASH_ACR_DCRST;
        FLASH->ACR |= FLASH_ACR_DCEN;
    }
}

static bool flash_wait(void)
{
    uint32_t t0 = millis();
    while ((FLASH->SR & FLASH_SR_BSY) != 0U) {
        if ((millis() - t0) > 2000U) {
            return false;
        }
    }
    return ((FLASH->SR & FLASH_ERR_BITS) == 0U);
}

static bool flash_erase_sector(uint32_t sector)
{
    if (!flash_wait()) {
        return false;
    }
    FLASH->CR &= ~(FLASH_CR_SNB | FLASH_CR_PSIZE);
    FLASH->CR |= FLASH_CR_SER | ((sector << 3) & FLASH_CR_SNB);
    FLASH->CR |= FLASH_CR_STRT;

    bool ok = flash_wait();
    FLASH->CR &= ~FLASH_CR_SER;
    return ok;
}

static bool flash_program(uint32_t addr, const void *data, uint32_t len)
{
    const uint16_t *src = (const uint16_t *)data;
    uint32_t halfwords = (len + 1U) / 2U;

    FLASH->CR &= ~FLASH_CR_PSIZE;
    FLASH->CR |= FLASH_CR_PG | FLASH_CR_PSIZE_0;

    for (uint32_t i = 0U; i < halfwords; i++) {
        *(volatile uint16_t *)(addr + i * 2U) = src[i];
        if (!flash_wait()) {
            FLASH->CR &= ~FLASH_CR_PG;
            return false;
        }
    }
    FLASH->CR &= ~FLASH_CR_PG;
    return true;
}

/* Append only in unused sector 11 space. A motion gets a pending record
 * before enable, then a new checkpoint after settling. Never fall back to
 * an older position if the last write was interrupted. */
typedef struct {
    uint32_t tag;
    lift_checkpoint_t point;
    uint32_t crc;
} lift_record_t;
#define LIFT_TAG 0x3154464cU
#define LIFT_BASE (CFG_FLASH_ADDR + 1024U)
#define LIFT_SLOTS ((CFG_FLASH_SIZE - 1024U) / sizeof(lift_record_t))
_Static_assert(sizeof(cfg_t) <= 1024U, "config overlaps lift records");
static const lift_record_t *const lift_records = (const lift_record_t *)LIFT_BASE;

static unsigned lift_used(void)
{
    unsigned low = 0, high = LIFT_SLOTS;
    while (low < high) {
        unsigned mid = low + (high - low) / 2;
        if (lift_records[mid].tag == UINT32_MAX) high = mid;
        else low = mid + 1;
    }
    return low;
}

bool config_lift_read(lift_checkpoint_t *out)
{
    unsigned used = lift_used();
    if (!used) return false;
    const lift_record_t *last = &lift_records[used - 1];
    if (last->tag != LIFT_TAG ||
        last->crc != calc_crc(last, offsetof(lift_record_t, crc))) return false;
    *out = last->point;
    return true;
}

bool config_lift_write(const lift_checkpoint_t *point)
{
    unsigned used = lift_used();
    /* A pending marker always reserves space for the final checkpoint. */
    if (used + (point ? 1U : 2U) > LIFT_SLOTS || !flash_unlock()) return false;
    lift_record_t record = {0};
    if (point) {
        record.tag = LIFT_TAG;
        record.point = *point;
    }
    record.crc = calc_crc(&record, offsetof(lift_record_t, crc));
    __disable_irq();
    bool ok = flash_program(LIFT_BASE + used * sizeof(record), &record, sizeof(record));
    __enable_irq();
    flash_lock();
    return ok && !memcmp(&lift_records[used], &record, sizeof(record));
}

/* ------------------------------------------------------------------ 接口 */
cfg_t *config_get(void)
{
    return &s_cfg;
}

static void extension_defaults(void)
{
    s_cfg.ext_version = 1;
    s_cfg.profile = (profile_config_t)PROFILE_DEFAULT;
    s_cfg.wheel_kp100 = 400;
    s_cfg.wheel_ki100 = 50;
    memset(s_cfg.up_q14, 0, sizeof(s_cfg.up_q14));
    memset(s_cfg.gyro_bias, 0, sizeof(s_cfg.gyro_bias));
    memset(&s_cfg.imu_cal, 0, sizeof(s_cfg.imu_cal));
    s_cfg.step_limit_ma = 0;
}

_Static_assert(offsetof(cfg_t, ext_version) == 280, "legacy Flash layout");

_Static_assert(offsetof(cfg_t, servo) == 344, "v1.1 Flash layout");
_Static_assert(sizeof(cfg_imu_t) == 48, "IMU calibration size");
_Static_assert(offsetof(cfg_t, imu_cal) == offsetof(cfg_t, servo_crc) + sizeof(uint32_t),
               "IMU calibration must append to the existing Flash prefix");

static void servo_defaults(void)
{
    for (unsigned i = 0; i < SERVO_COUNT; i++)
        s_cfg.servo[i] = (servo_limits_t)SERVO_DEFAULT_LIMITS;
    s_cfg.gimbal_boot_deg = 0;
}

static bool servo_config_valid(const cfg_t *src)
{
    if (src->servo_crc != calc_crc(src, offsetof(cfg_t, servo_crc)) ||
        src->gimbal_boot_deg < SERVO_BOOT_RELEASE || src->gimbal_boot_deg > SERVO_ANGLE_MAX)
        return false;
    for (unsigned i = 0; i < SERVO_COUNT; i++)
        if (!servo_limits_valid(&src->servo[i])) return false;
    return true;
}

void config_reset_default(void)
{
    memset(&s_cfg, 0, sizeof(s_cfg));
    s_cfg.magic = CFG_MAGIC;
    extension_defaults();
    servo_defaults();
    s_cfg.kx = 48;
    s_cfg.ky = 47;
    s_cfg.kw = 14;
    s_cfg.auto_run = 0U;
    s_cfg.loop_run = 0U;
    s_cfg.path_len = 0U;
    s_cfg.crc = calc_crc(&s_cfg, offsetof(cfg_t, crc));
}

bool config_load(void)
{
    const cfg_t *src = (const cfg_t *)CFG_FLASH_ADDR;

    if (src->magic != CFG_MAGIC ||
        src->crc != calc_crc(src, offsetof(cfg_t, crc)) ||
        src->path_len > CFG_MAX_POINTS ||
        src->kx <= 0 || src->ky <= 0 || src->kw <= 0) {
        config_reset_default();
        return false;
    }

    memcpy(&s_cfg, src, sizeof(cfg_t));
    if (src->ext_version != 1 || src->ext_crc != calc_crc(src, offsetof(cfg_t, ext_crc)) ||
        !profile_valid(&src->profile)) extension_defaults();
    if (!servo_config_valid(src)) servo_defaults();
    if (src->imu_cal.magic != CFG_IMU_MAGIC ||
        src->imu_cal.crc != calc_crc(&src->imu_cal, offsetof(cfg_imu_t, crc)))
        memset(&s_cfg.imu_cal, 0, sizeof(s_cfg.imu_cal));
    return true;
}

bool config_save(void)
{
    s_cfg.magic = CFG_MAGIC;
    s_cfg.crc = calc_crc(&s_cfg, offsetof(cfg_t, crc));

    s_cfg.ext_crc = calc_crc(&s_cfg, offsetof(cfg_t, ext_crc));

    s_cfg.servo_crc = calc_crc(&s_cfg, offsetof(cfg_t, servo_crc));
    s_cfg.imu_cal.crc = calc_crc(&s_cfg.imu_cal, offsetof(cfg_imu_t, crc));

    /* 内容没变就不写，省 Flash 寿命 */
    const cfg_t *cur = (const cfg_t *)CFG_FLASH_ADDR;
    if (lift_used() + 2U <= LIFT_SLOTS && cur->magic == CFG_MAGIC &&
        memcmp(cur, &s_cfg, sizeof(cfg_t)) == 0) {
        return true;
    }

    lift_checkpoint_t checkpoint;
    bool had_lift = lift_used() != 0U;
    bool restore_lift = config_lift_read(&checkpoint);
    bool ok = false;
    if (!flash_unlock()) {
        return false;
    }
    __disable_irq();
    if (flash_erase_sector(CFG_SECTOR_NUM)) {
        ok = flash_program(CFG_FLASH_ADDR, &s_cfg, sizeof(cfg_t));
    }
    __enable_irq();
    flash_lock();
    return ok && !memcmp(cur, &s_cfg, sizeof(s_cfg)) &&
           (restore_lift ? config_lift_write(&checkpoint) :
            (!had_lift || config_lift_write(NULL)));
}
