/* PCA9685 driver over a small bit-banged I2C1 bus on PB8/PB9.
 *
 * The project already bit-bangs the IMU on a separate GPIO pair. Keeping this
 * bus independent avoids sharing a bus lock between 100 Hz IMU sampling and
 * servo writes. PB8/PB9 are released for I2C only after the PCA9685 answers. */
#include "pca9685.h"

#include "clock.h"
#include "stm32f4xx.h"

static uint8_t pca_addr = 0x40U;
static uint8_t pin_scl = 8U;
static uint8_t pin_sda = 9U;
static bool swapped_pins;

#define REG_MODE1 0x00U
#define REG_MODE2 0x01U
#define REG_LED0_ON_L 0x06U
#define REG_PRESCALE 0xFEU

static void scl_hi(void) { GPIOB->BSRR = 1UL << pin_scl; }
static void scl_lo(void) { GPIOB->BSRR = 1UL << (pin_scl + 16U); }
static void sda_hi(void) { GPIOB->BSRR = 1UL << pin_sda; }
static void sda_lo(void) { GPIOB->BSRR = 1UL << (pin_sda + 16U); }
static unsigned sda_read(void) { return (GPIOB->IDR >> pin_sda) & 1U; }

static void bus_delay(void)
{
    /* 轻微的软件延时，把总线控制在约 100 kHz。PCA9685 虽然支持高速
     * I2C，但杜邦线和模块上拉下使用较慢时序更稳。 */
    for (volatile unsigned i = 0U; i < 600U; ++i) __asm volatile("nop");
}

static void bus_init(uint8_t scl, uint8_t sda)
{
    pin_scl = scl;
    pin_sda = sda;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;

    /* Drive the output latches high before switching to open drain so neither
     * line glitches low while the pins are reconfigured. */
    scl_hi();
    sda_hi();
    GPIOB->OTYPER |= (1UL << pin_scl) | (1UL << pin_sda);
    GPIOB->OSPEEDR = (GPIOB->OSPEEDR & ~((3UL << (pin_scl * 2U)) |
                                        (3UL << (pin_sda * 2U)))) |
                     (3UL << (pin_scl * 2U)) | (3UL << (pin_sda * 2U));
    GPIOB->PUPDR = (GPIOB->PUPDR & ~((3UL << (pin_scl * 2U)) |
                                     (3UL << (pin_sda * 2U)))) |
                   (1UL << (pin_scl * 2U)) | (1UL << (pin_sda * 2U));
    GPIOB->MODER = (GPIOB->MODER & ~((3UL << (pin_scl * 2U)) |
                                     (3UL << (pin_sda * 2U)))) |
                   (1UL << (pin_scl * 2U)) | (1UL << (pin_sda * 2U));
    bus_delay();
}

static void bus_recover(void)
{
    sda_hi();
    scl_hi();
    bus_delay();
    for (unsigned i = 0U; i < 9U; ++i) {
        scl_lo();
        bus_delay();
        scl_hi();
        bus_delay();
    }
    scl_lo();
    bus_delay();
    sda_lo();
    bus_delay();
    scl_hi();
    bus_delay();
    sda_hi();
    bus_delay();
}

static void bus_start(void)
{
    sda_hi();
    scl_hi();
    bus_delay();
    sda_lo();
    bus_delay();
    scl_lo();
    bus_delay();
}

static void bus_stop(void)
{
    sda_lo();
    bus_delay();
    scl_hi();
    bus_delay();
    sda_hi();
    bus_delay();
}

static bool write_byte(uint8_t value)
{
    for (unsigned bit = 0U; bit < 8U; ++bit) {
        if (value & 0x80U) sda_hi(); else sda_lo();
        value <<= 1;
        bus_delay();
        scl_hi();
        bus_delay();
        scl_lo();
        bus_delay();
    }
    sda_hi();
    bus_delay();
    scl_hi();
    bus_delay();
    const bool nack = sda_read() != 0U;
    scl_lo();
    bus_delay();
    return !nack;
}

static uint8_t read_byte(bool acknowledge)
{
    uint8_t value = 0U;
    sda_hi();
    for (unsigned bit = 0U; bit < 8U; ++bit) {
        bus_delay();
        scl_hi();
        bus_delay();
        value = (uint8_t)((value << 1U) | (uint8_t)sda_read());
        scl_lo();
        bus_delay();
    }
    if (acknowledge) sda_lo(); else sda_hi();
    bus_delay();
    scl_hi();
    bus_delay();
    scl_lo();
    sda_hi();
    bus_delay();
    return value;
}

static bool write_reg(uint8_t reg, uint8_t value)
{
    bus_start();
    const bool ok = write_byte((uint8_t)(pca_addr << 1U)) &&
                    write_byte(reg) && write_byte(value);
    bus_stop();
    return ok;
}

static bool read_reg(uint8_t reg, uint8_t *value)
{
    if (!value) return false;
    bus_start();
    bool ok = write_byte((uint8_t)(pca_addr << 1U)) && write_byte(reg);
    if (ok) {
        bus_start();
        ok = write_byte((uint8_t)((pca_addr << 1U) | 1U));
        if (ok) *value = read_byte(false);
    }
    bus_stop();
    return ok;
}

static bool write_channel(uint8_t channel, uint16_t off_count)
{
    if (channel >= 16U) return false;
    const uint8_t reg = (uint8_t)(REG_LED0_ON_L + channel * 4U);
    bus_start();
    bool ok = write_byte((uint8_t)(pca_addr << 1U)) && write_byte(reg);
    if (ok) ok = write_byte(0U) && write_byte(0U);
    if (ok) ok = write_byte((uint8_t)(off_count & 0xFFU)) &&
                 write_byte((uint8_t)(off_count >> 8U));
    bus_stop();
    return ok;
}

static bool configure_device(uint8_t scl, uint8_t sda, bool swapped,
                             uint8_t address)
{
    bus_init(scl, sda);
    bus_recover();
    pca_addr = address;

    /* Reading MODE1 proves that the scanned address actually ACKed. */
    uint8_t mode = 0U;
    if (!read_reg(REG_MODE1, &mode)) return false;

    /* Put the outputs to sleep while changing the 50 Hz prescaler. */
    if (!write_reg(REG_MODE1, 0x10U)) return false;
    if (!write_reg(REG_MODE2, 0x04U)) return false; /* Totem-pole outputs. */
    if (!write_reg(REG_PRESCALE, 121U)) return false;
    delay_ms(2U);
    if (!write_reg(REG_MODE1, 0x20U)) return false; /* Auto-increment, wake. */
    delay_ms(2U);

    for (uint8_t channel = 0U; channel < 16U; ++channel) {
        if (!write_channel(channel, 0x1000U)) return false;
    }
    swapped_pins = swapped;
    return true;
}

bool pca9685_init(void)
{
    swapped_pins = false;
    for (unsigned orientation = 0U; orientation < 2U; ++orientation) {
        const uint8_t scl = orientation == 0U ? 8U : 9U;
        const uint8_t sda = orientation == 0U ? 9U : 8U;
        for (uint8_t address = 0x40U; address < 0x80U; ++address) {
            if (configure_device(scl, sda, orientation != 0U, address)) return true;
        }
    }
    return false;
}

bool pca9685_uses_swapped_pins(void)
{
    return swapped_pins;
}

uint8_t pca9685_address(void)
{
    return pca_addr;
}

bool pca9685_set_pulse_us(uint8_t channel, uint16_t pulse_us)
{
    if (pulse_us == 0U) return write_channel(channel, 0x1000U);
    uint32_t counts = ((uint32_t)pulse_us * 4096U + 10000U) / 20000U;
    if (counts > 0x0FFFU) counts = 0x0FFFU;
    return write_channel(channel, (uint16_t)counts);
}
