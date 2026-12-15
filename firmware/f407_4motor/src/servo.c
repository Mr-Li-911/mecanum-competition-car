/* Open-loop servo commands. The angle and pulse values are setpoints. */
#include "servo.h"
#include "board_config.h"
#include "servo_pwm.h"
#include "config.h"

volatile int16_t g_servo_angle[SERVO_COUNT];
volatile uint16_t g_servo_pulse_us[SERVO_COUNT];

bool servo_limits_valid(const servo_limits_t *p)
{
    return p->min_us >= 500U && p->max_us <= 2500U && p->min_us < p->max_us &&
           p->center_us >= p->min_us && p->center_us <= p->max_us;
}

void servo_init(void)
{
    servo_pwm_init();
    for (unsigned i = 0; i < SERVO_COUNT; i++) {
        g_servo_angle[i] = SERVO_ANGLE_MAX / 2;
        servo_release(i);
    }
    int16_t boot = config_get()->gimbal_boot_deg;
    if (!FIELD_TEST_BOOT && boot >= 0) servo_set_angle(SERVO_GIMBAL, boot);
}

void servo_release(uint8_t idx)
{
    if (idx >= SERVO_COUNT) return;
    servo_pwm_write(idx, 0);
    g_servo_pulse_us[idx] = 0;
}

void servo_set_angle(uint8_t idx, int16_t angle)
{
    if (idx >= SERVO_COUNT) return;
    if (angle < 0) angle = 0;
    if (angle > SERVO_ANGLE_MAX) angle = SERVO_ANGLE_MAX;
    const servo_limits_t *p = &config_get()->servo[idx];
    uint32_t span = p->max_us - p->min_us;
    uint16_t pulse = p->min_us + (span * angle + SERVO_ANGLE_MAX/2) / SERVO_ANGLE_MAX;
    servo_pwm_write(idx, pulse);
    g_servo_pulse_us[idx] = pulse;
    g_servo_angle[idx] = angle;
}

void servo_set_pulse_us(uint8_t idx, uint16_t pulse)
{
    if (idx >= SERVO_COUNT) return;
    const servo_limits_t *p = &config_get()->servo[idx];
    if (pulse < p->min_us) pulse = p->min_us;
    if (pulse > p->max_us) pulse = p->max_us;
    uint32_t span = p->max_us - p->min_us;
    servo_pwm_write(idx, pulse);
    g_servo_pulse_us[idx] = pulse;
    g_servo_angle[idx] = ((pulse - p->min_us) * SERVO_ANGLE_MAX + span/2) / span;
}

bool servo_configure(uint8_t idx, uint16_t min_us, uint16_t max_us, uint16_t center_us)
{
    servo_limits_t limits = {min_us, max_us, center_us};
    if (idx >= SERVO_COUNT || !servo_limits_valid(&limits)) return false;
    config_get()->servo[idx] = limits;
    if (!servo_is_released(idx)) servo_set_angle(idx, g_servo_angle[idx]);
    return true;
}

void servo_center(uint8_t idx)
{
    if (idx < SERVO_COUNT) servo_set_pulse_us(idx, config_get()->servo[idx].center_us);
}

int16_t servo_get_angle(uint8_t idx)
{
    return idx < SERVO_COUNT ? g_servo_angle[idx] : 0;
}

uint16_t servo_get_pulse_us(uint8_t idx)
{
    return idx < SERVO_COUNT ? g_servo_pulse_us[idx] : 0;
}

bool servo_is_released(uint8_t idx)
{
    return servo_get_pulse_us(idx) == 0;
}
