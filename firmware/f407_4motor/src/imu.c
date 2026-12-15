/**
 * imu.c -- MPU-6050 (GY-521) 软件 I2C 驱动 + 车体竖直轴陀螺积分
 *
 * 引脚：PB10 = SCL, PB11 = SDA（开漏输出，内部上拉 + 模块 4.7k 上拉）
 * 器件地址：0x68（AD0 接地）
 * 陀螺量程 ±500°/s -> 65.5 LSB/(°/s)
 *
 * 用软件模拟 I2C：STM32F4 的硬件 I2C 外设对总线状态很敏感，
 * 主循环以约 100 Hz 整帧读取加速度和陀螺仪。
 */
#include <stddef.h>
#include "imu.h"
#include "clock.h"
#include <math.h>
#include <string.h>
#include "imu_mount.h"

/* ---------------- RCC / GPIO ---------------- */
#define RCC_BASE            0x40023800UL
#define RCC_AHB1ENR         (*(volatile uint32_t *)(RCC_BASE + 0x30U))
#define RCC_AHB1ENR_GPIOBEN (1UL << 1)

#define GPIOB_BASE          0x40020400UL
#define GPIOB_MODER         (*(volatile uint32_t *)(GPIOB_BASE + 0x00U))
#define GPIOB_OTYPER        (*(volatile uint32_t *)(GPIOB_BASE + 0x04U))
#define GPIOB_OSPEEDR       (*(volatile uint32_t *)(GPIOB_BASE + 0x08U))
#define GPIOB_PUPDR         (*(volatile uint32_t *)(GPIOB_BASE + 0x0CU))
#define GPIOB_IDR           (*(volatile uint32_t *)(GPIOB_BASE + 0x10U))
#define GPIOB_ODR           (*(volatile uint32_t *)(GPIOB_BASE + 0x14U))

#define PIN_SCL             10U
#define PIN_SDA             11U

/* ---------------- MPU6050 寄存器 ---------------- */
#define REG_SMPLRT_DIV      0x19U
#define REG_CONFIG          0x1AU
#define REG_GYRO_CONFIG     0x1BU
#define REG_ACCEL_CONFIG    0x1CU
#define REG_ACCEL_XOUT_H    0x3BU
#define REG_PWR_MGMT_1      0x6BU
#define REG_PWR_MGMT_2      0x6CU
#define REG_WHO_AM_I        0x75U

#define MPU_ADDR            0x68U
static inertial_t state;
static uint32_t last_sample;
static mounting_t mount;
static float level[3];
static bool have_level, have_mount, s_ok;
static int      s_i2c_err   = 0;
static int      s_who       = -1;

/* ---------------- 位操作 ---------------- */
static inline void scl_hi(void) { GPIOB_ODR |=  (1UL << PIN_SCL); }
static inline void scl_lo(void) { GPIOB_ODR &= ~(1UL << PIN_SCL); }
static inline void sda_hi(void) { GPIOB_ODR |=  (1UL << PIN_SDA); }
static inline void sda_lo(void) { GPIOB_ODR &= ~(1UL << PIN_SDA); }
static inline int  sda_rd(void) { return (int)((GPIOB_IDR >> PIN_SDA) & 1U); }

static void bb_delay(void)
{
    for (volatile uint32_t i = 0; i < 60U; i++) { __asm volatile ("nop"); }
}

/* ---------------- 软件 I2C ---------------- */
static void bb_init(void)
{
    RCC_AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC_AHB1ENR;

    /* PB10/PB11：通用开漏输出 */
    GPIOB_MODER &= ~((3UL << (PIN_SCL * 2)) | (3UL << (PIN_SDA * 2)));
    GPIOB_MODER |=  ((1UL << (PIN_SCL * 2)) | (1UL << (PIN_SDA * 2)));
    GPIOB_OTYPER |= ((1UL << PIN_SCL) | (1UL << PIN_SDA));   /* 开漏 */
    GPIOB_OSPEEDR |= ((3UL << (PIN_SCL * 2)) | (3UL << (PIN_SDA * 2)));
    GPIOB_PUPDR &= ~((3UL << (PIN_SCL * 2)) | (3UL << (PIN_SDA * 2)));
    GPIOB_PUPDR |=  ((1UL << (PIN_SCL * 2)) | (1UL << (PIN_SDA * 2)));  /* 上拉 */

    scl_hi();
    sda_hi();
    bb_delay();
    bb_delay();
}

/* 总线解锁：SDA 低时给 SCL 打 9 个脉冲，再产生 STOP */
void imu_i2c_recover(void)
{
    sda_hi();
    scl_hi();
    bb_delay();

    for (int i = 0; i < 9; i++) {
        scl_lo(); bb_delay();
        scl_hi(); bb_delay();
    }

    /* STOP：SCL 高时 SDA 低->高 */
    scl_lo(); bb_delay();
    sda_lo(); bb_delay();
    scl_hi(); bb_delay();
    sda_hi(); bb_delay();
}

static void bb_start(void)
{
    sda_hi();
    scl_hi();
    bb_delay();
    sda_lo();
    bb_delay();
    scl_lo();
    bb_delay();
}

static void bb_stop(void)
{
    sda_lo();
    bb_delay();
    scl_hi();
    bb_delay();
    sda_hi();
    bb_delay();
}

/* 返回 0=收到 ACK, 1=NACK */
static int bb_write(uint8_t b)
{
    for (int i = 0; i < 8; i++) {
        if (b & 0x80U) { sda_hi(); } else { sda_lo(); }
        b <<= 1;
        bb_delay();
        scl_hi();
        bb_delay();
        scl_lo();
        bb_delay();
    }
    /* 第 9 个时钟读 ACK */
    sda_hi();               /* 释放 SDA 给从机 */
    bb_delay();
    scl_hi();
    bb_delay();
    int nack = sda_rd();    /* 1 = 未应答 */
    scl_lo();
    bb_delay();
    return nack;
}

static uint8_t bb_read(int ack)
{
    uint8_t v = 0U;
    sda_hi();               /* 释放 */
    for (int i = 0; i < 8; i++) {
        bb_delay();
        scl_hi();
        bb_delay();
        v = (uint8_t)((v << 1) | (uint8_t)sda_rd());
        scl_lo();
        bb_delay();
    }
    /* 第 9 个时钟：主机发 ACK/NACK */
    if (ack) { sda_lo(); } else { sda_hi(); }
    bb_delay();
    scl_hi();
    bb_delay();
    scl_lo();
    sda_hi();
    bb_delay();
    return v;
}

static int mpu_write_reg(uint8_t reg, uint8_t val)
{
    bb_start();
    if (bb_write((uint8_t)(MPU_ADDR << 1)) != 0) { bb_stop(); s_i2c_err = 2; return 0; }
    if (bb_write(reg) != 0)                     { bb_stop(); s_i2c_err = 3; return 0; }
    if (bb_write(val) != 0)                     { bb_stop(); s_i2c_err = 4; return 0; }
    bb_stop();
    s_i2c_err = 0;
    return 1;
}

static int mpu_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (len == 0U) { return 0; }

    bb_start();
    if (bb_write((uint8_t)(MPU_ADDR << 1)) != 0) { bb_stop(); s_i2c_err = 2; return 0; }
    if (bb_write(reg) != 0)                     { bb_stop(); s_i2c_err = 3; return 0; }

    bb_start();                                  /* 重复起始 */
    if (bb_write((uint8_t)((MPU_ADDR << 1) | 1U)) != 0) { bb_stop(); s_i2c_err = 2; return 0; }

    for (uint8_t i = 0U; i < len; i++) {
        buf[i] = bb_read(i < (uint8_t)(len - 1U));
    }
    bb_stop();
    s_i2c_err = 0;
    return 1;
}

/* ---------------- 对外接口 ---------------- */
int imu_whoami(void)
{
    uint8_t w = 0U;
    s_i2c_err = 0;
    if (!mpu_read_regs(REG_WHO_AM_I, &w, 1U)) { return -1; }
    s_who = (int)w;
    return s_who;
}

int imu_i2c_last_error(void) { return s_i2c_err; }

int imu_i2c_scan(uint8_t *found, int max_n)
{
    int n = 0;
    for (uint8_t a = 0x08U; a <= 0x77U; a++) {
        bb_start();
        int nack = bb_write((uint8_t)(a << 1));
        bb_stop();
        if (nack == 0) {
            if (found != NULL && n < max_n) { found[n] = a; }
            n++;
        }
        bb_delay();
    }
    if (n > 0) { s_i2c_err = 0; }
    return n;
}

bool imu_init(void)
{
    s_ok = false;
    state.ready = false;
    imu_zero_yaw();
    s_who = -1;

    bb_init();
    imu_i2c_recover();

    int who = imu_whoami();
    if (who < 0) {
        /* 重试一次（首次上电模块可能未就绪）*/
        imu_i2c_recover();
        who = imu_whoami();
    }
    if (who != 0x68 && who != 0x70) {
        return false;
    }

    /* 复位 */
    if (!mpu_write_reg(REG_PWR_MGMT_1, 0x80U)) return false;
    delay_ms(100);

    /* 唤醒，时钟源 X 轴陀螺 PLL */
    if (!mpu_write_reg(REG_PWR_MGMT_1, 0x01U) || !mpu_write_reg(REG_PWR_MGMT_2, 0x00U) ||
        !mpu_write_reg(REG_SMPLRT_DIV, 4U) || !mpu_write_reg(REG_CONFIG, 3U) ||
        !mpu_write_reg(REG_GYRO_CONFIG, 0x08U) || !mpu_write_reg(REG_ACCEL_CONFIG, 0x08U))
        return false;

    delay_ms(100);

    /* 回读校验 */
    uint8_t gcfg[2];
    if (!mpu_read_regs(REG_GYRO_CONFIG, gcfg, 2U) ||
        (gcfg[0] & 0x18U) != 0x08U || (gcfg[1] & 0x18U) != 0x08U) {
        return false;
    }

    s_ok = true;
    return true;
}

static int16_t be16(const uint8_t *b)
{
    return (int16_t)(((uint16_t)b[0] << 8) | b[1]);
}

bool imu_sample(int16_t axes[6])
{
    uint8_t buf[14];
    if (!s_ok || !mpu_read_regs(REG_ACCEL_XOUT_H,buf,sizeof buf)) return false;
    for(int k=0;k<3;k++) {
        axes[k]=be16(buf+2*k);
        axes[k+3]=be16(buf+8+2*k);
    }
    return true;
}

void imu_set_mount(const mounting_t *m) {
    have_mount=m!=NULL;
    if(m) mount=*m;
    have_level=false;
    state.ready=false;
}
const mounting_t *imu_mount(void) { return have_mount ? &mount : NULL; }
const inertial_t *imu_data(void) { return &state; }

bool imu_setup(unsigned stage)
{
    state.ready=false;
    if(stage==0) have_mount=have_level=false;
    if(stage>2 || (stage==1&&!have_level) || (stage==2&&!have_mount)) return false;
    if(!imu_init()) return false;
    imu_samples_t samples={0};
    for(int n=0;n<IMU_CAL_SAMPLES;n++) {
        int16_t v[6];
        if(!imu_sample(v)) return false;
        imu_samples_add(&samples,v);
        delay_ms(5);
    }
    int32_t up[3],bias[3];
    if(!imu_mount_fit(&samples,up,bias)) return false;
    float mean[3], gyro[3];
    for(int i=0;i<3;i++) {
        if(samples.low[i]==samples.high[i] || samples.low[i+3]==samples.high[i+3]) return false;
        mean[i]=samples.sum[i]/(float)samples.count;
        gyro[i]=samples.sum[i+3]/(float)samples.count;
    }
    if(stage==0) {
        memcpy(level,mean,sizeof level);
        have_level=true;
        return true;
    }
    if(stage==1) {
        have_mount=inertial_mount(&mount,level,mean);
        if(have_mount) have_level=false;
        return have_mount;
    }
    last_sample=millis();
    return inertial_level(&state,&mount,mean,gyro);
}

void imu_poll(bool neutral) {
    if(!state.ready) return;
    uint32_t now=millis(), dt=now-last_sample;
    if(dt<10) return;
    int16_t v[6];
    last_sample=now;
    if(!imu_sample(v) || !inertial_step(&state,v,dt,neutral)) state.ready=false;
}

int32_t imu_yaw_cd(void) { return (int32_t)lroundf(state.yaw*100); }
int32_t imu_yaw_d10(void) { return imu_yaw_cd()/10; }
int32_t imu_rate_d10(void) { return (int32_t)lroundf(state.rate*10); }
bool imu_ok(void) { return s_ok && state.ready && millis()-last_sample<=35; }
void imu_zero_yaw(void) { state.yaw=0; }
void imu_reset_pose(void) { inertial_zero(&state); }
void imu_begin_leg(void) { inertial_begin(&state); }

bool imu_read_accel(int16_t *ax, int16_t *ay, int16_t *az)
{
    if (!s_ok) { return false; }
    uint8_t buf[6];
    if (!mpu_read_regs(REG_ACCEL_XOUT_H, buf, 6U)) { return false; }
    if (ax != NULL) { *ax = (int16_t)((uint16_t)(buf[0] << 8) | buf[1]); }
    if (ay != NULL) { *ay = (int16_t)((uint16_t)(buf[2] << 8) | buf[3]); }
    if (az != NULL) { *az = (int16_t)((uint16_t)(buf[4] << 8) | buf[5]); }
    return true;
}

int16_t imu_temperature_c100(void)
{
    if (!s_ok) { return 0; }
    uint8_t buf[2];
    if (!mpu_read_regs(0x41U, buf, 2U)) { return 0; }
    int16_t raw = (int16_t)((uint16_t)(buf[0] << 8) | buf[1]);
    return (int16_t)(((int32_t)raw * 100) / 340 + 3653);
}
