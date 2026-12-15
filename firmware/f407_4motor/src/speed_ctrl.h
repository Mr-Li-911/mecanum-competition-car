/**
 * speed_ctrl.h -- 四路电机闭环速度控制（PI）
 *
 * 每个轮子一个 PI 控制器：目标 RPM -> 占空比
 * 反馈来自编码器（已做符号校准，正数=车轮向前滚）
 *
 * 控制周期：SPEED_PERIOD_MS（50ms）
 */
#ifndef SPEED_CTRL_H
#define SPEED_CTRL_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int32_t target;      /* 目标转速（RPM，带符号） */
    int32_t actual;      /* 实测转速 */
    int32_t integral;    /* 积分项 */
    int16_t duty;        /* 输出占空比 */
} speed_ctrl_t;

/** 初始化（默认开环关闭，增益 Kp=4.0 Ki=0.15） */
void speed_ctrl_init(void);

/** 设置某轮目标转速（RPM，正=向前滚） */
void speed_ctrl_set_target(uint8_t idx, int32_t rpm);

/** 设置四轮目标转速 */
void speed_ctrl_set_all(int32_t rpm1, int32_t rpm2, int32_t rpm3, int32_t rpm4);

/** 周期调用（每 SPEED_PERIOD_MS 一次），执行 PI 并驱动电机 */
void speed_ctrl_update(uint32_t ms);

/** 开关闭环（false = 开环，按固定比例换算占空比） */
void speed_ctrl_enable(bool enable);
bool speed_ctrl_is_enabled(void);

/** Manual-survey only: give all wheels the same breakaway effort. */
void speed_ctrl_set_start_boost(bool enabled);

/** 设置增益（x100 定点：kp=400 表示 4.00） */
void speed_ctrl_set_gains(int32_t kp_x100, int32_t ki_x100);
void speed_ctrl_get_gains(int32_t *kp_x100, int32_t *ki_x100);

/** 停止（目标清零、积分清零、电机停） */
void speed_ctrl_stop_all(void);

/** 读取控制器状态 */
const speed_ctrl_t *speed_ctrl_get(uint8_t idx);

#endif /* SPEED_CTRL_H */
