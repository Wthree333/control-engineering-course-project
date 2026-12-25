#pragma once

#include <stdint.h>

#include "config/em_config.hpp"

/* 初始化：按逐轴标定值预置复位脉宽，再使能 5V 并启动四路 PWM */
void servo_init(void);

/* 同上，但不写任何角度（标定用，避免一上电就把舵机打到电位器端点） */
void servo_init_no_home(void);

/* 立即停止四路 PWM 并关闭舵机 5V，所有舵机断电 */
void servo_stop_all(void);

/* 只启动一个舵机通道并直接输出 initial_us，其余通道无 PWM */
void servo_init_single(JointId id, uint32_t initial_us);

/* 直接写角度（舵机角，0-180），不做限速，调试用 */
void servo_write_deg(JointId id, float deg);

/* 按当前轴的实测标定映射、限位和安全窗计算最终脉宽（us） */
uint32_t servo_calibrated_pulse_us(JointId id, float deg);

/*
 * 把内部记账的「当前角」和「目标角」同时对齐到 deg，并立即下发。
 *
 * 用在「定时器已经在输出某个脉宽，但软件里 angle 还停在别处」的场景：
 * 不调用它，servo_task 会从旧角度开始插补，第一帧就把舵机拽到旧位置。
 * 典型例子是标定模式：PWM 起振时 CCR 就是 1500（90°），但 s_ch[] 里
 * 记的是装配原点（B=0、C=180），不对齐就会上电瞬间顶死挡块。
 */
void servo_sync_angle(JointId id, float deg);

/*
 * 输出安全窗开关，默认开。
 * 开：实际脉宽夹在各轴的 SERVO_GUARD_x_US 以内，不顶机械挡块。
 * 关：真的下发 500/2500。标定和压舵盘时用。
 */
void servo_set_output_guard(bool on);

/* 设置目标角度，由 servo_task 按设定速度逼近 */
void servo_set_target(JointId id, float deg);
void servo_set_speed(JointId id, float deg_per_s);
float servo_get_angle(JointId id);
float servo_get_target(JointId id);
bool servo_in_position(JointId id);

/* 四轴一起设目标，越界返回 false 且不下发 */
bool servo_set_targets(float a, float b, float c, float g);

/* 全部回装配原点 */
void servo_home(void);

/* 周期任务，建议在主循环里每 5ms 调一次（或丢进 5ms 定时器中断） */
void servo_task(void);
