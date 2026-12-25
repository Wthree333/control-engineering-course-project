#pragma once

#include "drivers/servo.hpp"

/*
 * 四轴依次自检
 *
 * 上电静置 3 秒后，按 A -> B -> C -> G 的顺序依次测试每个关节：
 *   复位到原点 -> 扫行程（每 15° 停一下）-> 回原点 -> 换下一个
 * 四个都测完就停住，不再动作。
 *
 * 行程由 em_config 的关节限位自动算，两端各留余量避开机械限位。
 * 一次只动一个关节，另外三个留在原点（5V 那路只有 2A，四只同时启动
 * 的电流峰值会叠加超限）。
 *
 * 用法（arm_task.cpp）：
 *   servo_init();
 *   servo_selftest_init(30.0f);
 *   ...
 *   while (1) { servo_task(); servo_selftest_task(); }
 *
 * 预期时长约 45 秒（A 17s / B 11s / C 7s / G 8s，30°/s）。
 */
void servo_selftest_init(float speed_dps);
/* Mode 10 从原点开始往返一次。测 B 时 C 先让位，B 回原点后 C 再复位。 */
void servo_selftest_start_axis(JointId joint, float speed_dps);
void servo_selftest_task(void);

/* 本次测试全部完成后返回 true */
bool servo_selftest_done(void);

/* 当前测到第几个（0=A, 1=B, 2=C, 3=G），调试观察用 */
uint8_t servo_selftest_step(void);
