#pragma once

#include "drivers/servo.hpp"

/*
 * 空载全行程扫描（诊断用）
 *
 * 目的：把舵机从机械臂上拆下来，单独跑一遍 0°~180° 全行程，
 *       判断「舵机到不了某个角度」到底是舵机自己的问题，还是机械结构挡住。
 *
 * 判读：
 *   - 输出轴平滑走完 0~180，两端不响不烫  -> 舵机没问题，问题在机械结构
 *   - 走到某个角度就不动了，PWM 还在继续   -> 舵机电位器行程不够，或内部有问题
 *   - 两端持续嗡嗡响/发烫                  -> 该舵机到不了 500/2500us
 *
 * 重要：本模式会临时关掉输出安全窗（SERVO_GUARD_*），
 *       让舵机真的走到 500us 和 2500us，否则测不到真实边界。
 *       所以必须空载，且每次只接一只舵机的电源。
 *
 * 时序（每个轴，默认 2 个来回）：
 *   0° -> 180°   20°/s，约 9 秒
 *   停 1.5 秒     观察：还在动吗？有嗡嗡声吗？
 *   180° -> 0°   20°/s，约 9 秒
 *   停 1.5 秒
 *   重复 SWEEP_CYCLES 次后换下一个轴
 *
 * 四个轴按 A -> B -> C -> G 依次测，全程约 2.5 分钟。
 */

/* 到两端后停多久（毫秒）。够观察，又不至于长时间堵转发热 */
constexpr auto SWEEP_END_PAUSE_MS = 1500U;

/* 每个轴来回几次 */
constexpr auto SWEEP_CYCLES = 2U;

/* 换下一个轴之前停多久 */
constexpr auto SWEEP_GAP_MS = 1000U;

void servo_sweep_init(void);
void servo_sweep_task(void);

/* 四个轴都扫完了返回 true */
bool servo_sweep_done(void);

/* 当前扫到第几个轴（0=A, 1=B, 2=C, 3=G），调试观察用 */
uint8_t servo_sweep_step(void);
