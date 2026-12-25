#pragma once

#include "drivers/servo.hpp"

/*
 * 装配原点设置（装舵盘前跑一次）
 *
 * 用途：把四个舵机各自打到一个已知角度，然后在这个姿态下把舵盘压上去。
 * 舵机没有位置记忆，断电图省后角度就丢了，所以每次重装舵盘都要重跑一遍。
 *
 * 原点值来自教程文档：
 *   舵机 A = 90°    舵机 B = 0°
 *   舵机 C = 180°   舵机 G = 0°
 * （定义在 em_config.hpp 的 ORIGIN_A/B/C/G）
 *
 * 时序：
 *   0 ~ 2s     静置，确认上电正常
 *   2s 起      四路目标依次下发，每只间隔 150ms（错开启动电流峰值）
 *   全部到位    保持不动，进入 DONE，之后一直停在这个姿态
 *
 * 四只舵机同时到位，可以在空载状态下一次把四个舵盘都装好。
 *
 * 安全：
 *   - 必须空载（舵机不接任何连杆），否则会顶着机械臂结构
 *   - 四只空载稳态合计约 1A，5V 那路 2A 够用；错开启动是为了避开峰值
 *   - 若某个关节到位时持续嗡嗡响/发烫，立刻断电——那是撞机械限位了
 *
 * 用法（arm_task.cpp）：
 *   servo_init();
 *   servo_home_init(30.0f);        // 30°/s 慢速移动
 *   ...
 *   while (1) { servo_task(); servo_home_task(); }
 */

void servo_home_init(float speed_dps);
void servo_home_task(void);

/* 四个关节都到位了返回 true */
bool servo_home_done(void);

/* 当前正在移动第几个关节（0~3，对应 JointId），用于调试观察 */
JointId servo_home_current(void);
