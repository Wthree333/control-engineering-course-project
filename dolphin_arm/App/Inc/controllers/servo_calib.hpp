#pragma once

#include "drivers/servo.hpp"

/*
 * 舵机行程标定：只发三个脉宽，每个停够时间让你用量角器读数。
 *
 *   逻辑角 0   -> 500us   (电位器一端)
 *   逻辑角 90  -> 1500us  (中点)
 *   逻辑角 180 -> 2500us  (另一端)
 *
 * 时序（到位后开始计停留时间）：
 *   1500us  停 3s   确认上电正常
 *    500us  停 10s  <- 量第一个角 / 量滑臂电压
 *   1500us  停 3s   路过，不用量
 *   2500us  停 10s  <- 量第二个角 / 量滑臂电压
 *   1500us  停住，结束
 *
 * 串口（USART10，115200 8N1）每秒打一行：
 *   CAL,<关节>,<阶段>,<脉宽>,<状态>,<剩余秒>
 *   CAL,A,LOW,500us,RDY,7s
 * 状态 RDY 表示插补已到位、可以读数，MOV 表示还在走。
 * RDY 不代表舵机没顶住挡块——顶住时它不动，PWM 照样是 500us。
 *
 * 量出两端的物理角，相减就是这只舵机的真实行程：
 *   ≈180° -> 标准 MG996R
 *   ≈270° -> 270° 版本，em_config.hpp 的角度映射要改
 *
 * 安全：空载做，别装连杆。某一端若听到持续嗡嗡声/齿轮顶死，
 *       立刻断电——那是电位器到头的堵转，5V 那路只有 2A。
 *
 * 用法（arm_task.cpp）：
 *   servo_init_no_home();            // 注意：不要用 servo_init，它会打端点
 *   servo_calib_init(JOINT_A, 60.0f);
 *   ...
 *   while (1) { servo_task(); servo_calib_task(); }   // 两个都要调
 */

void servo_calib_init(JointId joint, float speed_dps);
void servo_calib_task(void);
bool servo_calib_done(void);
