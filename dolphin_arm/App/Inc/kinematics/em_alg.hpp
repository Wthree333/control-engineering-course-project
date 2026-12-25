#pragma once

/*
 * 海豚机械臂运动学
 *
 * 角度定义（与教程文档一致）：
 *   ∠As / ∠Bs / ∠Cs 是舵机角，直接写进 PWM 的量
 *   ∠A = ∠As / (72/28)        底座转角，0~70
 *   ∠B = ∠Bs                  大臂，0~80
 *   ∠C = ∠Bs + ∠Cs - 96.5     大小臂夹角
 *
 * 坐标系：原点在 A 轴旋转中心与底座底面的交点，Y 向上，Z 指向操作者右手侧，
 *         X 为臂展方向（正常抓取时 X 为负）。
 * 单位：毫米。
 */

struct ArmVec3
{
  float x;
  float y;
  float z;
};

/* 正解：舵机角 -> 末端坐标 */
bool alg_forward(float as, float bs, float cs, ArmVec3 *out);

/* 逆解：末端坐标 -> 舵机角。超出工作空间或超限位返回 false */
bool alg_inverse(float x, float y, float z, float *as, float *bs, float *cs);

/* 关节角合法性（含 C 轴随 B 变化的限位） */
bool alg_check_angles(float as, float bs, float cs);

/* 坐标是否可达（先逆解再查限位） */
bool alg_check_reachable(float x, float y, float z);

/* 夹爪开口宽度 mm <-> 夹爪舵机角 */
float alg_gripper_open_mm(float gs);
float alg_gripper_servo_deg(float open_mm);

/* 关节角换算 */
float alg_joint_a(float as);
float alg_joint_c(float bs, float cs);
