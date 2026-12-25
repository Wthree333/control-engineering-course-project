#pragma once
#include "config/em_config.hpp"

#include <stdint.h>

/*
 * 抓放任务：从 A 点夹取 -> 收臂转向 -> 到 B 点放下 -> 收臂回正。
 *
 * 输入只要两个坐标（末端夹爪中心，单位 mm），坐标系见 em_alg.hpp：
 *   原点在 A 轴旋转中心与底座底面交点，Y 向上，X 向前为负，Z 向操作者右手侧。
 *
 * 每一步都先做逆解 + 限位检查，任何一步不可达就整体中止，若回程通过检查则回原点，
 * 回程也不可行时保持当前位置。
 */

/*
 * 夹爪开口：张开 / 闭合（mm）。
 *
 * 换算关系：舵机角 = (22/17) × asin(开口 / 112)
 * 舵机角上限 LIMIT_G_MAX = 48.5°，对应最大开口约 68 mm。
 * 这里取 50mm，对应舵机角 34.5°，留约 14° 余量不顶机械限位。
 */
constexpr auto PP_GRIP_OPEN_MM = 50.0f;
constexpr auto PP_GRIP_CLOSE_MM = 5.0f;

/* 过渡点与抓放点的高度差（mm） */
constexpr auto PP_LIFT_MM = 75.0f;

/* 1：全程逐轴运动；0：允许 B/C 联动，A、G 仍分别单独运动。 */
#define PP_ONE_AXIS_AT_A_TIME 1
constexpr auto PP_AXIS_GAP_MS = 300U; /* A 转向后、逐轴模式 B/C 换轴前的等待时间 */

/* 到位后等待时间（毫秒） */
constexpr auto PP_SETTLE_MS = 400U;    /* 手臂到位后稳定一下 */
constexpr auto PP_GRIP_MS = 700U;      /* 夹爪开合后等它真的动完 */
constexpr auto PP_HOME_HOLD_MS = 500U; /* 回原点后停一下再继续 */

void pick_place_start(float ax, float ay, float az, float bx, float by, float bz);

/*
 * 分步抓放：PICK 成功后收臂回正并保持夹爪闭合，供底盘移动；
 * 收到 PLACE 后直接执行放置，不再重新抓取。
 */
bool pick_start(float ax, float ay, float az);
bool place_start(float bx, float by, float bz);
bool reset_start(void);
bool pick_place_holding(void);
void pick_place_clear(void);

void pick_place_task(void);

/* 任务结束（成功或中止）返回 true */
bool pick_place_done(void);

/* 成功返回 true；中止返回 false。只有 done 之后才有效 */
bool pick_place_ok(void);

/* 当前执行到第几步（0 起），调试观察用 */
uint8_t pick_place_step(void);
