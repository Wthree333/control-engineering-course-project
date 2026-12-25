#pragma once
#include "config/em_config.hpp"

/* 上电行为：
     0 = 什么都不做（安全，四路停在装配原点）
     1 = 四轴依次自检（A->B->C->G 各扫一遍行程，验证电机正常）
     2 = 行程标定（只发 500/1500/2500us，量舵机真实行程）
     3 = 电位器读数（舵机不动，串口持续输出 ADC 值和角度）
     4 = 设置装配原点（逐个把四轴打到原点，装舵盘用）
     5 = 空载全行程扫描（诊断用，0~180 全走，关安全窗）
     6 = 手动单轴定位（改 MANUAL_DEG 的数字，慢慢走到那个角，用来找机械挡块）
     7 = 只动 G 轴（其余三轴停在原点，G 在 G_TEST_LOW/HIGH 之间来回摆）
     8 = 四轴同时到指定角度（改 SET_A/B/C/G_DEG 四个数字）
     9 = UART10 执行 G 兼容抓放或 PICK/PLACE/RESET，运行中忽略重复命令
    10 = UART10 按 A/B/C/G 测试对应轴，测 B 时 C 先让位并在最后复位
    11 = 单轴慢速转到指定脉宽并保持，用于逐个寻找/确认零点

   模式 5 / 6 / 7 必须空载（舵机拆下来）。
   模式 4 是装舵盘前必跑的，务必空载。
   模式 3 需要先在 CubeMX 里配好 ADC1 + PA2，并把 pot.hpp 的 POT_ENABLE 设 1。
   模式 6 到位后保持多久由 MANUAL_HOLD_MS 决定，设 0 就一直停在那儿不退。 */

/*
开启键盘输入
powershell -ExecutionPolicy Bypass -File .\tools\grab.ps1 COM3
*/
#define SERVO_MODE 9

/* ---- 模式 11：单轴指定脉宽并保持 ---- */
constexpr auto SERVO_FIXED_PULSE_JOINT = JOINT_B;
constexpr auto SERVO_FIXED_PULSE_US = 900.0f;
constexpr auto SERVO_FIXED_PULSE_DEG =
    (SERVO_FIXED_PULSE_US - SERVO_MIN_US) * 180.0f /
    (SERVO_MAX_US - SERVO_MIN_US);
/* 0 = 保持到下一次烧录/断电 */
constexpr auto SERVO_FIXED_PULSE_HOLD_MS = 0U;

/* 模式 2 标定针对哪个关节：JOINT_A(PE9) / B(PE13) / C(PA0) / G(PA2) */
constexpr auto SERVO_TEST_JOINT = JOINT_A;

/* ---- 模式 6：手动单轴定位 ---- */
/* 要测哪个轴 */
constexpr auto MANUAL_JOINT = JOINT_B;

/* 要走到多少度（舵机角 0~180）。按 10° 一步一步试，别一上来就填 0 或 180 */
constexpr auto MANUAL_DEG = 90.0f;
/* 其余三轴停在这个角度（中点附近最安全） */
constexpr auto MANUAL_MID_DEG = 90.0f;
/* 到位后保持多久再退回来（毫秒）。
   0 = 一直保持在 MANUAL_DEG，不退回来——撞挡块时会一直堵转，要盯着看。 */
constexpr auto MANUAL_HOLD_MS = 0U;

/* ---- 模式 7：只动 G 轴 ---- */
/* G 在两个角度之间来回摆（舵机角 0~48.5，夹爪闭合位是 0°） */
constexpr auto G_TEST_LOW_DEG = 5.0f;
constexpr auto G_TEST_HIGH_DEG = 40.0f;
/* 到端点后停多久（毫秒），方便看清它到底动没动 */
constexpr auto G_TEST_DWELL_MS = 1500U;

/* ---- 模式 8：四轴同时到指定角度 ---- */
/* 四个轴的舵机角，0~180。填多少就转到多少（会被安全窗夹一点，见下） */
constexpr auto SET_A_DEG = 90.0f;
constexpr auto SET_B_DEG = 30.0f;
constexpr auto SET_C_DEG = 90.0f;
constexpr auto SET_G_DEG = 35.0f;

/* 1 = 打开安全窗：实际输出被夹在 500+GUARD ~ 2500-GUARD us
       现在 A/B/C 各让开 100us（9°），C 的上限因此是 171°，G 不让。
   0 = 关掉安全窗：真的走到 500/2500us，可能顶机械挡块 */
constexpr auto SET_GUARD_ENABLE = 1;

/* ---- 模式 9：抓放任务 ---- */
/*
 * 两个点的坐标（末端夹爪中心，mm）。坐标系见 em_alg.hpp：
 *   原点 = A 轴旋转中心与底座底面的交点
 *   X 向前为负（可达 -281 ~ -118）
 *   Y 向上（可达 -10 ~ 236，底面以上）
 *   Z 向操作者右手侧（可达 -161 ~ +161）
 *
 * 抓放都经过目标上方 PP_LIFT_MM 的过渡点，B/C 按关节角插补，动作序列见 pick_place.cpp。
 * 两个点在启动前会先验一遍逆解，任何一个够不着就整体中止、手臂回原点。
 */
constexpr auto PICK_A_X = -230.0f;
constexpr auto PICK_A_Y = 80.0f;
constexpr auto PICK_A_Z = 100.0f;

constexpr auto PLACE_B_X = -220.0f;
constexpr auto PLACE_B_Y = 80.0f;
constexpr auto PLACE_B_Z = -110.0f;
