#include "controllers/manual.hpp"
#include "config/modes.hpp"
#include "drivers/servo.hpp"
#include "main.h"
#if SERVO_MODE == 6
/*
 * 模式 6 的小状态机：等插补走完 -> 保持 MANUAL_HOLD_MS -> 退回中点。
 *
 * MANUAL_HOLD_MS 设 0 就退化成"到位后一直保持"，整段逻辑被编译掉。
 * 注意这里判断的是 servo_get_angle()（命令值），不是舵机真实位置——
 * 这只舵机没有位置反馈，挡没挡住只能靠眼睛看。
 */
void manual_task(void)
{
  if constexpr (MANUAL_HOLD_MS != 0) {
    static bool arrived;
    static uint32_t t_arrive;

    if (!arrived) {
      float d = servo_get_angle(MANUAL_JOINT) - MANUAL_DEG;
      if (d < 0.05f && d > -0.05f) { /* 插补走完了 */
        arrived = true;
        t_arrive = HAL_GetTick();
      }
    } else if ((HAL_GetTick() - t_arrive) >= MANUAL_HOLD_MS) {
      servo_set_target(MANUAL_JOINT, MANUAL_MID_DEG); /* 退回中点 */
    }
  }
}
#endif

#if SERVO_MODE == 7
/*
 * 模式 7：只让 G 轴来回摆，其余三轴停在各自原点不动。
 *
 * 用途：G 轴从来没驱动成功过，先排除"是不是被别的轴或别的模式影响"。
 * 这里只对 JOINT_G 下发目标，A/B/C 由 servo_init() 设成原点后不再动。
 */
void g_test_task(void)
{
  static bool started;
  static bool high;
  static uint32_t t_arrive;

  if (!started) {
    servo_set_target(JOINT_G, G_TEST_LOW_DEG);
    started = true;
    high = false;
    t_arrive = HAL_GetTick();
    return;
  }

  if (!servo_in_position(JOINT_G)) { /* 还在走 */
    return;
  }
  if ((HAL_GetTick() - t_arrive) < G_TEST_DWELL_MS) { /* 到位后停一会儿 */
    return;
  }

  high = !high;
  servo_set_target(JOINT_G, high ? G_TEST_HIGH_DEG : G_TEST_LOW_DEG);
  t_arrive = HAL_GetTick();
}
#endif

void manual_init()
{
#if SERVO_MODE == 7
  /* 只测 G 轴：四轴先到各自原点（带安全窗），之后只有 G 来回摆 */
  servo_init();
  servo_set_speed(JOINT_G, G_TEST_SPEED_DPS);
#elif SERVO_MODE == 8
  /* 四轴同时到指定角度。
     起步位置按 PWM 上电默认值 1500us（=90°）记账，再朝 SET_x_DEG 插补，
     所以四个轴并行、平滑地一起转过去，不会先跳到原点。
     注意：四只同时启动，峰值电流叠加，5V 那路只有 2A——第一次先小步试。 */
  servo_set_output_guard(SET_GUARD_ENABLE != 0);
  servo_init_no_home();
  for (int i = 0; i < SERVO_NUM; i++) {
    servo_set_speed(static_cast<JointId>(i), SET_SPEED_DPS);
    servo_sync_angle(static_cast<JointId>(i), 90.0f); /* 上电实际就在 90° */
  }
  servo_set_target(JOINT_A, SET_A_DEG);
  servo_set_target(JOINT_B, SET_B_DEG);
  servo_set_target(JOINT_C, SET_C_DEG);
  servo_set_target(JOINT_G, SET_G_DEG);
#elif SERVO_MODE == 6
  /* 手动单轴定位：其余三轴齐到中点，被测轴直接到 MANUAL_DEG 并保持。
     被测轴不参与"齐到 90°"，所以它会直接从当前位置跳到设定角度（没有缓动）。 */
  servo_set_output_guard(false);
  servo_init_no_home();
  for (int i = 0; i < SERVO_NUM; i++) {
    servo_set_speed(static_cast<JointId>(i), MANUAL_SPEED_DPS);
    if (static_cast<JointId>(i) != MANUAL_JOINT) {
      servo_sync_angle(static_cast<JointId>(i), MANUAL_MID_DEG); /* 其余三轴 = 中点 */
    }
  }
  /* 被测轴：直接下发，不经过中点 */
  servo_sync_angle(MANUAL_JOINT, MANUAL_DEG);
#endif
}
