#include "controllers/servo_sweep.hpp"
#include "config/em_config.hpp"
#include "main.h"

/*
 * 空载全行程扫描。
 *
 * 和 servo_test.cpp（四轴自检）的区别：
 *   servo_test  扫的是「关节限位内」的行程，B 只有 8~72°，用来验证装配后能正常工作
 *   servo_sweep 扫的是「舵机自己的」0~180° 全行程，用来判断舵机本身好不好
 *
 * 两者都要关掉/绕过安全窗才能测到真实边界。
 */

/*
 * 状态命名规则：GO_xx 是"发命令"，WAIT_xx 是"等它走到"，PAUSE_xx 是"停一下"。
 *
 * 原来的名字（SW_TO_MAX / SW_PAUSE_MAX）和实际动作是反的：TO_MAX 其实在
 * 等 0° 到位，PAUSE_MAX 其实在 0° 停着。功能没错，但读代码会被误导。
 */
enum SweepPhase {
  SW_INIT = 0,  /* 发命令：去 0° */
  SW_WAIT_MIN,  /* 等 0° 到位 */
  SW_PAUSE_MIN, /* 在 0° 停一下 */
  SW_GO_MAX,    /* 发命令：去 180° */
  SW_WAIT_MAX,  /* 等 180° 到位 */
  SW_PAUSE_MAX, /* 在 180° 停一下 */
  SW_GAP,       /* 换下一个轴 */
  SW_DONE
};

constexpr JointId TEST_ORDER[SERVO_NUM] = {JOINT_A, JOINT_B, JOINT_C, JOINT_G};

static SweepPhase s_phase;
static uint32_t s_phase_ms;
static uint8_t s_step;  /* 当前第几个轴 */
static uint8_t s_cycle; /* 当前第几个来回 */

static JointId cur_joint(void)
{
  return TEST_ORDER[s_step];
}

void servo_sweep_init(void)
{
  for (int i = 0; i < SERVO_NUM; i++) {
    servo_set_speed(static_cast<JointId>(i), SWEEP_SPEED_DPS);
  }

  s_step = 0U;
  s_cycle = 0U;
  s_phase = SW_INIT;
  s_phase_ms = HAL_GetTick();
}

void servo_sweep_task(void)
{
  uint32_t now = HAL_GetTick();

  switch (s_phase) {
    case SW_INIT:
      /* 从 0° 开始。安全窗已在 arm_task.cpp 里关掉，这里是真的 500us */
      servo_set_target(cur_joint(), 0.0f);
      s_cycle = 0U;
      s_phase = SW_WAIT_MIN;
      s_phase_ms = now;
      break;

    case SW_WAIT_MIN:
      /* 等它走到 0°（走不到就永远卡在这，正好让你看到） */
      if (!servo_in_position(cur_joint())) {
        break;
      }
      s_phase = SW_PAUSE_MIN;
      s_phase_ms = now;
      break;

    case SW_PAUSE_MIN:
      /* 在 0° 停一会儿，方便观察两端有没有嗡嗡声 */
      if ((now - s_phase_ms) < SWEEP_END_PAUSE_MS) {
        break;
      }
      servo_set_target(cur_joint(), 180.0f);
      s_phase = SW_WAIT_MAX;
      s_phase_ms = now;
      break;

    case SW_WAIT_MAX:
      if (!servo_in_position(cur_joint())) {
        break;
      }
      s_phase = SW_PAUSE_MAX;
      s_phase_ms = now;
      break;

    case SW_PAUSE_MAX:
      if ((now - s_phase_ms) < SWEEP_END_PAUSE_MS) {
        break;
      }
      s_cycle++;
      if (s_cycle < SWEEP_CYCLES) {
        /* 再来一个来回 */
        servo_set_target(cur_joint(), 0.0f);
        s_phase = SW_WAIT_MIN;
        s_phase_ms = now;
      } else {
        /* 这个轴测完了，换下一个 */
        s_phase = SW_GAP;
        s_phase_ms = now;
      }
      break;

    case SW_GAP:
      if ((now - s_phase_ms) < SWEEP_GAP_MS) {
        break;
      }
      if ((uint8_t)(s_step + 1U) < SERVO_NUM) {
        s_step++;
        s_phase = SW_INIT;
        s_phase_ms = now;
      } else {
        s_phase = SW_DONE;
      }
      break;

    case SW_DONE:
    default:
      break;
  }
}

bool servo_sweep_done(void)
{
  return s_phase == SW_DONE;
}

uint8_t servo_sweep_step(void)
{
  return s_step;
}
