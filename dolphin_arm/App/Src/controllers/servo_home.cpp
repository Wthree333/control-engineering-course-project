#include "controllers/servo_home.hpp"
#include "config/em_config.hpp"
#include "main.h"

/*
 * 装配原点设置：把四个关节移到各自原点，然后保持不动。
 *
 * 为什么错开启动而不是完全同时：
 *   4 路 PWM 共用一路 5V@2A。四只 MG996R 空载稳态合计约 0.8~1.2A，
 *   够用；但启动瞬间电流可达稳态的 2~3 倍，四只同时启动峰值会到
 *   2.4~3.6A，超过 2A 会触发过流保护，表现为舵机乱抖或板子复位。
 *   所以每只间隔 HOME_STAGGER_MS 启动，把峰值错开。
 *   稳态运行阶段四只同时动是安全的。
 *
 * 为什么不用 servo_set_targets()：
 *   那个函数会查 em_config 的关节限位，而原点本身可能正好在限位边界上
 *   （B/G 的 0°、C 的 180°）。这里直接调 servo_set_target，绕开限位检查。
 */

constexpr auto HOME_DELAY_MS = 2000U;  /* 上电先静置，确认电源正常 */
constexpr auto HOME_STAGGER_MS = 150U; /* 各关节启动间隔，错开启动峰值 */
constexpr auto HOME_SETTLE_MS = 800U;  /* 全部启动后再等一会儿，确认都到位 */

enum HomePhase {
  HOME_WAIT = 0, /* 上电静置 */
  HOME_STAGGER,  /* 逐个下发目标，间隔 HOME_STAGGER_MS */
  HOME_SETTLE,   /* 等所有关节到位 */
  HOME_HOLD,     /* 全部到位，保持 */
  HOME_DONE
};

static HomePhase s_phase;
static uint32_t s_phase_ms;
static uint8_t s_idx;
static float s_speed;

static float joint_origin(JointId id)
{
  switch (id) {
    case JOINT_A:
      return ORIGIN_A;
    case JOINT_B:
      return ORIGIN_B;
    case JOINT_C:
      return ORIGIN_C;
    case JOINT_G:
      return ORIGIN_G;
    default:
      return 90.0f;
  }
}

void servo_home_init(float speed_dps)
{
  s_phase = HOME_WAIT;
  s_phase_ms = HAL_GetTick();
  s_idx = 0U;
  s_speed = (speed_dps < 1.0f) ? 1.0f : speed_dps;

  for (int i = 0; i < SERVO_NUM; i++) {
    servo_set_speed(static_cast<JointId>(i), s_speed);
  }
}

void servo_home_task(void)
{
  uint32_t now = HAL_GetTick();

  switch (s_phase) {
    case HOME_WAIT:
      if ((now - s_phase_ms) >= HOME_DELAY_MS) {
        /* 下发第一个关节，之后每隔 HOME_STAGGER_MS 下一个 */
        servo_set_target(static_cast<JointId>(s_idx), joint_origin(static_cast<JointId>(s_idx)));
        s_idx = 1U;
        s_phase = HOME_STAGGER;
        s_phase_ms = now;
      }
      break;

    case HOME_STAGGER:
      if ((now - s_phase_ms) < HOME_STAGGER_MS) {
        break;
      }
      if (s_idx < SERVO_NUM) {
        servo_set_target(static_cast<JointId>(s_idx), joint_origin(static_cast<JointId>(s_idx)));
        s_idx++;
        s_phase_ms = now;
      } else {
        /* 四路目标都下发了，等它们走到位 */
        s_phase = HOME_SETTLE;
        s_phase_ms = now;
      }
      break;

    case HOME_SETTLE: {
      /* 所有关节都到位，并且稳定一段时间 */
      bool all_in = true;
      for (int i = 0; i < SERVO_NUM; i++) {
        if (!servo_in_position(static_cast<JointId>(i))) {
          all_in = false;
          break;
        }
      }
      if (all_in && (now - s_phase_ms) >= HOME_SETTLE_MS) {
        s_phase = HOME_HOLD;
      }
      break;
    }

    case HOME_HOLD:
      /* 一直保持原点姿态，不再改目标 */
      s_phase = HOME_DONE;
      break;

    case HOME_DONE:
    default:
      break;
  }
}

bool servo_home_done(void)
{
  return s_phase == HOME_DONE;
}

JointId servo_home_current(void)
{
  return static_cast<JointId>(s_idx);
}
