#include "controllers/servo_test.hpp"
#include "config/em_config.hpp"
#include "main.h"

/*
 * 四轴依次自检：静置 -> A -> B -> C -> G -> 停住。
 *
 * 时间轴（t 从上电算起）：
 *   0 ~ 3s      静置。servo_init() 已经把四轴稳在原点，这段时间不发新目标
 *   3s 起       依次测 A / B / C / G，每个关节：
 *                 复位到原点 -> 扫行程（sweep_min -> sweep_max，每 15° 停一下）
 *                 -> 回原点 -> 换下一个关节
 *   全部测完     停住，之后不再发任何新目标
 *
 * 一次只动一个关节，另外三个留在原点。四只舵机同时动会让 5V 那路
 * 的启动电流峰值叠加（每只空载 0.2~0.3A，峰值可达 2~3 倍），
 * 超过 2A 会触发保护。所以逐个测。
 *
 * 行程由 em_config 的关节限位自动算，两端各留余量避开机械限位。
 */

/* 上电静置时间 */
constexpr auto TEST_DELAY_MS = 3000U;

/* 每个采样点到位后再停多久，肉眼能看清 */
constexpr auto TEST_DWELL_MS = 700U;

/* 行程采样步长（度）。越小越平滑，一趟走得越久 */
constexpr auto TEST_STEP_DEG = 15.0f;

/* 一个关节测完、换下一个之前，先回原点再等这么久 */
constexpr auto TEST_GAP_MS = 800U;

/* 行程两端各留的余量：取「行程的 10%」和「最少 5°」里大的那个。
   不能只留 2°：A 轴关节 0~70 正好映射到舵机 0~180 满量程，
   而 MG996R 内部电位器不一定居中，贴着 0/180 会撞机械限位堵转。 */
constexpr auto TEST_INSET_PCT = 0.10f;
constexpr auto TEST_INSET_MIN = 5.0f;

/* Mode 10 的仅 B 测试：C 不动作，干涉由操作者机械解除。 */
constexpr auto B_TEST_REACH = 55.0f;
static_assert(B_TEST_REACH >= LIMIT_B_MIN && B_TEST_REACH <= LIMIT_B_MAX,
              "Mode 10 B-only test exceeds B range");

struct AxisMove
{
  JointId joint;
  float target;
};
constexpr AxisMove B_MOVES[] = {
    {JOINT_B, B_TEST_REACH},
    {JOINT_B, ORIGIN_B},
};
static uint8_t s_b_index;

enum TestPhase {
  PH_WAIT = 0, /* 上电静置 3s */
  PH_RESET,    /* 复位到当前关节的原点 */
  PH_SWEEP,    /* sweep_min -> sweep_max */
  PH_RETURN,   /* 回原点 */
  PH_GAP,      /* 换下一个关节前的间隔 */
  PH_B_MOVE,
  PH_B_HOLD,
  PH_DONE /* 全部测完，停住 */
};

/* 测试顺序 */
constexpr JointId TEST_ORDER[SERVO_NUM] = {JOINT_A, JOINT_B, JOINT_C, JOINT_G};

static uint8_t s_step; /* 当前测到第几个（0~3） */
static TestPhase s_phase;
static uint32_t s_phase_ms;
static uint32_t s_settle_ms; /* 到位时刻，用来计停留时间 */
static float s_sweep_min;
static float s_sweep_max;
static float s_cursor;
static bool s_single_axis;

static JointId cur_joint(void)
{
  return TEST_ORDER[s_step];
}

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
      return ORIGIN_A;
  }
}

/*
 * 从 em_config 的关节限位反推这一轴的舵机角安全行程，两端各留余量。
 * A 和 G 有减速比，关节角 != 舵机角；B 是 1:1；C 的限位随 B 变，
 * 测 C 时 B 停在原点，所以按 ORIGIN_B 算。
 */
static void joint_sweep_range(JointId id, float *lo, float *hi)
{
  switch (id) {
    case JOINT_A:
      /* 关节 0~70，经 72:28 减速 -> 舵机 0~180 */
      *lo = LIMIT_A_MIN * REDUCE_A;
      *hi = LIMIT_A_MAX * REDUCE_A;
      break;

    case JOINT_B:
      /* 关节角就是舵机角 */
      *lo = LIMIT_BC_SUM_MIN - ORIGIN_C;
      *hi = LIMIT_BC_SUM_MAX - ORIGIN_C;
      if (*lo < LIMIT_B_MIN)
        *lo = LIMIT_B_MIN;
      if (*hi > LIMIT_B_MAX)
        *hi = LIMIT_B_MAX;
      break;

    case JOINT_C: {
      /* C 限位是 140-B ~ min(180, 196-B)，测 C 时 B 停在原点 */
      float bb = ORIGIN_B;
      *lo = limit_c_min(bb);
      *hi = limit_c_max(bb);
      break;
    }

    case JOINT_G:
      /* 关节 0~37.5，经 22:17 增速 -> 舵机 0~48.5 */
      *lo = LIMIT_G_MIN;
      *hi = LIMIT_G_MAX;
      break;

    default:
      *lo = joint_origin(id);
      *hi = *lo;
      break;
  }

  if (*lo < 0.0f)
    *lo = 0.0f;
  if (*hi > 180.0f)
    *hi = 180.0f;

  /* 两端各收一点，避开机械限位 */
  {
    float span = *hi - *lo;
    float inset = span * TEST_INSET_PCT;
    if (inset < TEST_INSET_MIN) {
      inset = TEST_INSET_MIN;
    }
    if (span > 2.0f * inset) {
      *lo += inset;
      *hi -= inset;
    }
  }

  /* 配置异常（限位算出来是反的）就退化成原地不动，不要瞎扫 */
  if (*hi <= *lo) {
    *lo = joint_origin(id);
    *hi = *lo;
  }
}

/* 进入测某个关节的准备阶段 */
static void begin_joint(uint8_t step, uint32_t now)
{
  s_step = step;
  joint_sweep_range(cur_joint(), &s_sweep_min, &s_sweep_max);
  s_cursor = s_sweep_min;
  s_phase = PH_RESET;
  s_phase_ms = now;
  s_settle_ms = now;

  /* 先回原点 */
  servo_set_target(cur_joint(), joint_origin(cur_joint()));
}

void servo_selftest_init(float speed_dps)
{
  s_single_axis = false;
  for (int i = 0; i < SERVO_NUM; i++) {
    servo_set_speed(static_cast<JointId>(i), speed_dps);
  }

  s_step = 0U;
  s_phase = PH_WAIT;
  s_phase_ms = HAL_GetTick();
  s_settle_ms = s_phase_ms;
  s_cursor = 0.0f;
  s_sweep_min = 0.0f;
  s_sweep_max = 0.0f;
}

static void start_b_move(void)
{
  servo_set_target(B_MOVES[s_b_index].joint, B_MOVES[s_b_index].target);
  s_phase = PH_B_MOVE;
}

void servo_selftest_start_axis(JointId joint, float speed_dps)
{
  if ((unsigned)joint >= SERVO_NUM)
    return;
  s_single_axis = true;
  s_step = (uint8_t)joint;
  servo_set_speed(joint, speed_dps);
  if (joint == JOINT_B) {
    servo_set_speed(JOINT_C, speed_dps);
    s_b_index = 0;
    start_b_move();
    return;
  }
  joint_sweep_range(joint, &s_sweep_min, &s_sweep_max);
  /* A 从中点向一侧摆，C 从高端往低端走，G 从低端往高端走。 */
  s_cursor = (joint == JOINT_A || joint == JOINT_C) ? s_sweep_min : s_sweep_max;
  servo_set_target(joint, s_cursor);
  s_settle_ms = HAL_GetTick();
  s_phase = PH_SWEEP;
}

void servo_selftest_task(void)
{
  uint32_t now = HAL_GetTick();

  switch (s_phase) {
    case PH_B_MOVE:
      if (servo_in_position(B_MOVES[s_b_index].joint)) {
        s_phase_ms = now;
        s_phase = PH_B_HOLD;
      }
      break;

    case PH_B_HOLD:
      if (now - s_phase_ms < TEST_DWELL_MS)
        break;
      if (++s_b_index < sizeof(B_MOVES) / sizeof(B_MOVES[0])) {
        start_b_move();
      } else {
        s_phase = PH_DONE;
      }
      break;

    case PH_WAIT:
      if ((now - s_phase_ms) >= TEST_DELAY_MS) {
        begin_joint(0U, now);
      }
      break;

    case PH_RESET:
      if (!servo_in_position(cur_joint())) {
        break; /* 还在回原点 */
      }
      /* 到原点了，开始扫行程 */
      servo_set_target(cur_joint(), s_cursor);
      s_phase = PH_SWEEP;
      s_phase_ms = now;
      s_settle_ms = now;
      break;

    case PH_SWEEP:
      /* 还没走到就重新开始计停留时间 */
      if (!servo_in_position(cur_joint())) {
        s_settle_ms = now;
        break;
      }
      if ((now - s_settle_ms) < TEST_DWELL_MS) {
        break;
      }

      if (s_single_axis || s_cursor >= s_sweep_max - 0.01f) {
        /* 到行程终点，回原点 */
        servo_set_target(cur_joint(), joint_origin(cur_joint()));
        s_phase = PH_RETURN;
        s_phase_ms = now;
        s_settle_ms = now;
      } else {
        s_cursor += TEST_STEP_DEG;
        if (s_cursor > s_sweep_max) {
          s_cursor = s_sweep_max;
        }
        servo_set_target(cur_joint(), s_cursor);
        s_phase_ms = now;
        s_settle_ms = now;
      }
      break;

    case PH_RETURN:
      if (!servo_in_position(cur_joint())) {
        break;
      }
      /* 回到原点了，停一下再换下一个关节 */
      s_phase = PH_GAP;
      s_phase_ms = now;
      break;

    case PH_GAP:
      if ((now - s_phase_ms) < TEST_GAP_MS) {
        break;
      }
      if (!s_single_axis && (uint8_t)(s_step + 1U) < SERVO_NUM) {
        begin_joint((uint8_t)(s_step + 1U), now);
      } else {
        s_phase = PH_DONE; /* 四个都测完了 */
      }
      break;

    case PH_DONE:
    default:
      break;
  }
}

bool servo_selftest_done(void)
{
  return s_phase == PH_DONE;
}

uint8_t servo_selftest_step(void)
{
  return s_step;
}
