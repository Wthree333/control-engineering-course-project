#include "controllers/pick_place.hpp"
#include "kinematics/em_alg.hpp"
#include "drivers/servo.hpp"
#include "main.h"
#include <math.h>

struct Pose
{
  float a, b, c;
};

enum Action {
  TURN,
  MOVE_B,
  MOVE_C,
  MOVE_BC,
  OPEN_GRIP,
  CLOSE_GRIP,
  HOME_B,
  HOME_C,
  HOME_A,
  HOME_GRIP
};

struct Step
{
  Action action;
  const Pose *pose;
  uint32_t hold_ms;
};

constexpr Pose HOME = {ORIGIN_A, ORIGIN_B, ORIGIN_C};
/* PICK 后的搬运姿态：B 竖直，C 水平；A 保持在抓取方向。 */
constexpr Pose CARRY_HOME = {ORIGIN_A, ORIGIN_B, C_CAL_HORIZONTAL_DEG};
static Pose pick_above, pick, place_above, place;

/* 分电板供 A/B，开发板供 C/G。只允许 B 和 C 同时改变目标。
 * 转向前先收臂，搬运期间保持夹爪闭合。 */
constexpr Step FULL_STEPS[] = {
    {TURN, &pick, PP_AXIS_GAP_MS},         // 转向抓取点
    {MOVE_BC, &pick_above, PP_SETTLE_MS},  // 到达抓取点上方
    {OPEN_GRIP, nullptr, PP_GRIP_MS},      // 预张开
    {MOVE_BC, &pick, PP_SETTLE_MS},        // 下降
    {CLOSE_GRIP, nullptr, PP_GRIP_MS},     // 夹取
    {MOVE_BC, &pick_above, PP_SETTLE_MS},  // 抬升
    {MOVE_BC, &HOME, PP_HOME_HOLD_MS},     // 收臂
    {TURN, &place, PP_AXIS_GAP_MS},        // 转向放置点
    {MOVE_BC, &place_above, PP_SETTLE_MS}, // 到达放置点上方
    {MOVE_BC, &place, PP_SETTLE_MS},       // 下降
    {OPEN_GRIP, nullptr, PP_GRIP_MS},      // 释放
    {MOVE_BC, &place_above, PP_SETTLE_MS}, // 抬升
    {MOVE_BC, &HOME, PP_HOME_HOLD_MS},     // 收臂
    {TURN, &HOME, PP_HOME_HOLD_MS},        // 底座回正
    {HOME_GRIP, nullptr, PP_GRIP_MS},      // 夹爪复位
};

/* 只抓取：夹住后收臂回正，夹爪保持闭合，供底盘移动。 */
constexpr Step PICK_STEPS[] = {
    {MOVE_C, &pick_above, PP_SETTLE_MS},  // C 先抬到上方安全角
    {TURN, &pick, PP_AXIS_GAP_MS},
    {MOVE_B, &pick_above, PP_SETTLE_MS},
    {OPEN_GRIP, nullptr, PP_GRIP_MS},
    {MOVE_BC, &pick, PP_SETTLE_MS},
    {CLOSE_GRIP, nullptr, PP_GRIP_MS},
    {MOVE_BC, &pick_above, PP_SETTLE_MS},
    {MOVE_BC, &CARRY_HOME, PP_HOME_HOLD_MS},
};

/* 只放置：必须已经抓取成功，搬运途中不会重新张开夹爪。 */
constexpr Step PLACE_STEPS[] = {
    {TURN, &place, PP_AXIS_GAP_MS},
    {MOVE_BC, &place_above, PP_SETTLE_MS},
    {MOVE_BC, &place, PP_SETTLE_MS},
    {OPEN_GRIP, nullptr, PP_GRIP_MS},
    {MOVE_BC, &place_above, PP_SETTLE_MS},
    {MOVE_BC, &HOME, PP_HOME_HOLD_MS},
    {TURN, &HOME, PP_HOME_HOLD_MS},
    {HOME_GRIP, nullptr, PP_GRIP_MS},
};

/* 机械臂复位：先竖直抬起大臂，再收起小臂，最后回正底座和夹爪。 */
constexpr Step RESET_STEPS[] = {
    {HOME_B, &HOME, PP_SETTLE_MS},
    {HOME_C, &HOME, PP_SETTLE_MS},
    {HOME_A, &HOME, PP_AXIS_GAP_MS},
    {HOME_GRIP, nullptr, PP_GRIP_MS},
};

constexpr auto FULL_STEP_COUNT = (sizeof(FULL_STEPS) / sizeof(FULL_STEPS[0]));
constexpr auto PICK_STEP_COUNT = (sizeof(PICK_STEPS) / sizeof(PICK_STEPS[0]));
constexpr auto PLACE_STEP_COUNT = (sizeof(PLACE_STEPS) / sizeof(PLACE_STEPS[0]));
constexpr auto RESET_STEP_COUNT = (sizeof(RESET_STEPS) / sizeof(RESET_STEPS[0]));
constexpr auto MAX_STEP_COUNT = FULL_STEP_COUNT;

constexpr uint8_t FULL_RETURN_START = FULL_STEP_COUNT - 3;
constexpr uint8_t PICK_RETURN_START = PICK_STEP_COUNT - 1;
constexpr uint8_t PLACE_RETURN_START = PLACE_STEP_COUNT - 3;
constexpr uint8_t RESET_RETURN_START = RESET_STEP_COUNT - 1;

enum PickPhase { IDLE, START_STEP, MOVING, HOLDING, DONE };
enum TaskKind { TASK_FULL, TASK_PICK, TASK_PLACE, TASK_RESET };
static PickPhase phase;
static uint8_t index_now;
static uint32_t hold_start;
static bool aborting;
static bool holding;
static float open_deg, close_deg;
static TaskKind task_kind;
static const Step *active_steps;
static uint8_t active_step_count;
static uint8_t return_start;

static bool solve(float x, float y, float z, Pose *pose)
{
  return alg_inverse(x, y, z, &pose->a, &pose->b, &pose->c);
}

#if PP_ONE_AXIS_AT_A_TIME
static JointId first_axis[MAX_STEP_COUNT];
static bool second_pending;

/* B+C 的上下限是线性的。逐段检查换轴时的中间姿态，包含收臂回程。 */
static bool plan_axis_order(const Step *steps, uint8_t count, unsigned start)
{
  float a = servo_get_angle(JOINT_A);
  float b = servo_get_angle(JOINT_B);
  float c = servo_get_angle(JOINT_C);
  for (unsigned i = start; i < count; ++i) {
    const Pose *target = steps[i].pose;
    if (steps[i].action == TURN) {
      /* A 轴转动只检查 A 自身；B/C 的安全由后面的 B/C 动作单独检查。 */
      if (!alg_check_angles(target->a, ORIGIN_B, C_CAL_HORIZONTAL_DEG))
        return false;
      a = target->a;
      continue;
    }
    if (steps[i].action == MOVE_B) {
      if (!alg_check_angles(a, target->b, c))
        return false;
      b = target->b;
      continue;
    }
    if (steps[i].action == MOVE_C) {
      if (!alg_check_angles(a, b, target->c))
        return false;
      c = target->c;
      continue;
    }
    if (steps[i].action != MOVE_BC)
      continue;
    if (alg_check_angles(a, target->b, c)) {
      first_axis[i] = JOINT_B;
    } else if (alg_check_angles(a, b, target->c)) {
      first_axis[i] = JOINT_C;
    } else {
      return false;
    }
    b = target->b;
    c = target->c;
  }
  return true;
}

static void move_one_axis(JointId axis, const Pose *target)
{
  servo_set_speed(axis, axis == JOINT_B ? PP_SPEED_B_DPS : PP_SPEED_MOVE_DPS);
  servo_set_target(axis, axis == JOINT_B ? target->b : target->c);
}
#endif

static void prepare_task(TaskKind kind, const Step *steps, uint8_t count,
                         uint8_t abort_from, bool targets_valid)
{
  task_kind = kind;
  active_steps = steps;
  active_step_count = count;
  return_start = abort_from;

  open_deg = alg_gripper_servo_deg(PP_GRIP_OPEN_MM);
  close_deg = alg_gripper_servo_deg(PP_GRIP_CLOSE_MM);
  bool valid = targets_valid &&
               open_deg >= LIMIT_G_MIN && open_deg <= LIMIT_G_MAX &&
               close_deg >= LIMIT_G_MIN && close_deg <= LIMIT_G_MAX;

#if PP_ONE_AXIS_AT_A_TIME
  second_pending = false;
  valid = valid && plan_axis_order(steps, count, 0);
  if (!valid && !plan_axis_order(steps, count, abort_from)) {
    aborting = true;
    index_now = 0;
    phase = DONE;
    return;
  }
#endif

  /* 预检失败时只收臂、回正，保持夹爪原状态。 */
  aborting = !valid;
  index_now = valid ? 0 : abort_from;
  phase = START_STEP;
}

void pick_place_start(float ax, float ay, float az, float bx, float by, float bz)
{
  if (holding || (phase != IDLE && phase != DONE))
    return;

  bool valid = solve(ax, ay + PP_LIFT_MM, az, &pick_above) &&
               solve(ax, ay, az, &pick) &&
               solve(bx, by + PP_LIFT_MM, bz, &place_above) &&
               solve(bx, by, bz, &place);
  prepare_task(TASK_FULL, FULL_STEPS, FULL_STEP_COUNT, FULL_RETURN_START, valid);
}

bool pick_start(float ax, float ay, float az)
{
  if (holding || (phase != IDLE && phase != DONE))
    return false;

  bool valid = solve(ax, ay + PP_LIFT_MM, az, &pick_above) &&
               solve(ax, ay, az, &pick);
  prepare_task(TASK_PICK, PICK_STEPS, PICK_STEP_COUNT, PICK_RETURN_START, valid);
  return true;
}

bool place_start(float bx, float by, float bz)
{
  if (!holding || (phase != IDLE && phase != DONE))
    return false;

  bool valid = solve(bx, by + PP_LIFT_MM, bz, &place_above) &&
               solve(bx, by, bz, &place);
  prepare_task(TASK_PLACE, PLACE_STEPS, PLACE_STEP_COUNT, PLACE_RETURN_START, valid);
  return true;
}

bool reset_start(void)
{
  if (holding || (phase != IDLE && phase != DONE))
    return false;

  prepare_task(TASK_RESET, RESET_STEPS, RESET_STEP_COUNT,
               RESET_RETURN_START, true);
  return true;
}

bool pick_place_holding(void)
{
  return holding;
}

void pick_place_clear(void)
{
  if (phase != IDLE && phase != DONE)
    return;

  /* Software state only: do not command any servo to move. */
  holding = false;
  aborting = false;
  phase = IDLE;
  index_now = 0;
#if PP_ONE_AXIS_AT_A_TIME
  second_pending = false;
#endif
}

static void move_bc(const Pose *target)
{
#if PP_ONE_AXIS_AT_A_TIME
  move_one_axis(first_axis[index_now], target);
  second_pending = true;
#else
  /* 按行程比例分配速度，长行程轴用设定速度，两轴同时起步。 */
  float db = fabsf(target->b - servo_get_angle(JOINT_B));
  float dc = fabsf(target->c - servo_get_angle(JOINT_C));
  float longest = db > dc ? db : dc;
  if (longest == 0.0f)
    return;

  servo_set_speed(JOINT_B, PP_SPEED_MOVE_DPS * db / longest);
  servo_set_speed(JOINT_C, PP_SPEED_MOVE_DPS * dc / longest);
  servo_set_target(JOINT_B, target->b);
  servo_set_target(JOINT_C, target->c);
#endif
}

static void start_step(const Step *step)
{
  switch (step->action) {
    case TURN:
      servo_set_speed(JOINT_A, PP_SPEED_MOVE_DPS);
      servo_set_target(JOINT_A, step->pose->a);
      break;
    case MOVE_B:
      servo_set_speed(JOINT_B, PP_SPEED_B_DPS);
      servo_set_target(JOINT_B, step->pose->b);
      break;
    case MOVE_C:
      servo_set_speed(JOINT_C, PP_SPEED_MOVE_DPS);
      servo_set_target(JOINT_C, step->pose->c);
      break;
    case MOVE_BC:
      move_bc(step->pose);
      break;
    case HOME_B:
      servo_set_speed(JOINT_B, PP_SPEED_B_DPS);
      servo_set_target(JOINT_B, ORIGIN_B);
      break;
    case HOME_C:
      servo_set_speed(JOINT_C, PP_SPEED_MOVE_DPS);
      servo_set_target(JOINT_C, ORIGIN_C);
      break;
    case HOME_A:
      servo_set_speed(JOINT_A, PP_SPEED_MOVE_DPS);
      servo_set_target(JOINT_A, ORIGIN_A);
      break;
    case OPEN_GRIP:
    case CLOSE_GRIP:
      servo_set_speed(JOINT_G, PP_SPEED_GRIP_DPS);
      servo_set_target(JOINT_G, step->action == OPEN_GRIP ? open_deg : close_deg);
      break;
    case HOME_GRIP:
      servo_set_speed(JOINT_G, PP_SPEED_GRIP_DPS);
      servo_set_target(JOINT_G, ORIGIN_G);
      break;
  }
}

static bool all_stopped(void)
{
  for (int i = 0; i < SERVO_NUM; ++i) {
    if (!servo_in_position(static_cast<JointId>(i)))
      return false;
  }
  return true;
}

void pick_place_task(void)
{
  if (phase == IDLE || phase == DONE || !all_stopped())
    return;

  const Step *step = &active_steps[index_now];
  switch (phase) {
    case START_STEP:
      start_step(step);
      phase = MOVING;
      break;
    case MOVING:
      /* 到位指软件插补完成，留出舵机跟随和电源恢复时间。 */
      hold_start = HAL_GetTick();
      phase = HOLDING;
      break;
    case HOLDING:
#if PP_ONE_AXIS_AT_A_TIME
      if (second_pending) {
        if (HAL_GetTick() - hold_start < PP_AXIS_GAP_MS)
          break;
        JointId next = first_axis[index_now] == JOINT_B ? JOINT_C : JOINT_B;
        move_one_axis(next, step->pose);
        second_pending = false;
        phase = MOVING;
        break;
      }
#endif
      if (HAL_GetTick() - hold_start >= step->hold_ms) {
        ++index_now;
        bool finished =
            index_now == active_step_count ||
            (aborting && active_steps[index_now].action == HOME_GRIP);
        if (finished && !aborting) {
          if (task_kind == TASK_PICK)
            holding = true;
          else
            holding = false;
        }
        phase = finished ? DONE : START_STEP;
      }
      break;
    default:
      break;
  }
}

bool pick_place_done(void)
{
  return phase == DONE;
}

bool pick_place_ok(void)
{
  return phase == DONE && !aborting;
}

uint8_t pick_place_step(void)
{
  return index_now;
}
