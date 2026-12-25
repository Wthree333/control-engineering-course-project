#include "controllers/servo_calib.hpp"
#include "config/em_config.hpp"
#include "main.h"
#include <stdio.h>

/*
 * 舵机行程标定：依次发 1500 / 500 / 1500 / 2500 / 1500 us，
 * 在 500us 和 2500us 两个位置各停 10 秒，让你用万用表量滑臂电压，
 * 或者用量角器量物理角度。
 *
 * 只给一个关节输出 PWM，其他三路无 PWM。
 *
 * 串口输出（USART10，115200 8N1），一行一个状态：
 *
 *   CAL,<关节>,<阶段>,<脉宽>,<状态>,<剩余秒>
 *   例：CAL,A,LOW,500us,RDY,7s
 *
 *   阶段：BOOT / LOW / MID / HIGH / FIN / DONE
 *   状态：RDY = 插补已经走到目标，可以读数
 *         MOV = 还在走，等它变成 RDY 再读
 *
 * 注意 RDY 只表示「软件认为已经到位」，不代表舵机没顶在机械挡块上。
 * 顶住挡块时舵机不会动，但 PWM 照样是 500us，软件这边一样显示 RDY。
 * 听到嗡嗡声就断电，那才是真正的判断依据。
 *
 * 注意：本模块通过 servo_set_target 设目标，必须和 servo_task() 一起调用。
 *       servo_task 每 5ms 按目标插补，所以这里不用管平滑，只管换目标。
 */

constexpr auto CAL_SETTLE_MS = 3000U;   /* 上电先在中点稳定 */
constexpr auto CAL_MEASURE_MS = 10000U; /* 两端各停这么久，够量电压 */
constexpr auto CAL_PASS_MS = 3000U;     /* 路过中点，给你时间准备量下一次 */
constexpr auto CAL_MID_DEG = 90.0f;     /* 1500us */
constexpr auto CAL_PRINT_MS = 1000U;    /* 状态行刷新周期 */

enum CalPhase {
  CAL_BOOT = 0, /* 1500us，等稳定 */
  CAL_LOW,      /* 500us，量第一端 */
  CAL_MID_PASS, /* 1500us，路过 */
  CAL_HIGH,     /* 2500us，量第二端 */
  CAL_FINISH,   /* 回 1500us，结束 */
  CAL_DONE
};

static JointId s_joint;
static CalPhase s_phase;
static uint32_t s_phase_ms;
static uint32_t s_print_ms;

static char joint_letter(JointId id)
{
  switch (id) {
    case JOINT_A:
      return 'A';
    case JOINT_B:
      return 'B';
    case JOINT_C:
      return 'C';
    case JOINT_G:
      return 'G';
    default:
      return '?';
  }
}

/*
 * 打一行状态。用整数输出：本工程链接 nano.specs，printf 不带浮点，
 * 打 %f 会输出空白。
 */
static void cal_report(uint32_t now)
{
  const char *tag;
  float deg;
  uint32_t total;

  switch (s_phase) {
    case CAL_BOOT:
      tag = "BOOT";
      deg = CAL_MID_DEG;
      total = CAL_SETTLE_MS;
      break;
    case CAL_LOW:
      tag = "LOW";
      deg = 0.0f;
      total = CAL_MEASURE_MS;
      break;
    case CAL_MID_PASS:
      tag = "MID";
      deg = CAL_MID_DEG;
      total = CAL_PASS_MS;
      break;
    case CAL_HIGH:
      tag = "HIGH";
      deg = 180.0f;
      total = CAL_MEASURE_MS;
      break;
    case CAL_FINISH:
      tag = "FIN";
      deg = CAL_MID_DEG;
      total = 0U;
      break;
    default:
      tag = "DONE";
      deg = CAL_MID_DEG;
      total = 0U;
      break;
  }

  uint32_t elapsed = now - s_phase_ms;
  long remain = 0;

  if (total > 0U && elapsed < total) {
    remain = (long)((total - elapsed + 999U) / 1000U);
  }

  printf("CAL,%c,%s,%luus,%s,%lds\r\n", joint_letter(s_joint), tag,
         (unsigned long)servo_calibrated_pulse_us(s_joint, deg),
         servo_in_position(s_joint) ? "RDY" : "MOV", remain);
}

/* 切换阶段：重置计时、立刻打一行，之后按 CAL_PRINT_MS 周期刷新 */
static void cal_goto(CalPhase ph, uint32_t now)
{
  s_phase = ph;
  s_phase_ms = now;
  s_print_ms = now;
  cal_report(now);
}

void servo_calib_init(JointId joint, float speed_dps)
{
  s_joint = joint;
  s_phase = CAL_BOOT;
  s_phase_ms = HAL_GetTick();
  s_print_ms = s_phase_ms;

  /* 标定不需要平滑，给个快速度，快点到位好量 */
  servo_set_speed(joint, speed_dps);

  /* 只让当前标定轴从中点开始，其余轴保持无 PWM。 */
  servo_sync_angle(joint, CAL_MID_DEG);

  printf("\r\n=== SERVO CALIB ===\r\n");
  printf("joint=%c  low=%luus  mid=%luus  high=%luus\r\n", joint_letter(joint),
         (unsigned long)servo_calibrated_pulse_us(joint, 0.0f),
         (unsigned long)servo_calibrated_pulse_us(joint, CAL_MID_DEG),
         (unsigned long)servo_calibrated_pulse_us(joint, 180.0f));
  printf("format: CAL,joint,phase,pulse,state,remain\r\n");
  printf("state : RDY=settled(read now)  MOV=still moving\r\n");

  cal_report(s_phase_ms);
}

void servo_calib_task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed = now - s_phase_ms;

  /*
   * 测量阶段要等舵机到位后才开始计时，否则「移动时间」会把
   * 「可测量时间」吃掉。60°/s 走 90° 要 1.5s，不从到位算就少一截。
   */
  switch (s_phase) {
    case CAL_BOOT:
      if (elapsed >= CAL_SETTLE_MS) {
        /* 逻辑 0° = 500us = 电位器一端 */
        servo_set_target(s_joint, 0.0f);
        cal_goto(CAL_LOW, now);
      }
      break;

    case CAL_LOW:
      /* 到位后才开始计 10 秒测量窗口 */
      if (!servo_in_position(s_joint)) {
        s_phase_ms = now; /* 还在走，计时不断重置 */
        break;
      }
      if (elapsed >= CAL_MEASURE_MS) {
        servo_set_target(s_joint, CAL_MID_DEG);
        cal_goto(CAL_MID_PASS, now);
      }
      break;

    case CAL_MID_PASS:
      if (elapsed >= CAL_PASS_MS) {
        /* 逻辑 180° = 2500us = 电位器另一端 */
        servo_set_target(s_joint, 180.0f);
        cal_goto(CAL_HIGH, now);
      }
      break;

    case CAL_HIGH:
      if (!servo_in_position(s_joint)) {
        s_phase_ms = now;
        break;
      }
      if (elapsed >= CAL_MEASURE_MS) {
        servo_set_target(s_joint, CAL_MID_DEG);
        cal_goto(CAL_FINISH, now);
      }
      break;

    case CAL_FINISH:
      /* 等它真的走回中点再收工，否则最后一行状态还是 MOV */
      if (!servo_in_position(s_joint)) {
        break;
      }
      s_phase = CAL_DONE;
      s_print_ms = now;
      cal_report(now);
      printf("=== CALIB DONE: joint %c ===\r\n", joint_letter(s_joint));
      break;

    case CAL_DONE:
    default:
      break;
  }

  /* 周期刷新。DONE 之后不再打印，免得串口一直刷。 */
  if (s_phase != CAL_DONE && (now - s_print_ms) >= CAL_PRINT_MS) {
    s_print_ms = now;
    cal_report(now);
  }
}

bool servo_calib_done(void)
{
  return s_phase == CAL_DONE;
}
