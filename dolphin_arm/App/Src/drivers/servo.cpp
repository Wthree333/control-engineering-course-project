#include "drivers/servo.hpp"
#include "kinematics/em_alg.hpp"
#include "drivers/pot.hpp" /* POT_ENABLE：PA2 做 ADC 时不能输出 G 轴 PWM */
#include "main.h"
#include <math.h>

#include "config/board.hpp"

/* 每路 PWM 的实际计数频率（Hz），用来把 us 换算成 CCR */
static uint32_t s_tick_hz[SERVO_NUM];

/*
 * 输出安全窗，默认开。每轴让开多少 us 见 em_config.hpp 的 SERVO_GUARD_*。
 * 逻辑角 -> 脉宽的映射仍是 500~2500，这里只夹实际下发值。
 */
static bool s_guard = true;

constexpr uint16_t GUARD_US[SERVO_NUM] = {
    SERVO_GUARD_A_US,
    SERVO_GUARD_B_US,
    SERVO_GUARD_C_US,
    SERVO_GUARD_G_US,
};

void servo_set_output_guard(bool on)
{
  s_guard = on;
}

struct ServoChannel
{
  TIM_HandleTypeDef *htim;
  uint32_t channel;
  float angle;  /* 当前角（已下发） */
  float target; /* 目标角 */
  float speed;  /* deg/s */
};

static ServoChannel s_ch[SERVO_NUM] = {
    {&JOINT_A_TIM, JOINT_A_CHANNEL, ORIGIN_A, ORIGIN_A, SERVO_DEF_SPEED},
    {&JOINT_B_TIM, JOINT_B_CHANNEL, ORIGIN_B, ORIGIN_B, SERVO_DEF_SPEED},
    {&JOINT_C_TIM, JOINT_C_CHANNEL, ORIGIN_C, ORIGIN_C, SERVO_DEF_SPEED},
    {&JOINT_G_TIM, JOINT_G_CHANNEL, ORIGIN_G, ORIGIN_G, SERVO_DEF_SPEED},
};

/*
 * 定时器时钟：APB 预分频为 1 时 TIMCLK = PCLK，否则 TIMCLK = 2 * PCLK。
 * 这样不管 CubeMX 里配 64MHz 还是 550MHz，PWM 都是准的 50Hz。
 */
static uint32_t timer_clock(TIM_TypeDef *tim)
{
  uint32_t pclk;
  uint32_t pre;

  if (tim == TIM1 || tim == TIM8 || tim == TIM15 || tim == TIM16 || tim == TIM17) {
    pclk = HAL_RCC_GetPCLK2Freq();
    pre = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE2) >> RCC_D2CFGR_D2PPRE2_Pos;
  } else {
    pclk = HAL_RCC_GetPCLK1Freq();
    pre = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE1) >> RCC_D2CFGR_D2PPRE1_Pos;
  }
  return (pre == 0U) ? pclk : (pclk * 2U);
}

/*
 * 把定时器配成 50Hz（20ms）周期，返回实际计数频率。
 * 目标：PSC 让计数频率尽量接近 1MHz，ARR 让周期正好 20ms。
 */
static uint32_t pwm_config_50hz(TIM_HandleTypeDef *htim)
{
  uint32_t clk = timer_clock(htim->Instance);
  uint32_t psc = clk / 1000000U;

  if (psc == 0U) {
    psc = 1U;
  }
  uint32_t tick = clk / psc;
  uint32_t arr = (uint32_t)(((uint64_t)tick * 20000ULL) / 1000000ULL) - 1U;

  __HAL_TIM_SET_PRESCALER(htim, psc - 1U);
  __HAL_TIM_SET_AUTORELOAD(htim, arr);
  htim->Instance->EGR = TIM_EGR_UG; /* 立刻把 PSC 预装载值生效 */
  return tick;
}

static void pwm_write_us(JointId id, uint32_t us)
{
  ServoChannel *ch = &s_ch[id];

  uint32_t min_us = SERVO_MIN_US;
  uint32_t max_us = SERVO_MAX_US;
  switch (id) {
    case JOINT_B:
      min_us = (uint32_t)CAL_B_MIN_US;
      max_us = (uint32_t)CAL_B_MAX_US;
      break;
    case JOINT_C:
      min_us = (uint32_t)CAL_C_MIN_US;
      max_us = (uint32_t)CAL_C_MAX_US;
      break;
    default:
      break;
  }

  if (us < min_us)
    us = min_us;
  if (us > max_us)
    us = max_us;

  /* 再夹一次安全窗：离机械挡块留几度，别让舵机一直顶死 */
  if (s_guard) {
    uint32_t lo = min_us + GUARD_US[id];
    uint32_t hi = max_us - GUARD_US[id];
    if (us < lo)
      us = lo;
    if (us > hi)
      us = hi;
  }

  uint32_t ccr = (uint32_t)(((uint64_t)us * s_tick_hz[id] + 500000ULL) / 1000000ULL);
  __HAL_TIM_SET_COMPARE(ch->htim, ch->channel, ccr);
}

uint32_t servo_calibrated_pulse_us(JointId id, float deg)
{
  if (deg < 0.0f)
    deg = 0.0f;
  if (deg > 180.0f)
    deg = 180.0f;

  float requested = servo_model_deg_to_us(id, deg);
  uint32_t us = requested > 0.0f ? (uint32_t)(requested + 0.5f) : 0U;

  uint32_t min_us = SERVO_MIN_US;
  uint32_t max_us = SERVO_MAX_US;
  switch (id) {
    case JOINT_B:
      min_us = (uint32_t)CAL_B_MIN_US;
      max_us = (uint32_t)CAL_B_MAX_US;
      break;
    case JOINT_C:
      min_us = (uint32_t)CAL_C_MIN_US;
      max_us = (uint32_t)CAL_C_MAX_US;
      break;
    default:
      break;
  }
  if (us < min_us)
    us = min_us;
  if (us > max_us)
    us = max_us;
  if (s_guard) {
    uint32_t lo = min_us + GUARD_US[id];
    uint32_t hi = max_us - GUARD_US[id];
    if (us < lo)
      us = lo;
    if (us > hi)
      us = hi;
  }
  return us;
}

void servo_init(void)
{
  /* 先断电配置四路 CCR，再打开 5V 和 PWM，避免上电先跳到定时器默认值。 */
  servo_stop_all();
  s_tick_hz[JOINT_A] = pwm_config_50hz(&JOINT_A_TIM);
  s_tick_hz[JOINT_B] = s_tick_hz[JOINT_A];
  s_tick_hz[JOINT_C] = pwm_config_50hz(&JOINT_C_TIM);
  s_tick_hz[JOINT_G] = s_tick_hz[JOINT_C];

  /* 按标定后的复位姿态预先写入四路占空比。 */
  for (int i = 0; i < SERVO_NUM; i++) {
#if POT_ENABLE
    if (static_cast<JointId>(i) == JOINT_G) {
      continue; /* G 轴的 PA2 被 ADC 占用，不写 */
    }
#endif
    s_ch[i].angle = s_ch[i].target;
    servo_write_deg(static_cast<JointId>(i), s_ch[i].angle);
  }

  HAL_GPIO_WritePin(EN_5V_GPIO_Port, EN_5V_Pin, GPIO_PIN_SET);
  HAL_TIM_PWM_Start(&JOINT_A_TIM, JOINT_A_CHANNEL);
  HAL_TIM_PWM_Start(&JOINT_B_TIM, JOINT_B_CHANNEL);
  HAL_TIM_PWM_Start(&JOINT_C_TIM, JOINT_C_CHANNEL);
#if !POT_ENABLE
  HAL_TIM_PWM_Start(&JOINT_G_TIM, JOINT_G_CHANNEL);
#endif
}

void servo_stop_all(void)
{
  HAL_TIM_PWM_Stop(&JOINT_A_TIM, JOINT_A_CHANNEL);
  HAL_TIM_PWM_Stop(&JOINT_B_TIM, JOINT_B_CHANNEL);
  HAL_TIM_PWM_Stop(&JOINT_C_TIM, JOINT_C_CHANNEL);
  HAL_TIM_PWM_Stop(&JOINT_G_TIM, JOINT_G_CHANNEL);
  HAL_GPIO_WritePin(EN_5V_GPIO_Port, EN_5V_Pin, GPIO_PIN_RESET);
}

void servo_init_single(JointId id, uint32_t initial_us)
{
  TIM_HandleTypeDef *tim;
  uint32_t channel;

  switch (id) {
    case JOINT_A:
      tim = &JOINT_A_TIM;
      channel = JOINT_A_CHANNEL;
      break;
    case JOINT_B:
      tim = &JOINT_B_TIM;
      channel = JOINT_B_CHANNEL;
      break;
    case JOINT_C:
      tim = &JOINT_C_TIM;
      channel = JOINT_C_CHANNEL;
      break;
    case JOINT_G:
      tim = &JOINT_G_TIM;
      channel = JOINT_G_CHANNEL;
      break;
    default:
      servo_stop_all();
      return;
  }

  servo_stop_all();
  s_tick_hz[id] = pwm_config_50hz(tim);
  float initial_deg =
      (static_cast<float>(initial_us) - SERVO_MIN_US) * 180.0f /
      (SERVO_MAX_US - SERVO_MIN_US);
  s_ch[id].angle = initial_deg;
  s_ch[id].target = initial_deg;
  uint32_t ccr = static_cast<uint32_t>(
      ((uint64_t)initial_us * s_tick_hz[id] + 500000ULL) / 1000000ULL);
  __HAL_TIM_SET_COMPARE(tim, channel, ccr);
  HAL_GPIO_WritePin(EN_5V_GPIO_Port, EN_5V_Pin, GPIO_PIN_SET);
  HAL_TIM_PWM_Start(tim, channel);
}

/*
 * 只做 5V 使能 + PWM 配置 + 起振，不写任何角度。
 * 标定用：servo_init() 会把四路都打到装配原点，而 B/G 原点是 500us、
 * C 是 2500us，正好压在结构挡块上，一上电就可能顶死堵转。标定时用这个。
 */
void servo_init_no_home(void)
{
  /* 先给 5V 舵机电源上电，否则四路 PWM 有波形但舵机没电 */
  HAL_GPIO_WritePin(EN_5V_GPIO_Port, EN_5V_Pin, GPIO_PIN_SET);

  s_tick_hz[JOINT_A] = pwm_config_50hz(&JOINT_A_TIM);
  s_tick_hz[JOINT_B] = s_tick_hz[JOINT_A]; /* 同一个定时器 */
  s_tick_hz[JOINT_C] = pwm_config_50hz(&JOINT_C_TIM);
  s_tick_hz[JOINT_G] = s_tick_hz[JOINT_C];

  HAL_TIM_PWM_Start(&JOINT_A_TIM, JOINT_A_CHANNEL);
  HAL_TIM_PWM_Start(&JOINT_B_TIM, JOINT_B_CHANNEL);
  HAL_TIM_PWM_Start(&JOINT_C_TIM, JOINT_C_CHANNEL);

#if !POT_ENABLE
  /* PA2 被配成 ADC 输入时不能输出 PWM，否则往模拟脚上灌数字电平 */
  HAL_TIM_PWM_Start(&JOINT_G_TIM, JOINT_G_CHANNEL);
#endif
}

void servo_write_deg(JointId id, float deg)
{
  if (deg < 0.0f)
    deg = 0.0f;
  if (deg > 180.0f)
    deg = 180.0f;

  uint32_t us = servo_calibrated_pulse_us(id, deg);
  pwm_write_us(id, us);
}

void servo_sync_angle(JointId id, float deg)
{
  if (deg < 0.0f)
    deg = 0.0f;
  if (deg > 180.0f)
    deg = 180.0f;

  s_ch[id].angle = deg;
  s_ch[id].target = deg;
  servo_write_deg(id, deg);
}

void servo_set_target(JointId id, float deg)
{
  if (deg < 0.0f)
    deg = 0.0f;
  if (deg > 180.0f)
    deg = 180.0f;
  s_ch[id].target = deg;
}

void servo_set_speed(JointId id, float deg_per_s)
{
  if (deg_per_s < MIN_SPEED_DPS)
    deg_per_s = MIN_SPEED_DPS;
  s_ch[id].speed = deg_per_s;
}

float servo_get_angle(JointId id)
{
  return s_ch[id].angle;
}

float servo_get_target(JointId id)
{
  return s_ch[id].target;
}

bool servo_in_position(JointId id)
{
  return fabsf(s_ch[id].target - s_ch[id].angle) < 0.05f;
}

bool servo_set_targets(float a, float b, float c, float g)
{
  if (!alg_check_angles(a, b, c))
    return false;
  if (!isfinite(g) || g < LIMIT_G_MIN || g > LIMIT_G_MAX)
    return false;

  servo_set_target(JOINT_A, a);
  servo_set_target(JOINT_B, b);
  servo_set_target(JOINT_C, c);
  servo_set_target(JOINT_G, g);
  return true;
}

void servo_home(void)
{
  servo_set_target(JOINT_A, ORIGIN_A);
  servo_set_target(JOINT_B, ORIGIN_B);
  servo_set_target(JOINT_C, ORIGIN_C);
  servo_set_target(JOINT_G, ORIGIN_G);
}

/*
 * 恒速逼近：每 5ms 按 speed*dt 走一步，到点即停。
 * 比原教程的「每 15ms 固定走 1°」多一个可调速度，但同样是匀速无加减速。
 * 想做梯形速度，把这里换成先加速到 speed 再减速即可，接口不用动。
 */
void servo_task(void)
{
  static uint32_t last_ms = 0;
  uint32_t now = HAL_GetTick();

  if (last_ms == 0U) {
    last_ms = now;
    return;
  }
  uint32_t elapsed = now - last_ms;
  if (elapsed < SERVO_TICK_MS) {
    return;
  }
  last_ms = now;

  float dt = (float)elapsed / 1000.0f;

  for (int i = 0; i < SERVO_NUM; i++) {
    ServoChannel *ch = &s_ch[i];
    float diff = ch->target - ch->angle;

    if (diff == 0.0f) {
      continue;
    }

#if POT_ENABLE
    if (static_cast<JointId>(i) == JOINT_G) {
      continue; /* G 轴的 PA2 被 ADC 占用 */
    }
#endif

    float step = ch->speed * dt;
    if (fabsf(diff) <= step) {
      ch->angle = ch->target;
    } else {
      ch->angle += (diff > 0.0f) ? step : -step;
    }
    servo_write_deg(static_cast<JointId>(i), ch->angle);
  }
}
