#include "drivers/buzzer.hpp"
#include "main.h"

extern "C" TIM_HandleTypeDef htim12;

namespace {
constexpr uint32_t BUZZER_TIMER_HZ = 1000000U;

void silence()
{
  __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
}

void tone(uint32_t frequency, uint32_t duration_ms)
{
  uint32_t period = BUZZER_TIMER_HZ / frequency;
  if (period < 4U)
    period = 4U;
  __HAL_TIM_SET_AUTORELOAD(&htim12, period - 1U);
  __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, period / 2U);
  __HAL_TIM_SET_COUNTER(&htim12, 0U);
  HAL_Delay(duration_ms);
}
}

void buzzer_init(void)
{
  silence();
  HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
}

void buzzer_play_boot_success(void)
{
  /* Ascending two-note cue: every reset after a successful flash plays this. */
  tone(1568U, 90U);
  silence();
  HAL_Delay(55U);
  tone(2093U, 150U);
  silence();
}
