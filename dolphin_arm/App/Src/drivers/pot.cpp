#include "drivers/pot.hpp"
#include "main.h"
#include <stdio.h>

#if POT_ENABLE

extern "C" ADC_HandleTypeDef hadc1;

/*
 * 电位器读取。
 *
 * 注意：本工程链接 --specs=nano.specs，printf 不带浮点格式化，
 * 打 %f 会输出空白。所以这里统一用整数（放大 100 倍）输出。
 */

static uint32_t s_last_ms;

/*
 * 下面三个是全局的，方便在调试器里 Watch：
 *   g_pot_raw   ADC 原始值 0~4095
 *   g_pot_mv    滑臂电压 mV
 *   g_pot_deg   换算后的角度（0~260°）
 * 每 50ms 更新一次。
 */
volatile int32_t g_pot_raw = -1;
volatile int32_t g_pot_mv = -1;
volatile int32_t g_pot_deg = -1; /* 角度 ×100，例如 13000 = 130.00° */

void pot_init(void)
{
  /* 校准一次 ADC（H7 需要，否则读数偏移很大） */
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
  s_last_ms = HAL_GetTick();
}

int32_t pot_read_raw(void)
{
  /*
   * CubeMX 配的是单次转换（ContinuousConvMode = DISABLE），
   * 所以每读一次都要重新启动转换，否则 DR 寄存器会一直停在上一次的值。
   */
  if (HAL_ADC_Start(&hadc1) != HAL_OK) {
    return -1;
  }
  if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) {
    HAL_ADC_Stop(&hadc1);
    return -1;
  }
  int32_t v = (int32_t)HAL_ADC_GetValue(&hadc1);
  HAL_ADC_Stop(&hadc1);
  return v;
}

float pot_raw_to_mv(int32_t raw)
{
  if (raw < 0) {
    return -1.0f;
  }
  /* 引脚电压 × 分压比 = 滑臂电压 */
  return ((float)raw / POT_ADC_MAX) * POT_VREF_MV * POT_DIVIDER_RATIO;
}

float pot_raw_to_deg(int32_t raw)
{
  if (raw < 0) {
    return -1.0f;
  }

  float span = POT_ADC_AT_MAX - POT_ADC_AT_MIN;
  if (span < 1.0f) {
    return -1.0f; /* 标定参数没填好 */
  }

  float deg = ((float)raw - POT_ADC_AT_MIN) * POT_TRAVEL_DEG / span;

  /* 超出标定范围就夹住，避免串口画出离谱的尖峰 */
  if (deg < 0.0f)
    deg = 0.0f;
  if (deg > POT_TRAVEL_DEG)
    deg = POT_TRAVEL_DEG;
  return deg;
}

void pot_task(void)
{
  uint32_t now = HAL_GetTick();

  if ((now - s_last_ms) < 50U) { /* 20Hz 输出，Serial Plot 够用 */
    return;
  }
  s_last_ms = now;

  int32_t raw = pot_read_raw();

  if (raw < 0) {
    g_pot_raw = -1;
    g_pot_mv = -1;
    g_pot_deg = -1;
    printf("raw:-1,mv:-1,deg:-1\r\n");
    return;
  }

  float deg = pot_raw_to_deg(raw);
  float mv = pot_raw_to_mv(raw);

  /* 存到全局，供调试器 Watch */
  g_pot_raw = raw;
  g_pot_mv = (int32_t)(mv + 0.5f);
  g_pot_deg = (int32_t)(deg * 100.0f + 0.5f);

  /*
   * 用整数打印（放大 100 倍），避开 nano.specs 没有 %f 的问题。
   * Serial Plot 的格式：纯数字列，逗号或空格分隔。
   * 输出 "raw,mv,deg_x100" 三列：原始值、电压(mV)、角度(度×100)。
   */
  printf("%ld,%ld,%ld\r\n", (long)g_pot_raw, (long)g_pot_mv, (long)g_pot_deg);
}

#else /* POT_ENABLE == 0 */

void pot_init(void)
{
}
int32_t pot_read_raw(void)
{
  return -1;
}

float pot_raw_to_mv(int32_t raw)
{
  (void)raw;
  return -1.0f;
}

float pot_raw_to_deg(int32_t raw)
{
  (void)raw;
  return -1.0f;
}

void pot_task(void)
{
}

#endif /* POT_ENABLE */
