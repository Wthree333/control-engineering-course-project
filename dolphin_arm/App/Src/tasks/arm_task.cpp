#include "tasks/arm_task.h"
#include "config/modes.hpp"
#include "controllers/manual.hpp"
#include "controllers/serial_command.hpp"
#include "drivers/servo.hpp"
#include "drivers/buzzer.hpp"
#include "controllers/servo_sweep.hpp"
#include "controllers/servo_test.hpp"
#include "controllers/servo_home.hpp"
#include "controllers/servo_calib.hpp"
#include "drivers/pot.hpp"
#include "main.h"

#if SERVO_MODE == 11
static uint32_t s_fixed_pulse_start_ms;
static bool s_fixed_pulse_stopped;
#endif

void arm_task_init()
{
  buzzer_init();
#if SERVO_MODE == 0
  /* 安全停机：先停四路 PWM，再关闭舵机 5V。 */
  servo_stop_all();
#elif SERVO_MODE == 11
  /* 只启动一个轴并直接从复位脉宽开始；其余三轴无 PWM。 */
  servo_set_output_guard(false);
  servo_init_single(
      SERVO_FIXED_PULSE_JOINT,
      static_cast<uint32_t>(SERVO_FIXED_PULSE_US));
  s_fixed_pulse_start_ms = HAL_GetTick();
  s_fixed_pulse_stopped = false;
#elif SERVO_MODE == 6 || SERVO_MODE == 7 || SERVO_MODE == 8
  manual_init();
#elif SERVO_MODE == 9 || SERVO_MODE == 10
  /* 上电保持装配原点，丢弃初始化期间的输入。 */
  servo_init();
  serial_command_init();
#elif SERVO_MODE == 5
  /* 空载全行程扫描：必须关掉安全窗，否则测不到真实的 0°/180° 边界 */
  servo_set_output_guard(false);
  servo_init_no_home();
  servo_sweep_init();
#elif SERVO_MODE == 4
  /* 设置装配原点：逐个把四轴移到各自原点并保持，在这个姿态下压舵盘。
     压舵盘必须真的到 500/2500，所以先关掉输出安全窗。 */
  servo_set_output_guard(false);
  servo_init();
  servo_home_init(HOME_SPEED_DPS); /* 30°/s，慢速，方便观察 */
#elif SERVO_MODE == 3
  /* 电位器模式：舵机保持中点不动（不堵转），只读 ADC 打串口 */
  servo_init_no_home();
  for (int i = 0; i < SERVO_NUM; i++) {
    servo_set_target(static_cast<JointId>(i), 90.0f); /* 全部 1500us 中点 */
  }
  pot_init();
#elif SERVO_MODE == 2
  /* 标定模式：只启动当前轴，其余三轴无 PWM。
     标定要量真实端点，关掉输出安全窗。 */
  servo_set_output_guard(false);
  servo_init_single(SERVO_TEST_JOINT, 1500U);
  servo_calib_init(SERVO_TEST_JOINT, CALIB_SPEED_DPS);
#else
  servo_init(); /* 使能 5V、四路 PWM 起振、机械臂停在装配原点 */
#if SERVO_MODE == 1
  /* 四轴依次自检：静置 3s -> A -> B -> C -> G，每个关节扫一遍行程再换下一个。
     行程由 em_config 的限位自动算。一次只动一个关节（5V 那路只有 2A）。 */
  servo_selftest_init(SELFTEST_SPEED_DPS);
#endif
#endif
  buzzer_play_boot_success();
}

void arm_task_run()
{
#if SERVO_MODE == 11
  if (SERVO_FIXED_PULSE_HOLD_MS > 0U && !s_fixed_pulse_stopped &&
      (HAL_GetTick() - s_fixed_pulse_start_ms) >= SERVO_FIXED_PULSE_HOLD_MS) {
    servo_stop_all();
    s_fixed_pulse_stopped = true;
  }
#endif
#if SERVO_MODE != 0
  servo_task(); /* 5ms 一步的恒速插补 */
#endif
#if SERVO_MODE == 9 || SERVO_MODE == 10
  serial_command_task();
#elif SERVO_MODE == 7
  g_test_task();
#elif SERVO_MODE == 6
  manual_task();
#elif SERVO_MODE == 5
  servo_sweep_task();
#elif SERVO_MODE == 4
  servo_home_task();
#elif SERVO_MODE == 3
  pot_task();
#elif SERVO_MODE == 2
  servo_calib_task();
#elif SERVO_MODE == 1
  servo_selftest_task();
#endif
}
