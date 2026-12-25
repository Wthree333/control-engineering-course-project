#pragma once

/*
 * 海豚机械臂（Dolphin Arm）板级配置
 * 目标板：达妙 DM-MC-Board02（STM32H723VGT6）
 *
 * 舵机接口来自板载 4 路 PWM 排针，每路三针：信号 / 5V / GND
 *   排针1  PE9   TIM1_CH1
 *   排针2  PE13  TIM1_CH3
 *   排针3  PA0   TIM2_CH1
 *   排针4  PA2   TIM2_CH3
 *
 * 5V 是可控输出，必须把 PC15 拉高才有电（旁边 LED 会亮）。
 */

constexpr auto SERVO_NUM = 4;

/* 关节索引，顺序即数组下标 */
enum JointId {
  JOINT_A = 0, /* 底座旋转，经 72:28 同步带减速 */
  JOINT_B,     /* 大臂 */
  JOINT_C,     /* 小臂 */
  JOINT_G      /* 夹爪 */
};

// PWM 脉宽（µs）。各轴正方向为脉宽增大方向。
// A 从正前方转向 +Z，B 增大时大臂与水平线夹角减小，
// C 增大时肘部夹角增大，G 增大时夹爪张开。
constexpr auto SERVO_MIN_US = 500;
constexpr auto SERVO_MAX_US = 2500;

/*
 * 输出安全窗：在实际机械脉宽边界之外再留 GUARD_US 的余量。
 * B/C 已有逐轴实测边界，边界本身即限位，因此 GUARD 设 0；
 * A 尚未测两端机械限位，继续保留 100us；G 闭合位不能用窗。
 */
constexpr auto SERVO_GUARD_A_US = 100;
constexpr auto SERVO_GUARD_B_US = 0;
constexpr auto SERVO_GUARD_C_US = 0;
constexpr auto SERVO_GUARD_G_US = 0;

/* 插补周期与默认角速度 */
constexpr auto SERVO_TICK_MS = 5;
constexpr auto SERVO_DEF_SPEED = 60.0f; /* deg/s，原教程是 15ms 走 1° ≈ 66.7 deg/s */

/* 同步带/齿轮减速比：舵机角 = 关节角 * REDUCE_x */
constexpr auto REDUCE_A = (72.0f / 28.0f); /* 底座，减速 */
constexpr auto REDUCE_G = (22.0f / 17.0f); /* 夹爪，增速 */

/* 逐轴机械标定实测值。 */
constexpr auto CAL_A_FORWARD_US = 2160.0f;
constexpr auto CAL_A_FORWARD_DEG = 90.0f;

/*
 * B 轴（大臂，新换舵机）逐轴机械标定记录。
 * 800~1500us 为机械可用范围，800us 是后限位，900us 是大臂竖直向上的复位点。
 * 两个已测基准：900us -> 90°（竖直向上）；1500us -> 约 37°。
 */
constexpr auto CAL_B_MIN_US = 800.0f;
constexpr auto CAL_B_MAX_US = 1500.0f;
constexpr auto CAL_B_RESET_US = 900.0f;
constexpr auto CAL_B_RESET_ARM_DEG = 90.0f;
constexpr auto CAL_B_MAX_ARM_DEG = 37.0f;

/*
 * C 轴（小臂）逐轴机械标定记录：机械可用范围约 1800~2400us。
 * 已测基准：2000us -> 小臂向下约 31°；2300us -> 小臂水平。
 */
constexpr auto CAL_C_MIN_US = 1800.0f;
constexpr auto CAL_C_MAX_US = 2400.0f;
constexpr auto CAL_C_2000_DOWN_DEG = 31.0f;
constexpr auto CAL_C_HORIZONTAL_US = 2300.0f;

/* 连杆与安装常数，全部来自运动学文档，单位 mm / 度 */
constexpr auto L_BC = 135.0f;    /* B-C 连杆 */
constexpr auto L_CD = 145.0f;    /* C-D 连杆 */
constexpr auto BASE_Y = 65.5f;   /* B 轴相对坐标原点的高度 */
constexpr auto OFFSET_X = 67.0f; /* 夹爪中心相对腕点的前伸量 */
constexpr auto ANG_B0 = 69.0f;   /* B 轴极限位置与水平线夹角 */
constexpr auto ANG_C0 = 96.5f;   /* ∠C = ∠Bs + ∠Cs - 96.5 */
constexpr auto ANG_D0 = 21.0f;
constexpr auto ANG_E0 = 111.0f;
constexpr auto GRIP_LEN = 112.0f;

/* 统一标称斜率和逐轴实测映射。 */
constexpr float SERVO_NOMINAL_US_PER_DEG =
    (float)(SERVO_MAX_US - SERVO_MIN_US) / 180.0f;

/*
 * A 只有正前方一个实测锚点（逻辑 90° -> 2160us），其余按舵机标称斜率
 * 2000us/180° 推算。高脉冲端仍保留 100us 安全窗。
 */
constexpr float A_CAL_MAX_DEG =
    90.0f + ((float)SERVO_MAX_US - SERVO_GUARD_A_US - CAL_A_FORWARD_US) /
                   SERVO_NOMINAL_US_PER_DEG;

/*
 * B 两个实测点：
 *   900us -> 大臂相对水平 90° -> 运动学 B = ANG_E0 - 90 = 21°
 *  1500us -> 大臂相对水平 37° -> 运动学 B = ANG_E0 - 37 = 74°
 */
constexpr float B_CAL_RESET_DEG = ANG_E0 - CAL_B_RESET_ARM_DEG;
constexpr float B_CAL_MAX_DEG = ANG_E0 - CAL_B_MAX_ARM_DEG;
constexpr float B_CAL_US_PER_DEG =
    (CAL_B_MAX_US - CAL_B_RESET_US) / (B_CAL_MAX_DEG - B_CAL_RESET_DEG);
constexpr float B_CAL_MIN_DEG =
    B_CAL_RESET_DEG + (CAL_B_MIN_US - CAL_B_RESET_US) / B_CAL_US_PER_DEG;

/*
 * C 两个实测点：
 *  2300us -> 小臂水平，运动学 C = 90 + ANG_C0 - ANG_D0 = 165.5°
 *  2000us -> 小臂从水平向下 31°，即运动学 C = 134.5°
 */
constexpr float C_CAL_HORIZONTAL_DEG = 90.0f + ANG_C0 - ANG_D0;
constexpr float C_CAL_DOWN31_DEG = C_CAL_HORIZONTAL_DEG - CAL_C_2000_DOWN_DEG;
constexpr float C_CAL_US_PER_DEG =
    (CAL_C_HORIZONTAL_US - 2000.0f) /
    (C_CAL_HORIZONTAL_DEG - C_CAL_DOWN31_DEG);
constexpr float C_CAL_MIN_DEG =
    C_CAL_HORIZONTAL_DEG + (CAL_C_MIN_US - CAL_C_HORIZONTAL_US) / C_CAL_US_PER_DEG;
constexpr float C_CAL_MAX_DEG =
    C_CAL_HORIZONTAL_DEG + (CAL_C_MAX_US - CAL_C_HORIZONTAL_US) / C_CAL_US_PER_DEG;

/* 复位姿态：A=30°，B 竖直，C 到实测最低点；G 沿用原装配原点。 */
constexpr auto ORIGIN_A = 30.0f;
constexpr auto ORIGIN_B = B_CAL_RESET_DEG;
constexpr auto ORIGIN_C = C_CAL_MIN_DEG;
constexpr auto ORIGIN_G = 0.0f;

constexpr float joint_origin(JointId id)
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

/* 关节限位同时受运动学结构和实测脉宽范围约束。 */
constexpr auto LIMIT_A_MIN = 0.0f;
constexpr auto LIMIT_A_MAX = A_CAL_MAX_DEG / REDUCE_A;
constexpr auto LIMIT_B_MIN = B_CAL_MIN_DEG;
constexpr auto LIMIT_B_MAX = B_CAL_MAX_DEG;
constexpr auto LIMIT_G_MIN = 0.0f;
constexpr auto LIMIT_G_MAX = 48.5f;

/* C 轴限位随 B 变化：旧结构约束与实测 1800~2400us 范围取交集。 */
constexpr auto LIMIT_BC_SUM_MIN = 140.0f;
constexpr auto LIMIT_BC_SUM_MAX = 196.0f;
constexpr float limit_c_min(float b)
{
  const float geometric = LIMIT_BC_SUM_MIN - b;
  return geometric > C_CAL_MIN_DEG ? geometric : C_CAL_MIN_DEG;
}
constexpr float limit_c_max(float b)
{
  const float sum_limit = LIMIT_BC_SUM_MAX - b;
  const float geometric = sum_limit < 180.0f ? sum_limit : 180.0f;
  return geometric < C_CAL_MAX_DEG ? geometric : C_CAL_MAX_DEG;
}

/* 运动学逻辑角 -> 标定后的原始脉宽（us）。 */
constexpr float servo_model_deg_to_us(JointId id, float deg)
{
  switch (id) {
    case JOINT_A:
      return CAL_A_FORWARD_US + (deg - CAL_A_FORWARD_DEG) * SERVO_NOMINAL_US_PER_DEG;
    case JOINT_B:
      return CAL_B_RESET_US + (deg - B_CAL_RESET_DEG) * B_CAL_US_PER_DEG;
    case JOINT_C:
      return CAL_C_HORIZONTAL_US + (deg - C_CAL_HORIZONTAL_DEG) * C_CAL_US_PER_DEG;
    case JOINT_G:
    default:
      return (float)SERVO_MIN_US + deg * SERVO_NOMINAL_US_PER_DEG;
  }
}

constexpr bool pulse_is_close(float actual, float expected)
{
  const float diff = actual - expected;
  return diff > -0.01f && diff < 0.01f;
}
static_assert(pulse_is_close(servo_model_deg_to_us(JOINT_A, CAL_A_FORWARD_DEG), 2160.0f));
static_assert(pulse_is_close(servo_model_deg_to_us(JOINT_B, B_CAL_RESET_DEG), 900.0f));
static_assert(pulse_is_close(servo_model_deg_to_us(JOINT_B, B_CAL_MAX_DEG), 1500.0f));
static_assert(pulse_is_close(servo_model_deg_to_us(JOINT_C, C_CAL_HORIZONTAL_DEG), 2300.0f));
static_assert(pulse_is_close(servo_model_deg_to_us(JOINT_C, C_CAL_DOWN31_DEG), 2000.0f));

// 各模式指令速度（舵机度/秒），联动时以 PP_SPEED_MOVE_DPS 为长行程轴速度上限。
constexpr float HOME_SPEED_DPS = 30.0f;
constexpr float CALIB_SPEED_DPS = 60.0f;
constexpr float SELFTEST_SPEED_DPS = 120.0f;
constexpr float MIN_SPEED_DPS = 1.0f;
constexpr auto AXIS_TEST_SPEED_DPS = 30.0f;
constexpr auto MANUAL_SPEED_DPS = 15.0f;
constexpr auto G_TEST_SPEED_DPS = 20.0f;
constexpr auto SET_SPEED_DPS = 60.0f;
constexpr auto SWEEP_SPEED_DPS = 20.0f;
constexpr auto PP_SPEED_MOVE_DPS = 20.0f;
constexpr auto PP_SPEED_B_DPS = 5.0f;
constexpr auto PP_SPEED_GRIP_DPS = 40.0f;
