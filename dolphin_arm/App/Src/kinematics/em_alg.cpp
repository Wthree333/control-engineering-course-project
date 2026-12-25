#include "kinematics/em_alg.hpp"
#include "config/em_config.hpp"
#include <math.h>

constexpr float deg2rad(float degrees)
{
  return degrees * 0.017453292519943295f;
}

constexpr float rad2deg(float radians)
{
  return radians * 57.29577951308232f;
}

static float clampf(float v, float lo, float hi)
{
  if (v < lo)
    return lo;
  if (v > hi)
    return hi;
  return v;
}

float alg_joint_a(float as)
{
  return as / REDUCE_A;
}

float alg_joint_c(float bs, float cs)
{
  return bs + cs - ANG_C0;
}

bool alg_forward(float as, float bs, float cs, ArmVec3 *out)
{
  if (out == nullptr) {
    return false;
  }

  float shoulder_deg = bs;
  float elbow_deg = bs + cs - ANG_C0;

  /* 臂展方向上的投影，负值表示朝 -X 伸出 */
  float span = -(L_BC * cosf(deg2rad(ANG_E0 - shoulder_deg)) +
                 L_CD * sinf(deg2rad(elbow_deg - shoulder_deg + ANG_D0)) + OFFSET_X);

  float phi = (90.0f - as) / REDUCE_A;

  out->x = cosf(deg2rad(phi)) * span;
  out->y = BASE_Y + L_BC * sinf(deg2rad(ANG_E0 - shoulder_deg)) -
           L_CD * cosf(deg2rad(elbow_deg - shoulder_deg + ANG_D0));
  out->z = -sinf(deg2rad(phi)) * span;
  return true;
}

bool alg_inverse(float x, float y, float z, float *as, float *bs, float *cs)
{
  if (as == nullptr || bs == nullptr || cs == nullptr) {
    return false;
  }

  float r = sqrtf(x * x + z * z);
  float sx = (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f);

  /* 平面内的水平/竖直分量，符号约定见文档 */
  float l1 = -sx * r - OFFSET_X;
  float l2 = y - BASE_Y;
  float l3 = sqrtf(l1 * l1 + l2 * l2);

  /* 三角形不等式：够不着或太近都判不可达 */
  if (l3 > (L_BC + L_CD) || l3 < fabsf(L_CD - L_BC) || l3 < 1e-3f) {
    return false;
  }

  float beta = rad2deg(acosf((L_BC * L_BC + l1 * l1 + l2 * l2 - L_CD * L_CD) / (2.0f * L_BC * l3)));
  float alpha = rad2deg(atan2f(l2, l1));
  float b_deg = 180.0f - ANG_B0 - beta - alpha;

  float c_deg =
      rad2deg(acosf((L_CD * L_CD + L_BC * L_BC - l1 * l1 - l2 * l2) / (2.0f * L_CD * L_BC)));

  float a_servo = 90.0f - rad2deg(atan2f(z, -x)) * REDUCE_A;
  float c_servo = ANG_C0 - b_deg + c_deg;

  if (!alg_check_angles(a_servo, b_deg, c_servo)) {
    return false;
  }

  *as = a_servo;
  *bs = b_deg;
  *cs = c_servo;
  return true;
}

bool alg_check_angles(float as, float bs, float cs)
{
  if (!isfinite(as) || !isfinite(bs) || !isfinite(cs))
    return false;
  if (as < 0.0f || as > 180.0f) {
    return false;
  }
  if (bs < LIMIT_B_MIN || bs > LIMIT_B_MAX) {
    return false;
  }
  if (cs < limit_c_min(bs) || cs > limit_c_max(bs)) {
    return false;
  }
  /* A 轴关节角范围 0~70，对应舵机 0~180 */
  if (alg_joint_a(as) < LIMIT_A_MIN || alg_joint_a(as) > LIMIT_A_MAX) {
    return false;
  }
  return true;
}

bool alg_check_reachable(float x, float y, float z)
{
  float as, bs, cs;
  return alg_inverse(x, y, z, &as, &bs, &cs);
}

float alg_gripper_open_mm(float gs)
{
  float g = clampf(gs, LIMIT_G_MIN, LIMIT_G_MAX) / REDUCE_G;
  return GRIP_LEN * sinf(deg2rad(g));
}

float alg_gripper_servo_deg(float open_mm)
{
  float ratio = clampf(open_mm, 0.0f, GRIP_LEN) / GRIP_LEN;
  return REDUCE_G * rad2deg(asinf(ratio));
}
