/*
 * 运动学 PC 端验算程序
 * 用 PC 的 g++ 编译运行，对照飞书「机械臂运动运算表格」的数值。
 *
 *   g++ -std=c++17 -O2 -o kin_test kin_test.cpp ../App/Src/kinematics/em_alg.cpp -I../App/Inc -lm
 *   ./kin_test
 *
 * 期望输出（表格里的两组数）：
 *   正解 As=90 Bs=40 Cs=130  ->  X=-228.998  Y=108.943  Z=0.000
 *   逆解 X=-230 Y=110 Z=0    ->  As=90.000  Bs=40.092  Cs=130.546
 */
#include <stdio.h>
#include <math.h>
#include "kinematics/em_alg.hpp"

static int check(const char *name, float got, float want, float tol)
{
  float err = fabsf(got - want);
  int ok = err <= tol;
  printf("  %-4s %9.3f  expect %9.3f  err %6.3f  %s\n", name, got, want, err, ok ? "OK" : "FAIL");
  return ok;
}

int main(void)
{
  int fails = 0;
  ArmVec3 p;

  printf("[正解] As=90 Bs=40 Cs=130\n");
  alg_forward(90.0f, 40.0f, 130.0f, &p);
  fails += !check("X", p.x, -228.998f, 0.01f);
  fails += !check("Y", p.y, 108.943f, 0.01f);
  fails += !check("Z", p.z, 0.000f, 0.01f);

  float as, bs, cs;
  printf("[逆解] X=-230 Y=110 Z=0\n");
  if (!alg_inverse(-230.0f, 110.0f, 0.0f, &as, &bs, &cs)) {
    printf("  inverse failed\n");
    fails++;
  } else {
    fails += !check("As", as, 90.000f, 0.01f);
    fails += !check("Bs", bs, 40.092f, 0.01f);
    fails += !check("Cs", cs, 130.546f, 0.01f);
  }

  printf("[往返] 正解(逆解(p)) == p\n");
  const float pts[4][3] = {
      {-230.0f, 110.0f, 0.0f},
      {-200.0f, 150.0f, -60.0f},
      {-150.0f, 120.0f, 80.0f},
      {-260.0f, 80.0f, 20.0f},
  };
  for (int i = 0; i < 4; i++) {
    if (!alg_inverse(pts[i][0], pts[i][1], pts[i][2], &as, &bs, &cs)) {
      printf("  point %d unreachable\n", i);
      fails++;
      continue;
    }
    alg_forward(as, bs, cs, &p);
    float e = fabsf(p.x - pts[i][0]) + fabsf(p.y - pts[i][1]) + fabsf(p.z - pts[i][2]);
    printf("  p%d -> As=%6.2f Bs=%6.2f Cs=%7.2f  back=(%7.2f,%7.2f,%7.2f)  err=%.3f %s\n", i, as,
           bs, cs, p.x, p.y, p.z, e, e < 0.5f ? "OK" : "FAIL");
    fails += (e >= 0.5f);
  }

  printf("[限位] C 轴随 B 变化\n");
  printf("  Bs=40  -> Cs in [%.1f, %.1f]\n", 140.0f - 40.0f, 196.0f - 40.0f);
  printf("  Cs=100 合法? %s\n", alg_check_angles(90.0f, 40.0f, 100.0f) ? "yes" : "no");
  printf("  Cs=170 合法? %s\n", alg_check_angles(90.0f, 40.0f, 170.0f) ? "yes" : "no");

  printf("[夹爪] Gs=15 -> 开口 %.1f mm\n", alg_gripper_open_mm(15.0f));

  printf("\n%s (%d failures)\n", fails == 0 ? "ALL PASS" : "SOME FAILED", fails);
  return fails == 0 ? 0 : 1;
}
