"""
em_alg.cpp 的 Python 镜像，只用于在 PC 上试数。

这台机器上没装 host gcc，kin_test.cpp 跑不起来，所以把正解/逆解照抄一份到
Python，方便改参数、打印中间量。C 代码是准的，这里改了 C 记得同步。

用法：
    python tools/kin_check.py
    python tools/kin_check.py --trace
"""

import math
import sys

# 与 em_alg.cpp 一致的常数，单位 mm / 度
L_BC = 135.0
L_CD = 145.0
BASE_Y = 65.5
OFFSET_X = 67.0
ANG_B0 = 69.0
ANG_C0 = 96.5
ANG_D0 = 21.0
ANG_E0 = 111.0
GRIP_LEN = 112.0

REDUCE_A = 72.0 / 28.0
REDUCE_G = 22.0 / 17.0

SERVO_MIN_US = 500
SERVO_MAX_US = 2500
SERVO_GUARD_A_US = 100
CAL_A_FORWARD_US = 2160.0
CAL_B_MIN_US = 800.0
CAL_B_MAX_US = 1500.0
CAL_B_RESET_US = 900.0
CAL_B_RESET_ARM_DEG = 90.0
CAL_B_MAX_ARM_DEG = 37.0
CAL_C_MIN_US = 1800.0
CAL_C_MAX_US = 2400.0
CAL_C_2000_DOWN_DEG = 31.0
CAL_C_HORIZONTAL_US = 2300.0

NOMINAL_US_PER_DEG = (SERVO_MAX_US - SERVO_MIN_US) / 180.0
A_CAL_MAX_DEG = 90.0 + (
    SERVO_MAX_US - SERVO_GUARD_A_US - CAL_A_FORWARD_US
) / NOMINAL_US_PER_DEG

B_CAL_RESET_DEG = ANG_E0 - CAL_B_RESET_ARM_DEG
B_CAL_MAX_DEG = ANG_E0 - CAL_B_MAX_ARM_DEG
B_CAL_US_PER_DEG = (
    CAL_B_MAX_US - CAL_B_RESET_US
) / (B_CAL_MAX_DEG - B_CAL_RESET_DEG)
B_CAL_MIN_DEG = (
    B_CAL_RESET_DEG
    + (CAL_B_MIN_US - CAL_B_RESET_US) / B_CAL_US_PER_DEG
)

C_CAL_HORIZONTAL_DEG = 90.0 + ANG_C0 - ANG_D0
C_CAL_DOWN31_DEG = C_CAL_HORIZONTAL_DEG - CAL_C_2000_DOWN_DEG
C_CAL_US_PER_DEG = (
    CAL_C_HORIZONTAL_US - 2000.0
) / (C_CAL_HORIZONTAL_DEG - C_CAL_DOWN31_DEG)
C_CAL_MIN_DEG = (
    C_CAL_HORIZONTAL_DEG
    + (CAL_C_MIN_US - CAL_C_HORIZONTAL_US) / C_CAL_US_PER_DEG
)
C_CAL_MAX_DEG = (
    C_CAL_HORIZONTAL_DEG
    + (CAL_C_MAX_US - CAL_C_HORIZONTAL_US) / C_CAL_US_PER_DEG
)

LIMIT_A_MIN, LIMIT_A_MAX = 0.0, A_CAL_MAX_DEG / REDUCE_A
LIMIT_B_MIN, LIMIT_B_MAX = B_CAL_MIN_DEG, B_CAL_MAX_DEG
LIMIT_G_MIN, LIMIT_G_MAX = 0.0, 48.5


def rad(d):
    return d * math.pi / 180.0


def deg(r):
    return r * 180.0 / math.pi


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def sign(v):
    return 1.0 if v > 0 else (-1.0 if v < 0 else 0.0)


def limit_c_min(b):
    return max(140.0 - b, C_CAL_MIN_DEG)


def limit_c_max(b):
    return min(196.0 - b, 180.0, C_CAL_MAX_DEG)


def forward(as_, bs, cs):
    b = bs
    c = bs + cs - ANG_C0
    span = -(L_BC * math.cos(rad(ANG_E0 - b))
             + L_CD * math.sin(rad(c - b + ANG_D0))
             + OFFSET_X)
    phi = (90.0 - as_) / REDUCE_A
    return (math.cos(rad(phi)) * span,
            BASE_Y + L_BC * math.sin(rad(ANG_E0 - b)) - L_CD * math.cos(rad(c - b + ANG_D0)),
            -math.sin(rad(phi)) * span)


def inverse(x, y, z, trace=False):
    r = math.sqrt(x * x + z * z)
    sx = sign(x)
    l1 = -sx * r - OFFSET_X
    l2 = y - BASE_Y
    l3 = math.sqrt(l1 * l1 + l2 * l2)

    if trace:
        print(f"  r={r:.3f} sx={sx:+.0f} l1={l1:.3f} l2={l2:.3f} l3={l3:.3f}")

    if l3 > (L_BC + L_CD) or l3 < abs(L_CD - L_BC) or l3 < 1e-3:
        return None

    cosb = (L_BC * L_BC + l1 * l1 + l2 * l2 - L_CD * L_CD) / (2.0 * L_BC * l3)
    beta = deg(math.acos(clamp(cosb, -1.0, 1.0)))
    alpha = deg(math.atan2(l2, l1))
    b_deg = 180.0 - ANG_B0 - beta - alpha

    cosc = (L_CD * L_CD + L_BC * L_BC - l1 * l1 - l2 * l2) / (2.0 * L_CD * L_BC)
    c_deg = deg(math.acos(clamp(cosc, -1.0, 1.0)))

    a_servo = 90.0 - deg(math.atan2(z, -x)) * REDUCE_A
    c_servo = ANG_C0 - b_deg + c_deg

    if trace:
        print(f"  beta={beta:.3f} alpha={alpha:.3f} b={b_deg:.3f} c={c_deg:.3f}")
        print(f"  As={a_servo:.3f} Bs={b_deg:.3f} Cs={c_servo:.3f}")

    if not check_angles(a_servo, b_deg, c_servo):
        return None
    return (a_servo, b_deg, c_servo)


def check_angles(as_, bs, cs):
    if not (0.0 <= as_ <= 180.0):
        return False
    if not (LIMIT_B_MIN <= bs <= LIMIT_B_MAX):
        return False
    if not (limit_c_min(bs) <= cs <= limit_c_max(bs)):
        return False
    if not (LIMIT_A_MIN <= as_ / REDUCE_A <= LIMIT_A_MAX):
        return False
    return True


def gripper_open_mm(gs):
    return GRIP_LEN * math.sin(rad(clamp(gs, LIMIT_G_MIN, LIMIT_G_MAX) / REDUCE_G))


def main():
    trace = "--trace" in sys.argv
    fails = 0

    print("[正解] As=90 Bs=40 Cs=130")
    x, y, z = forward(90.0, 40.0, 130.0)
    for name, got, want in (("X", x, -228.998), ("Y", y, 108.943), ("Z", z, 0.0)):
        err = abs(got - want)
        ok = err <= 0.01
        fails += not ok
        print(f"  {name:<2} {got:9.3f}  expect {want:9.3f}  err {err:6.3f}  {'OK' if ok else 'FAIL'}")

    print("[逆解] X=-230 Y=110 Z=0")
    res = inverse(-230.0, 110.0, 0.0, trace)
    if res is None:
        print("  unreachable")
        fails += 1
    else:
        for name, got, want in (("As", res[0], 90.0), ("Bs", res[1], 40.092), ("Cs", res[2], 130.546)):
            err = abs(got - want)
            ok = err <= 0.01
            fails += not ok
            print(f"  {name:<2} {got:9.3f}  expect {want:9.3f}  err {err:6.3f}  {'OK' if ok else 'FAIL'}")

    print("[往返] 正解(逆解(p)) == p")
    pts = [(-230.0, 110.0, 0.0), (-230.0, 80.0, 100.0),
           (-150.0, 120.0, 80.0), (-260.0, 80.0, 20.0)]
    for i, p in enumerate(pts):
        r = inverse(*p)
        if r is None:
            print(f"  p{i} unreachable")
            fails += 1
            continue
        back = forward(*r)
        e = sum(abs(a - b) for a, b in zip(back, p))
        print(f"  p{i} -> As={r[0]:6.2f} Bs={r[1]:6.2f} Cs={r[2]:7.2f}"
              f"  back=({back[0]:7.2f},{back[1]:7.2f},{back[2]:7.2f})  err={e:.3f}"
              f"  {'OK' if e < 0.5 else 'FAIL'}")
        fails += e >= 0.5

    print("[限位] C 轴随 B 变化")
    for b in (15.0, 21.0, 40.0, 56.0, 74.0):
        print(f"  Bs={b:5.1f} -> Cs in [{limit_c_min(b):6.1f}, {limit_c_max(b):6.1f}]")

    print(f"[夹爪] Gs=15 -> 开口 {gripper_open_mm(15.0):.1f} mm")

    print("\n%s (%d failures)" % ("ALL PASS" if fails == 0 else "SOME FAILED", fails))
    return 0 if fails == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
