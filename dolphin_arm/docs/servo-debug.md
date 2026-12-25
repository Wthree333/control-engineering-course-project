# 海豚机械臂 · 四轴舵机调试记录

- 日期：2026-12-02
- 工程：`dolphin_arm/`（达妙 DM-MC-Board02，STM32H723VGT6）
- 读者：VS Code 里的 Claude。先读第 0、4、5 节再动代码，第 2 节解释为什么这么改。

> 路径约定：下文路径相对工作区根目录 `E:\AAA_Tongji\课程\大三上\控工课设`。
> 如果 VS Code 打开的是 `dolphin_arm` 文件夹，把开头的 `dolphin_arm/` 去掉。

## 0. 现状

四路 PWM 在代码层面已经全部打通，包括之前被 ADC 占掉的 G 轴。脉宽映射保持 500~2500us 不动，新增按轴可配的输出安全窗。固件已编译通过，硬件还没验证。

```
build/Debug/dolphin_arm.elf   FLASH 38264 B / 1 MB
```

改动的文件：

```
dolphin_arm/App/Inc/em_config.h
dolphin_arm/App/Inc/servo.h
dolphin_arm/App/Src/servo.c
dolphin_arm/Core/Src/main.c
dolphin_arm/Core/Src/stm32h7xx_hal_msp.c
dolphin_arm/dolphin_arm.ioc
```

## 1. 构建与烧录

```powershell
$env:Path = "C:\ST\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin;C:\ST\STM32CubeCLT_1.22.0\CMake\bin;C:\ST\STM32CubeCLT_1.22.0\Ninja\bin;" + $env:Path
cd dolphin_arm
cmake --preset Debug        # 只有第一次需要
cmake --build build/Debug
```

烧录（OpenOCD + 正点原子 ATK-WLDBG，CMSIS-DAP 无线）：

```powershell
openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg ^
  -c "adapter speed 1000" ^
  -c "program build/Debug/dolphin_arm.elf verify reset exit"
```

VSCode 里 F5 编译 + 烧录 + 停在 `main`，Ctrl+Shift+B 只编译。

## 2. 故障与结论

### 症状

| 轴 | 现象 |
|---|---|
| A 底座 | 正常 |
| B 大臂 | 卡顿、抖 |
| C 小臂 | 发烫，堵转 |
| G 夹爪 | 完全不动 |

### 结论

B 的 0°（500us）和 C 的 180°（2500us）不是舵机电位器的端点，是机械臂自己的结构挡块：

- 飞书文档定义 B 的原点就是"BC 连杆的顺时针极限位置"；
- C 的 180° 注释写的是"C 轴摇杆不能与旋转底座碰撞"，装配步骤要求"定位块与旋转底座接触"。

上电后 `servo_init()` 把四轴停在原点，B/C 就一直在往挡块里顶。舵机是模拟舵机，没有到位断电，顶住就是持续堵转。A 的原点在 1500us 中间，永远碰不到挡块，所以正常。

为什么有的机器不烫：MG996R 舵盘 25 齿，一齿 14.4°，装配时最多差半齿（±7.2°）。差在挡块外侧就顶死，差在里侧就没事。这台 C 大概率压在了外侧。

"真舵机行程比标称窄"这个假设方向对，但对这只不成立：项目里拆壳测过一只 MG996R（记录在 `App/Inc/pot.h`），两端机械限位之间约 260°，装 180° 的电气行程两头各有 40° 余量。

### 所以

- **不改 500~2500 的映射**。改了映射，0°/90°/180° 对应的物理位置就变了，舵盘要重压，`em_alg.c` 的运动学、四个原点、C 的联动限位全部要重算。
- **加输出安全窗**：逻辑角仍按 500~2500 换算，实际下发时两端各让开 100us（约 9°）。
- **不改原点角度**。原点和文档、和已压好的舵盘是一致的。

## 3. 飞书文档核对结果

三份文档（公开可读）：

- [机械臂数字孪生项目](https://x509p6c8to.feishu.cn/docx/FeMndRrzRommxGxTkFscJ0zKnKh)
- [机械臂运动运算表格](https://ifcski218x.feishu.cn/sheets/KDsls5KW3h34yLtOyujcjmJ1nRd)
- [海豚机械臂运动学计算](https://ifcski218x.feishu.cn/docx/HiBMdkuWvogQfDxjmgJclULVn6c)

| 项 | 文档值 | 代码 |
|---|---|---|
| 脉宽 | 500~2500us（`attach(pin, 500, 2500)`） | 一致 |
| 原点 | A 90° / B 0° / C 180° / G 0° | 一致 |
| A | 舵机 0~180°，关节 0~70° | 一致 |
| B | 0~80° | 一致 |
| C | `(140-∠Bs) ≤ ∠Cs ≤ MIN(180, 196-∠Bs)` | 一致 |
| G | 舵机 0~37.5°，关节 0~29° | 一致 |

表格页的算例：As=90, Bs=40, Cs=130 → X=-228.998, Y=108.943, Z=0；逆解 X=-230, Y=110, Z=0 → As=90, Bs=40.092, Cs=130.546。`tools/kin_test.c` 就是拿这两组验算的。

## 4. 已完成的改动

### 4.1 `App/Inc/em_config.h:55-56` 保持不变

```c
#define SERVO_MIN_US       500
#define SERVO_MAX_US       2500
```

### 4.2 `App/Inc/em_config.h:82-85` 新增按轴安全窗

```c
#define SERVO_GUARD_A_US   100
#define SERVO_GUARD_B_US   100
#define SERVO_GUARD_C_US   100
#define SERVO_GUARD_G_US   0     /* 夹爪要夹紧，不能让 */
```

实际下发 600~2400us。100us ≈ 9°（2000us / 180°）。取 9° 是因为半齿是 7.2°，刚好盖住。某只还响就把那只加到 150（13.5°）。

G 不设窗：G 的 0° 就是夹爪闭合位，让开 9° 就夹不紧了。

### 4.3 `App/Src/servo.c:16-27`、`:85-99` 夹取逻辑

```c
static bool s_guard = true;

static const uint16_t s_guard_us[SERVO_NUM] = {
    SERVO_GUARD_A_US, SERVO_GUARD_B_US, SERVO_GUARD_C_US, SERVO_GUARD_G_US,
};

void servo_set_output_guard(bool on) { s_guard = on; }
```

`pwm_write_us()` 在夹完 500/2500 之后，再按轴夹一次安全窗。`servo_write_deg()` 和插补都不变。

### 4.4 `App/Inc/servo.h:17-22` 导出开关

```c
void servo_set_output_guard(bool on);
```

### 4.5 `Core/Src/main.c:127`、`:140` 标定和压舵盘时关窗

```c
#if SERVO_MODE == 4
  servo_set_output_guard(false);   /* 压舵盘必须真的到 500/2500 */
  servo_init();
  ...
#elif SERVO_MODE == 2
  servo_set_output_guard(false);   /* 标定要量真实端点 */
  servo_init_no_home();
```

### 4.6 G 轴：PA2 从 ADC 改回 TIM2_CH3

`dolphin_arm.ioc:70` 改成 `PA2.Signal=S_TIM2_CH3`，并补了 `SH.S_TIM2_CH3.*` 两条。

`Core/Src/main.c:417` 的 `MX_TIM2_Init()` 里补了 CH3 的通道配置：

```c
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
```

`Core/Src/stm32h7xx_hal_msp.c:212-214`：TIM2 的 `HAL_TIM_MspPostInit` 改成 `GPIO_PIN_0|GPIO_PIN_2` + `GPIO_AF1_TIM2`；`HAL_ADC_MspInit` 里删掉了 PA2 的模拟输入配置（原来它会把 AF 覆盖掉，这是 G 轴没输出的直接原因之一）。

ADC1 还留在工程里，只是不占引脚。`POT_ENABLE=0` 时 `pot.c` 整个被 `#if` 掉，不影响编译。

## 5. 待办

- [ ] **CubeMX 核对**：打开 `dolphin_arm.ioc`，确认 PA2 挂的是 `TIM2_CH3`、TIM2 Channel3 = PWM Generation CH3（Prescaler 274 / Period 19999 / Pulse 1500），然后 GENERATE CODE。如果它把 PA2 抢回 `ADC1_INP14`，手动选回来。生成后复查上面 4.6 的三处没被覆盖。
- [ ] **编译**：`cmake --build build/Debug`，应无警告、无错误。
- [ ] **静止验证**：`SERVO_MODE` 临时改 0（`main.c:48`），上电静置 30 秒。摸 C 的温度，听 B 有没有嗡嗡声。这一步不动轴，只验证"停在原点不堵转"。
- [ ] **单轴标定**：`SERVO_MODE 2`，`SERVO_TEST_JOINT` 分别设 `JOINT_B`、`JOINT_C`（空载，最好拆掉连杆），看 500/1500/2500 三个点有没有异响，记下真实可达角度。
- [ ] **自检**：`SERVO_MODE 1`，四轴依次扫行程。
- [ ] **G 轴**：`SERVO_MODE 2` + `JOINT_G`，看夹爪能不能开合。
- [ ] **记录实测**：5V 轨电压、单轴电流（空载 0.2~0.3A / 带载 0.8~1.2A / 堵转 2.4A）。C 停原点如果 >1.5A 就是堵转实锤。按结果调 `SERVO_GUARD_x_US`。

## 6. B/C 还卡还烫时的排查顺序

1. **空载分开测**。拆掉 B/C 连杆，只留舵盘，`SERVO_MODE 2` 单轴跑 500/1500/2500。空载顺利且不响 → 舵机没问题，问题在结构；空载也响 → 那只舵机内部有问题，换一只。
2. **量电流**。5V 串电流表或可调电源看电流。停原点时 C 超过 1.5A 就是堵转。
3. **量 5V 轨**。C 顶住时看掉到多少。低于 4.5V，四只舵机会一起乱抖，这能解释 B 的卡顿时有时无。2A 带四只 MG996R，任何一只堵转都能拉垮整条轨。
4. **断电手推**。B/C 从头推到尾，感觉有没有硬点。C 在 180 附近贴住底座是设计如此；如果中间也卡，是打印件或连杆的问题。
5. **找真实边界**。临时循环从 1500 每次 5° 往两端走，记下开始响的角度，换算成 us 填进对应轴的 `SERVO_GUARD_x_US`。

## 7. 不要做的事

- 不要把 `SERVO_MIN_US/MAX_US` 改成 600/2400。那会把映射一起改掉，原点和运动学全错。
- 不要改 `ORIGIN_A/B/C/G`。舵盘已经按文档压好，改了只会让机械臂偏离装配姿态。
- 不要在正常运行时关掉安全窗。关窗只在 `SERVO_MODE 2`（标定）和 `SERVO_MODE 4`（压舵盘）里用。
- 不要让两个轴同时动。5V 只有 2A，自检本来就是一次一个轴。

## 8. 已知代价

安全窗让 B 的 0~9°、C 的 171~180°、A 的 0~9°/171~180° 物理上到不了。中间角度不受影响（映射没变，30° 还是 30°），只有贴边那一段被压缩。

本项目不做 Unity 数字孪生，这点偏差看不出来。以后要接孪生，再把运行原点和限位整体内移 9°。

## 附录：`App/Inc/em_config.h` 全文

以仓库文件为准，这里是 2026-12-02 的快照。

```c
#ifndef EM_CONFIG_H
#define EM_CONFIG_H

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

#define SERVO_NUM          4

/* 关节索引，顺序即数组下标 */
typedef enum {
    JOINT_A = 0,   /* 底座旋转，经 72:28 同步带减速 */
    JOINT_B,       /* 大臂 */
    JOINT_C,       /* 小臂 */
    JOINT_G        /* 夹爪 */
} joint_id_t;

/* 关节 -> 定时器通道映射。改接线只改这里。 */
#define JOINT_A_TIM        htim1
#define JOINT_A_CHANNEL    TIM_CHANNEL_1
#define JOINT_B_TIM        htim1
#define JOINT_B_CHANNEL    TIM_CHANNEL_3
#define JOINT_C_TIM        htim2
#define JOINT_C_CHANNEL    TIM_CHANNEL_1
/*
 * JOINT_G 用 PA2（TIM2_CH3）。
 *
 * PA2 之前被挪去做电位器 ADC（ADC1_INP14），引脚是模拟输入，G 轴没有
 * 任何输出。现在四只舵机都到齐，PA2 已经改回 TIM2_CH3（CubeMX 里
 * PA2 的 Signal 从 ADCx_INP14 改成 S_TIM2_CH3），位置反馈功能往后放。
 */
#define JOINT_G_TIM        htim2
#define JOINT_G_CHANNEL    TIM_CHANNEL_3

/*
 * 舵机脉宽范围，单位 us。这一段是「角度 <-> 脉宽」的映射，不要动。
 *
 * 飞书教程《机械臂数字孪生项目》里写的是 MG996R 500~2500us，
 * em_motor_init() 也是 attach(pin, 500, 2500)，四个装配原点
 * A=90 / B=0 / C=180 / G=0 都是按这个映射定的。改了映射，0°/90°/180°
 * 对应的物理位置就变了：已经压好的舵盘要重装，em_alg.c 的运动学、
 * 关节限位也要跟着重算。所以映射保持 500~2500 不变。
 *
 * 真正要改的是「输出」，见下面的 SERVO_GUARD_*。
 */
#define SERVO_MIN_US       500
#define SERVO_MAX_US       2500

/*
 * 输出安全窗：逻辑角仍然按 500~2500 换算，但实际下发时两端各让开
 * SERVO_GUARD_x_US，让舵机停在离机械挡块几度的位置。
 *
 * 为什么需要：B 的原点 0°（500us）就是教程里定义的「顺时针极限位置」，
 * C 的原点 180°（2500us）就是「C 轴摇杆与旋转底座接触」的位置。这两处
 * 都是结构挡块，不是舵机自己的电位器端点。装配时用它们当唯一参考没问题，
 * 但上电后一直停在挡块上，舵机就会持续堵转：B 抖、C 发烫，5V 那路只有
 * 2A，C 一只堵转（2.4A）就能把整条电源拉垮。
 *
 * 100us 约等于 9°（2000us / 180°）。取 9° 是因为 MG996R 舵盘 25 齿，
 * 一齿 14.4°，装配时舵盘最多可能差半齿（±7.2°），9° 能盖住这个误差。
 * 如果某只舵机在安全窗边上还响，把它那只的 GUARD 加到 150（13.5°）。
 *
 * 夹爪 G 不设窗：G 的 0° 就是夹爪闭合位置，让开 9° 就夹不紧了。
 * 夹爪没有力控，抓死时舵机本来就会顶住，属于这类机构的正常代价。
 *
 * 代价：B 的 0~9°、C 的 171~180°、A 的 0~9°/171~180° 物理上到不了。
 * 中间角度不受影响（映射没变，30° 还是 30°）。数字孪生在这几个端点
 * 会有最多 9° 的偏差，这是拿掉堵转换来的，可以接受。
 *
 * 标定（SERVO_MODE 2）和装配原点（SERVO_MODE 4）会临时关掉这个窗，
 * 让舵机真的走到 500/2500，否则量不到真实行程、舵盘也压不准。
 */
#define SERVO_GUARD_A_US   100
#define SERVO_GUARD_B_US   100
#define SERVO_GUARD_C_US   100
#define SERVO_GUARD_G_US   0

/* 5V 舵机电源使能脚 */
#define EN_5V_GPIO_Port    GPIOC
#define EN_5V_Pin          GPIO_PIN_15

/* 插补周期与默认角速度 */
#define SERVO_TICK_MS      5
#define SERVO_DEF_SPEED    60.0f    /* deg/s，原教程是 15ms 走 1° ≈ 66.7 deg/s */

/* 同步带/齿轮减速比：舵机角 = 关节角 * REDUCE_x */
#define REDUCE_A           (72.0f / 28.0f)   /* 底座，减速 */
#define REDUCE_G           (22.0f / 17.0f)   /* 夹爪，增速 */

/* 机械装配原点：装舵盘前必须先把四个舵机打到这些角度 */
#define ORIGIN_A           90.0f
#define ORIGIN_B           0.0f
#define ORIGIN_C           180.0f
#define ORIGIN_G           0.0f

/* 关节限位（度），来自运动学文档 */
#define LIMIT_A_MIN        0.0f
#define LIMIT_A_MAX        70.0f
#define LIMIT_B_MIN        0.0f
#define LIMIT_B_MAX        80.0f
#define LIMIT_G_MIN        0.0f
#define LIMIT_G_MAX        37.5f

/* C 轴限位随 B 变化：140-B <= Cs <= min(180, 196-B) */
#define LIMIT_C_MIN(b)     (140.0f - (b))
#define LIMIT_C_MAX(b)     (((196.0f - (b)) < 180.0f) ? (196.0f - (b)) : 180.0f)

#endif /* EM_CONFIG_H */
```
