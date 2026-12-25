# 海豚机械臂 · DM-MC02 复刻工程

整机联调请看 [Pick 抓放坐标与喵板串口通信](docs/pick-handoff.md)。

把飞书那套 ESP32 Arduino 教程的控制部分搬到 STM32H723 上，用 CubeMX + CMake + VSCode + OpenOCD 的流程。
不做手机 APP，不做 Unity 数字孪生。

## 当前状态

- CubeMX 工程已生成，时钟 550MHz（SYSCLK 550 / D1CPRE 1 / HPRE 2 / APB 2），TIM1、TIM2 都是 275MHz
- `App/` 已挂进 `CMakeLists.txt`，`main.c` 调用 `arm_task_init()` 和 `arm_task_run()`
- 已用 CubeCLT 编译通过，产物 `build/Debug/dolphin_arm.elf`
- 加了单舵机自检 `App/Src/controllers/servo_test.cpp`，在 `App/Inc/config/modes.hpp` 设置 `SERVO_MODE = 1` 启用
- 还没上板验证

## 目录

```
dolphin_arm/
├── dolphin_arm.ioc        CubeMX 工程
├── CMakeLists.txt         已加入 App 源码和头文件路径
├── Core/                  CubeMX 生成的 HAL 初始化
├── App/
│   ├── Inc/config/        board.hpp 外设映射、em_config.hpp 机械参数、modes.hpp 模式与坐标
│   ├── Inc/               drivers、controllers、kinematics、tasks 接口
│   └── Src/               对应模块实现，周期调度见 tasks/arm_task.cpp
├── tools/kin_test.cpp     PC 端运动学验算
├── docs/时钟配置步骤.png   CubeMX 时钟页标注图
└── build/Debug/           编译输出
```

## 硬件接线

板载 4 路 PWM 排针，每路三针：信号 / 5V / GND。

| 排针 | MCU 引脚 | 定时器通道 | 接哪个关节 |
|---|---|---|---|
| 1 | PE9  | TIM1_CH1 | A 底座旋转 |
| 2 | PE13 | TIM1_CH3 | B 大臂 |
| 3 | PA0  | TIM2_CH1 | C 小臂 |
| 4 | PA2  | TIM2_CH3 | 夹爪 G |

表里的编号只是逻辑顺序。板上是一个 4×3 的排针块，从 5V EN 跳线（旁边那颗指示灯）那头数，四列依次是 PE13、PE9、PA2、PA0；从 LCD 那头数、跳过 SBUS，就是 PA0、PA2、PE9、PE13。两种数法指的是同一排。接线时按丝印上的 `TIM1_CH1` 之类找，别按编号数。

- 舵机红线接 5V，棕线接 GND，橙线接信号
- PC15 是这路 5V 的使能，`servo_init()` 会拉高，旁边 LED 亮起来才说明舵机有电
- SWD：PA13/PA14，接无线调试器接收端，接收端由板子 3.3V 供电
- 板子要 12~24V 输入才有舵机电源，只插 USB 只有 MCU 在跑

## 编译

CubeCLT 装在 `C:\ST\STM32CubeCLT_1.22.0`，把它加进 PATH 再编：

```powershell
$env:Path = "C:\ST\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin;C:\ST\STM32CubeCLT_1.22.0\CMake\bin;C:\ST\STM32CubeCLT_1.22.0\Ninja\bin;" + $env:Path
cd dolphin_arm
cmake --preset Debug
cmake --build build/Debug
```

产物 `build/Debug/dolphin_arm.elf`，约 1.8 MB。

改了 `.ioc` 重新生成代码后，`CMakeLists.txt` 里那两行 App 源码不会丢（这个文件只生成一次）。

## 烧录

```powershell
openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg ^
  -c "adapter speed 1000" ^
  -c "program build/Debug/dolphin_arm.elf verify reset exit"
```

无线模式下速度压到 500k~1M。

VSCode 里更省事：打开 `dolphin_arm` 这个文件夹，按 **F5**（Cortex-Debug，`.vscode/launch.json` 已经配好）会先编译、再烧录、停在 `main`，再按一次 F5 继续跑。**Ctrl+Shift+B** 只编译。F8 在 VSCode 里默认是「跳到下一个错误」，不是烧录。

如果报 `unable to find a matching CMSIS-DAP device`，两种情况：接收端没插，或者接收端需要装 WinUSB 驱动（Zadig 里把 CMSIS-DAP 那个设备换成 WinUSB）。Keil 能连不代表 OpenOCD 能连，两者用的驱动层不一样。

VSCode 用 Cortex-Debug 的话，`launch.json`：

```json
{
  "servertype": "openocd",
  "configFiles": ["interface/cmsis-dap.cfg", "target/stm32h7x.cfg"],
  "searchDir": ["E:/openocd-20260302/OpenOCD-20260302-0.12.0/share/openocd/scripts"],
  "device": "STM32H723VG",
  "runToEntryPoint": "main"
}
```

## 第一次上电怎么验证

舵机没有编码器，程序不知道真实位置，必须按顺序来：

1. **只接一个舵机**，机械臂别装。舵机插 PE9 那一列（从 5V EN 跳线那头数第 2 列，丝印 `TIM1_CH1`），橙线信号、红线 5V、棕线 GND。烧进去，上电后它先停在 90°，3 秒后开始 90 → 30 → 150 循环摆，每步停 3 秒，速度 45°/s。
   - 动作在 `App/Src/controllers/servo_test.cpp` 里，由 `modes.hpp` 的模式 1 启用
   - 测完在 `App/Inc/config/modes.hpp` 设置 `#define SERVO_MODE 0`，上电后保持原点
   - 想测别的关节，改 `servo_selftest_init(JOINT_A, 45.0f)` 里的参数：A=PE9、B=PE13、C=PA0、G=PA2
   - 不扫 0 和 180 是故意的：舵机内部电位器不一定正好居中，打到机械限位会堵转，5V 那一路只有 2A
2. 四个舵机都确认能转、方向都对，再让程序停在原点（A=90、B=0、C=180、G=0），断电，按这个位置装舵盘
3. 装好后上电，机械臂应该纹丝不动。第一次动作就猛冲，说明上电时不在原点

电位器反馈那一步等焊好线再做：PA0 要从 TIM2_CH1 改成 ADC1_INP17，C 轴那路 PWM 会跟着没了，所以别提前改。

## 代码里几个关键约定

- `servo_set_target()` 只设目标，实际运动由 `servo_task()` 按 `speed`（默认 60°/s）逼近，和原教程 15ms 走 1°（约 66.7°/s）是同一类做法
- `servo_init()` 会按实际定时器时钟重算 PSC/ARR，所以 CubeMX 里时钟配错也不会烧舵机，PWM 永远是 50Hz
- 逆解返回的是**舵机角**（As/Bs/Cs），直接能喂给 `servo_set_target()`
- 坐标系：原点在 A 轴旋转中心与底座底面交点，Y 向上，抓取时 X 为负
- 逆解只取肘部朝上那一组，另一组会在限位外

## 已知限制

- 匀速逼近，没有加减速段，起停会有冲击
- 没有位置反馈，舵机被外力推开程序不知道
- 夹爪只有开合角度，没有力控，抓空/抓死都检测不到
- 逆解没做多解选择和奇异位形处理
- 目前没有指令输入，只能改代码重烧

## 验算运动学

改了 `em_alg.cpp` 之后先在 PC 上跑一遍：

```bash
g++ -std=c++17 -O2 -o kin_test tools/kin_test.cpp App/Src/kinematics/em_alg.cpp -IApp/Inc -lm
./kin_test
```

对照飞书表格的两组数：

| 输入 | 期望输出 |
|---|---|
| As=90, Bs=40, Cs=130 | X=-228.998, Y=108.943, Z=0 |
| X=-230, Y=110, Z=0 | As=90, Bs=40.092, Cs=130.546 |

这两组对上了，说明移植没把公式抄错。
