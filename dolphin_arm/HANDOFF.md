# 交接说明：海豚机械臂（DM-MC-Board02）

> 给接手的 AI / 同学：这是 2026-11-24 的进度快照。项目是控制工程基础课程设计里的 4 自由度舵机机械臂，控制板是达妙 DM-MC-Board02（STM32H723VGT6）。当前处在"单舵机上板验证"这一步，固件已经编译好，还没确认烧录成功。

## 1. 环境与路径

- 工作目录：`E:\AAA_Tongji\课程\大三上\控工课设`
- 工程目录：`dolphin_arm/`（CubeMX 6.18.1 + CMake + Ninja + VSCode + OpenOCD）
- 工具链：`C:\ST\STM32CubeCLT_1.22.0`（含 cmake / ninja / arm-none-eabi-gcc / gdb）
- OpenOCD：`E:\openocd-20260302\OpenOCD-20260302-0.12.0`
- 调试器：正点原子 ATK-WLDBG，CMSIS-DAP 无线，接收端由板子 3.3V 供电
- 固件包：STM32Cube FW_H7 V1.13.0
- 参考文档：`达妙科技DM-MC-Board02电机开发板使用说明书V1.1.pdf`、`dolphin_arm/README.md`、`_dm_pages/pwm_wiring_guide.png`

## 2. 供电

- 主输入：底部 XT30（丝印 INPUT VCC / GND），**12~24V，支持 6S**。用户用 22.2V 6S 电池，满电 25.2V，手册明确支持。
- 板载 5V@2A 可控输出（PC15 使能），供 4 路 PWM、UART、USART10、CAN3 的 VCC。
- 系统 5V 是另一颗 0.64A 的 DCDC，独立；Type-C 只够 MCU，带不动舵机。
- 两路 XT30 2+2 可控输出（PC13/PC14）是 VCC_IN 直通，每路 5A，**输出的是输入电压（22.2~25.2V），不是 5V**。
- 24pin 扩展口第 2 脚也是 VCC_IN，能当第二输入，但绕过防反接和缓启动，不推荐。
- 别把 5V 灌进 XT30（buck 压差不够，起不来）。

## 3. 舵机接口

板边一个 4×3 排针块，每列三针：S 信号 / 5V / GND。

- 从 5V EN 跳线（旁边一颗指示灯，丝印 PC15）那头数：**PE13（TIM1_CH3，B 大臂）→ PE9（TIM1_CH1，A 底座）→ PA2（TIM2_CH3，夹爪）→ PA0（TIM2_CH1，C 小臂）**
- 从 LCD 那头数、跳过 SBUS：PA0 → PA2 → PE9 → PE13，和上面是同一排
- 注意：LCD 旁那颗是 2812 彩灯，不是 5V 使能指示灯，两者容易看混
- 舵机型号 MG996R，脉宽 500~2500us。单只空载 0.2~0.3A、带载 0.8~1.2A、堵转 2.4A
- 5V 那路总共 2A，四路共用：只能单只测试，别堵转，别四个轴同时动

## 4. 代码结构

```
dolphin_arm/
├── App/Inc/em_config.h    引脚映射、限位、原点（A=90 B=0 C=180 G=0）
├── App/Inc/servo.h        PWM + 插补接口
├── App/Inc/servo_test.h   单舵机自检接口
├── App/Inc/em_alg.h       正解 / 逆解
├── App/Src/servo.c        50Hz PWM，5ms 恒速插补
├── App/Src/servo_test.c   自检：90→30→150 循环，每步 3s，45°/s
├── App/Src/em_alg.c       FK / IK / 限位
├── Core/Src/main.c        CubeMX 生成，USER CODE 里调用
└── .vscode/               tasks.json / launch.json
```

`main.c` 关键位置：

- `USER CODE PD`：`#define SERVO_SELFTEST 1`（测完改 0）
- `USER CODE 2`：`servo_init();` 然后 `servo_selftest_init(JOINT_A, 45.0f);`
- `USER CODE 3`：`servo_task(); servo_selftest_task();`

自检故意不扫 0° 和 180°，因为舵机内部电位器不一定居中，打到机械限位会堵转，2A 那路会被拉垮。

## 5. 编译与烧录

命令行（PATH 要带工具链）：

```powershell
$env:Path = "C:\ST\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin;C:\ST\STM32CubeCLT_1.22.0\CMake\bin;C:\ST\STM32CubeCLT_1.22.0\Ninja\bin;" + $env:Path
cd dolphin_arm
cmake --build build/Debug
```

产物 `build/Debug/dolphin_arm.elf`（FLASH 约 27KB，2026-11-24 已编译通过）。

VSCode：打开 `dolphin_arm` 文件夹（不是上级目录）。

- **F5**：编译 + 烧录 + 停在 `main`，再按一次 F5 继续跑（Cortex-Debug，`.vscode/launch.json` 已配好）
- **Ctrl+Shift+B**：只编译
- **F8 不是烧录**，VSCode 里默认是"跳到下一个错误"

手敲烧录：

```powershell
openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg ^
  -c "adapter speed 1000" ^
  -c "program build/Debug/dolphin_arm.elf verify reset exit"
```

烧录时舵机不接最安全，电池保持接上（无线调试器接收端吃板子 3.3V）。

## 6. 当前状态与下一步

已完成：

- CubeMX 工程、时钟 550MHz（HSE 24M，PLL1 M/N/P = 12/275/1）
- 四路 PWM 50Hz、PC15 使能、USART1 115200
- `servo.c` / `em_alg.c` / `servo_test.c` 已挂进 CMake，编译通过
- VSCode 的 build / flash / 调试配置

待做（按顺序）：

1. 烧录，看 5V EN 旁边 LED 是否亮
2. 万用表量 PE9 那列 5V 对 GND，应该 5V 左右
3. 断电，把舵机插到 PE9 那列（橙 S、红 5V、棕 GND），再上电
4. 观察：先停 90°，3 秒后 90 → 30 → 150 循环摆
5. 四个舵机轮流测（改 `servo_selftest_init` 的参数：A=PE9、B=PE13、C=PA0、G=PA2）
6. 测完把 `SERVO_SELFTEST` 改 0

## 7. 之后的计划：电位器角度反馈

目标：读舵机内部电位器滑臂电压，换算成角度。

- 滑臂 = 电位器中间那根脚（拆开舵机壳，三脚元件中间那只），只引这一根
- 滑臂电压可能到 4.5V 以上，超过 3.3V 的 ADC 量程，必须分压：滑臂 → 100k → 节点 → 100k → GND，节点接 ADC，节点并 10nF
- 分压电阻别用 10k/10k：会从滑臂抽走电流，把舵机自己的反馈带偏，停到错误角度
- 接 PA0（ADC1_INP17）。要改 CubeMX：PA0 从 TIM2_CH1 改成 ADC1_INP17，采样时间 810.5 Cycles，12 位。**代价是 C 轴那路 PWM 没了**，所以等舵机测试全部做完再改
- 标定：给 0/45/90/135/180，各记 ADC 值，线性拟合；MG996R 的电位器只用约 2/3 行程，两端到不了 0 和 4095
- 备选方案：AS5600 磁编码器，I2C 接扩展口 PB8/PB9，12 位绝对角度，不用拆舵机

## 8. 已知限制

- 舵机没有编码器，程序不知道真实位置
- 恒速插补，没有加减速段，起停有冲击
- 夹爪没有力控，抓空/抓死都检测不到
- 逆解只取肘部朝上那一组，没做多解选择和奇异位形处理
- 目前没有指令输入，改动作要改代码重烧
