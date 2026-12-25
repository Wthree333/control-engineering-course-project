# AGENTS.md

STM32H723VGT6 四自由度舵机机械臂（海豚机械臂复刻）。CubeMX + CMake + Ninja + arm-none-eabi-gcc，调试器是正点原子 ATK-WLDBG（CMSIS-DAP 无线）。

## 构建

```powershell
$env:Path = "C:\ST\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin;C:\ST\STM32CubeCLT_1.22.0\CMake\bin;C:\ST\STM32CubeCLT_1.22.0\Ninja\bin;" + $env:Path
cmake --preset Debug        # 只有第一次
cmake --build build/Debug
```

产物 `build/Debug/dolphin_arm.elf`。

## 烧录

```powershell
openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg ^
  -c "adapter speed 1000" ^
  -c "program build/Debug/dolphin_arm.elf verify reset exit"
```

## 目录

```
Core/            CubeMX 生成（main.c 的 USER CODE 段可以改）
App/Inc/         em_config.h 板级配置、servo.h 接口、em_alg.h 运动学
App/Src/         servo.c PWM+插补、servo_test.c 自检、servo_calib.c 标定
docs/            调试记录
tools/kin_test.c PC 端运动学验算
```

## 硬约束

- **脉宽映射固定 500~2500us**（`em_config.h`）。改映射会让原点、舵盘位置、`em_alg.c` 的运动学全部失配。机械限位靠 `SERVO_GUARD_*` 让位解决。
- **原点固定** A=90 / B=0 / C=180 / G=0（舵机角），舵盘已按这个装配。
- `servo_*` 接口收的是**舵机角**（0~180），关节角要乘 `REDUCE_A` / `REDUCE_G`。
- 5V 那路只有 2A，四只 MG996R 共用。任何测试一次只动一个轴。

## 引脚

| 轴 | 引脚 | 通道 | 排针列（从 PC15 那头数） |
|---|---|---|---|
| A 底座 | PE9 | TIM1_CH1 | 2 |
| B 大臂 | PE13 | TIM1_CH3 | 1 |
| C 小臂 | PA0 | TIM2_CH1 | 4 |
| G 夹爪 | PA2 | TIM2_CH3 | 3 |

PC15 是 5V 使能，拉高才有舵机电源。

## 调试模式（`Core/Src/main.c:48` 的 `SERVO_MODE`）

| 值 | 行为 |
|---|---|
| 0 | 停在装配原点，什么都不做 |
| 1 | 四轴依次自检，约 45s |
| 2 | 单轴标定，发 500/1500/2500us 各停 10s（`SERVO_TEST_JOINT` 选轴） |
| 3 | 电位器 ADC 读数（需 `POT_ENABLE=1`） |
| 4 | 设置装配原点，四轴同时到位，压舵盘用 |

模式 2 和 4 会关掉输出安全窗，其余模式开着。

## 教学模式

用户说"开始学习"或"继续学习"时，按 `docs/tutor-handoff.md` 的协议执行：先读 `docs/learning-progress.md` 确认断点，再按八站大纲逐站教学。先问后讲，不要一次性讲完，不要直接替他写代码。每次结束更新进度文件。

## 相关文档

- `docs/tutor-handoff.md`：教学模式与交接协议
- `docs/learning-progress.md`：学习进度（唯一状态来源）
- `docs/learning-path.md`：学习路线，按模块分 L0~L4 理解程度
- `docs/servo-debug.md`：四轴调试的完整记录、飞书文档核对结果、B/C 排查步骤
- `README.md`：接线、第一次上电验证
- `HANDOFF.md`：早期进度快照（2026-11-24，部分内容已过时）
