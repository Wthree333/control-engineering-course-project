# 整机联调交付说明｜Pick 抓放与喵板通信

模式与默认抓放位置在 [modes.hpp](../App/Inc/config/modes.hpp)，串口指令在 [serial_command.cpp](../App/Src/controllers/serial_command.cpp)。当前 `SERVO_MODE` 为 `9`。兼容指令 `G` 仍会按固件内的两组坐标连续完成一次抓放；需要“抓取后移动底盘，返回后再放置”时改用分步的 `PICK` / `PLACE` 指令。

## 1. 修改抓取点 A 和放置点 B

在 `modes.hpp` 里修改下表对应的常量，保留浮点数后缀 `f`。坐标写在固件里，修改后需重新编译并烧录喵板。

| 夹爪中心位置 | X（mm） | Y（mm） | Z（mm） |
|---|---|---|---|
| A 点夹取 | `PICK_A_X = -230.0f` | `PICK_A_Y = 80.0f` | `PICK_A_Z = 100.0f` |
| B 点放下 | `PLACE_B_X = -220.0f` | `PLACE_B_Y = 80.0f` | `PLACE_B_Z = -110.0f` |

坐标原点在机械臂底座旋转轴线与底座底面的交点。**向前为 X 负方向，向上为 Y 正方向，向操作者右手侧为 Z 正方向。** 如果位置来自底盘或相机坐标系，先换算到机械臂坐标系。

例如，只把抓取点向前移 10 mm，就把 `PICK_A_X` 从 `-230.0f` 改为 `-240.0f`。这个例子只说明方向，实际可达性由固件检查。

程序会在 A、B 上方各加一个过渡点，高度为对应的 Y 加上 [pick_place.hpp](../App/Inc/controllers/pick_place.hpp) 中的 `PP_LIFT_MM`（当前 60 mm）。填写实际夹取和放下时的高度即可。若改完坐标收到 `ABORT`，先检查两个目标点和各自上方的过渡点是否都可达。

## 2. 上位机与喵板通信

使用喵板 **UART10（代码中为 USART10，句柄 `huart10`）**，115200 波特率，8 位数据，1 位停止，无校验，无硬件流控。上位机串口 TX 接喵板 PE2（RX），RX 接 PE3（TX），两端共地。

| 方向 | ASCII 数据 | 上位机处理 |
|---|---|---|
| 喵板 → 上位机 | `READY\r\n` | 喵板初始化完成。上电时发一次，初始化期间的输入会被清掉 |
| 上位机 → 喵板 | `G` 或 `g` | 兼容旧流程。底盘停稳后发一次，单字节，无需换行；完成后立即执行放置 |
| 上位机 → 喵板 | `PICK ax ay az\r\n` | 移动到抓取坐标、夹紧、收臂回正并保持夹爪闭合 |
| 上位机 → 喵板 | `PLACE bx by bz\r\n` | 把已夹住的方块放到指定坐标、松开并回正 |
| 上位机 → 喵板 | `RESET\r\n` | 未搬运物体时，把各轴依次恢复到复位姿态 |
| 上位机 → 喵板 | `CLEAR\r\n` | 空闲时清除 `holding/abort` 状态，不驱动舵机 |
| 喵板 → 上位机 | `START\r\n` | 已接收任务，尚未完成可达性检查。保持底盘静止 |
| 喵板 → 上位机 | `DONE\r\n` | 抓放及回原点流程已完成，可进入下一步。该回执无法确认物体是否夹住 |
| 喵板 → 上位机 | `ABORT\r\n` | 任务中止，暂停整机流程并检查机械臂位置。回程不可行时机械臂会停在当前位置 |
| 喵板 → 上位机 | `CLEARED\r\n` | `CLEAR` 已完成；舵机位置没有改变 |
| 喵板 → 上位机 | `ERROR ...\r\n` | 命令格式错误、坐标不是数字、没有先完成 `PICK`、夹爪仍处于搬运状态，或夹持中请求 `RESET` |

`PICK` 和 `PLACE` 的坐标都使用机械臂坐标，单位 mm。`PICK` 收到 `DONE` 后夹爪保持闭合，机械臂停在原点，此时底盘才可以低速移动；回到放置位置并停稳后再发 `PLACE`。`PLACE` 成功回执后夹爪复位，才能开始下一次抓取。机械臂重新上电会清除“正在搬运”状态，不能在上电后直接发 `PLACE`。

建议上位机先打开串口，再复位喵板，以便收到 `READY`。运行中到达的输入会被丢弃，喵板不会排队或回复忙状态。**超时后先确认机械臂状态，避免自动重发触发第二次抓放。**

`CLEAR` 只清除软件状态，不会松开夹爪或把机械臂复位。机械臂正在执行 `PICK/PLACE` 时输入会被忽略；需要中止运动仍应切断动力或按下硬件复位。

```text
PICK -230 164.5 -80
<等待 START、DONE>
PLACE -220 0 -110
<等待 START、DONE>
```

### 要改通信时，从哪里下手

| 要改的内容 | 代码位置 |
|---|---|
| 触发字符或接收格式 | `serial_command.cpp` 的 `serial_command_task()`，当前逐字节判断 `G` / `g` |
| 改成上位机下发坐标 | 在同一函数中收齐并校验完整数据帧，空闲时将六个坐标按 `ax, ay, az, bx, by, bz` 传给 `pick_place_start()`。当前固件只接受触发字符 |
| 回执内容和格式 | [uart.cpp](../App/Src/drivers/uart.cpp) 的 `serial_status()` 负责发送。`READY` 在 `serial_command_init()`，其余回执在 `serial_command_task()` |
| 波特率或引脚 | 用 CubeMX 打开 [dolphin_arm.ioc](../dolphin_arm.ioc)，修改 USART10。生成后检查 `MX_USART10_UART_Init()` 和 [stm32h7xx_hal_msp.c](../Core/Src/stm32h7xx_hal_msp.c) 中的引脚配置 |

改成多字节协议时，[arm_task.cpp](../App/Src/tasks/arm_task.cpp) 每轮都要继续调用 `servo_task()` 和 `serial_command_task()`。收帧未完成时也要让正在运行的 `pick_place_task()` 继续执行，避免阻塞等待串口导致机械臂停顿。

[retarget.cpp](../App/Src/drivers/retarget.cpp) 也将 `printf` 发到 UART10。加调试日志时，上位机按完整行匹配回执，避免把日志当成任务结果。
