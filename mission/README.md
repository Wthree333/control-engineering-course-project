# Mecanum 全流程任务控制

任务流程：

```text
A(0, 0, 0)
  -> 用 /scan 建立带安全膨胀的滚动栅格
  -> A* 规划并绕过三个障碍到达 B(1.0, 0.5)
  -> 在 B 持续扫描，并在固定高台 odom ROI 内确认 155 x 60 mm 方柱
  -> 行驶到机械臂抓取接近位，再次扫描并精定位
  -> 按当前 MC02 标定校验 PICK 及抬升姿态，发送 PICK
  -> 保持夹爪闭合，沿来路直退离开高台
  -> 低速返回 B，精确定位
  -> 校验 PLACE 及抬升姿态，发送 PLACE
```

当前默认采用**四轮差速驱动模式**（`navigation.allow_lateral_motion=false`，
`/cmd_vel.linear.y` 恒为 `0`，通过左右轮转速差实现原地或行进间差速转向）；
原麦轮全向平移代码已完整备份在 Git `backup/mecanum` 分支，将
`navigation.allow_lateral_motion` 设为 `true` 即可重新启用横移。

## 安全边界

- 默认模式是 `--preview`，只读取话题并打印规划结果，不发布 `/cmd_vel`，不打开机械臂串口。
- 只有明确加 `--execute`、`--manual` 或 `--arm` 才会控制底盘或机械臂。
- `--execute --stage a-to-b` 只控制底盘导航到 B；该模式不会创建或打开机械臂串口。
- `--arm {pick,place,reset,clear}` 不初始化 ROS、不发布 `/cmd_vel`，仅经串口向机械臂发送单次动作并在发送 `PICK`/`PLACE` 前完成逆解与抬升预检。
- 执行前必须关闭旧的 `mecanum_closed_loop.py`，否则两个程序会同时竞争 `/cmd_vel`。
- 普通导航避障距离为 `250 mm`；抓取最终停靠使用单独的 `120 mm`
  阈值，因为抓取位雷达距高台前表面只有约 `145 mm`。
- 定位失败、A* 无路径、串口超时、机械臂 `ABORT/ERROR` 都会停车并终止任务，不会自动重试抓取。
- 程序不能判断方块是否真的夹住，机械臂 `DONE` 只代表动作序列完成。

## 部署到树莓派

把整个 `mission` 目录复制到：

```text
/home/clbrobot/mecanum_mission/
```

树莓派上只启动底盘底层和雷达，不启动旧闭环节点：

```bash
setsid -f bash -c 'exec bash /home/clbrobot/start_bringup.sh > ~/mission_bringup.log 2>&1'
sleep 8
setsid -f bash -c 'exec bash /home/clbrobot/start_lidar_raw.sh > ~/mission_lidar.log 2>&1'
```

确认基础话题：

```bash
rostopic echo -n 1 /odom
rostopic echo -n 1 /scan
```

## 空跑预览

```bash
cd /home/clbrobot/mecanum_mission
python3 mission_node.py --preview
```

## 正式执行

仅验证 A→B 避障，到 B 后停车结束，不启动机械臂：

```bash
cd /home/clbrobot/mecanum_mission
python3 mission_node.py --execute --stage a-to-b
```

完整任务：

```bash
cd /home/clbrobot/mecanum_mission
python3 mission_node.py --execute
```

完整任务也可以显式使用 `--stage full`。不带 `--stage` 时默认就是完整任务。

## 键盘人工模式

机械臂固件需要先烧录包含 `RESET` 命令的当前版本。然后启动：

```bash
cd /home/clbrobot/mecanum_mission
python3 mission_node.py --manual
```

运行期间在当前终端按键：

| 按键 | 动作 |
|---|---|
| `W` / `S` | 底盘前进 / 后退 |
| `A` / `D` | 四轮差速左转 / 右转（`allow_lateral_motion=true` 时为水平左移 / 右移） |
| `J` | 停止底盘并执行一次 `PICK` 抓取 |
| `K` | 停止底盘并执行一次 `PLACE` 放置 |
| `L` | 停止底盘并让机械臂回到复位姿态 |
| 空格 | 立即停止底盘 |
| `Q` 或 `Ctrl-C` | 停车并退出人工模式 |

`W/A/S/D` 支持组合，例如在四轮差速模式下同时按 `W+A` 会边前进边左转（全向模式下
为向左前方斜移）。终端没有原生“松开按键”事件，所以按住时会依赖键盘连发持续
运动，最后一次按键信号超过 `manual.key_pulse_timeout_s` 后自动停车。速度、超时
和控制频率都在 `mission_config.json` 的 `manual` 段中调整。

`J/K/L` 执行期间底盘保持停止，机械臂动作完成后恢复键盘控制。夹爪正在
搬运时不能复位；固件会拒绝 `L`，应先按 `K` 放下。机械臂命令运行期间
新按的底盘键也会在动作结束后被清空，不会产生延迟运动。

`Q` 或 `Ctrl-C` 会停车、关闭串口并退出程序；已经开始的机械臂动作不会被
串口关闭中止，退出前应等待该动作完成或直接切断机械臂动力。

## 当前任务配置

配置文件为 `mission_config.json`。

固定高台与目标：

| 参数 | 当前值 | 含义 |
|---|---:|---|
| `fixed_pickup.x/y` | `0.250613 / -0.033327 m` | 当前固定基准中高台中心的 odom 坐标 |
| 相对雷达 | 前向 `0.210613 m`，右偏 `0.033327 m` | 多帧激光正面拟合反算 |
| 相对车体中心 | 前向 `0.250613 m`，右偏 `0.033327 m` | 含雷达向前安装偏移 |
| 高台尺寸 | `155 x 60 x 300 mm` | 长、宽、高 |
| 方块 | `25 mm` | 小立方体边长 |
| 方块中心离地 | `312.5 mm` | `300 + 25 / 2` |

机械臂安装和动作参数：

| 参数 | 当前值 | 含义 |
|---|---:|---|
| `mount_forward_m` | `0.010` | 机械臂底座相对车体中心的向前安装量 |
| `mount_left_m` | `0.000` | 机械臂底座左右安装量，左正 |
| `mount_yaw_rad` | `0.0` | 机械臂坐标与车体前向的当前配置偏角 |
| `base_height_m` | `0.250` | 机械臂底座离地高度 |
| `pick_x/y/z_mm` | `-230 / 96 / 0` | 当前抓取命令点；竖直高度相对 106 mm 下调 10 mm |
| `place_x/y/z_mm` | `-220 / 106 / 0` | 返回 B 后执行的放置命令 |
| `pick_lift_mm` | `75` | PICK/PLACE 预检查的上方抬升量 |

`pick_y_mm` 已按操作要求从原标定值 `106 mm` 下调到 `96 mm`，目标点及上方
抬升姿态均通过当前固件的逆解与限位检查。高台顶面的 `312.5 mm` 是实物
几何高度，不再用“几何高度减底座高度”覆盖机械臂命令坐标。

`place_x/y/z_mm` 已通过当前固件逆解、角度限位和上方抬升预检，但 B 点实物
放置台面的位置仍需上电前尺测确认。离线模拟只验证命令可达，不验证 B 点
是否真的存在一个与 `(-220, 106, 0)` 对应的承托面。

## 单次机械臂串口控制（不依赖 ROS）

使用 `mission_node.py --arm` 可直接通过 USB CDC 串口测试机械臂单次抓放、复位或状态清除（默认坐标来自 `mission_config.json`，也可用 `--x/--y/--z` 覆盖）：

```bash
cd /home/clbrobot/mecanum_mission
python3 mission_node.py --arm pick
python3 mission_node.py --arm place --x -220 --y 106 --z 0
python3 mission_node.py --arm reset
python3 mission_node.py --arm clear
```

## 扫描诊断与离线可视化

`diagnostics.py` 整合了多帧诊断、标定采集与离线绘图功能：

```bash
cd /home/clbrobot/mecanum_mission
python3 diagnostics.py scan-diag --frames 15
python3 diagnostics.py capture-audit --output current_audit.json
python3 diagnostics.py capture-fixed-pose --output fixed_pose.json
python3 diagnostics.py plot-scan --png current_scan.png --csv current_scan.csv
python3 diagnostics.py plot-audit --input current_audit.json --output-prefix radar_pedestal_audit
```

## 离线验证

不需要 ROS、串口或任何硬件（也可在仓库根目录运行 `python3 run.py test` 与 `python3 run.py sim`）：

```bash
cd mission
python3 -m unittest -v test_mission_core.py
python3 simulate_mission.py
```

`simulate_mission.py` 使用配置里的固定高台、三个离线障碍和新机械臂参数，
完成：

```text
A -> 三障碍导航 -> B
B 连续扫描并确认固定高台
B -> 高台接近位 -> 再次扫描和精定位
PICK 及抬升姿态逆解校验
直退离开高台
返回 B
PLACE 及抬升姿态逆解校验
```

模拟中的三个障碍位置写在 `mission_config.json` 的 `simulation.obstacles`，
仅用于离线验收，不代表实物摆放尺寸。
