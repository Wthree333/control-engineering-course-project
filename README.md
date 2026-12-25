# 控制工程课程设计：麦轮底盘、激光雷达与机械臂控制系统

本项目记录一套基于树莓派、二维激光雷达、全向麦轮底盘与四自由度机械臂的
控制系统。系统通过激光扫描建立障碍地图，完成 A* 路径规划与固定目标定位，
并通过串口协调机械臂完成抓取、搬运和放置任务。

## 项目结构

| 目录 / 文件 | 内容 |
|---|---|
| `mission/` | 全流程任务节点、A* 导航、目标识别、机械臂串口控制、离线仿真与测试 |
| `chassis_fix/` | 麦轮底盘闭环控制程序 |
| `radar_node_fix/` | 激光雷达 ROS 节点修正代码 |
| `radar_raw_publisher.py` | 雷达原始数据发布工具 |
| `dolphin_arm/` | STM32H723 机械臂固件、运动学、舵机驱动与调试文档 |
| `Test/` | 定位、避障、抓取和雷达标定实验数据及可视化结果 |
| `硬件资料/` | 树莓派与底盘扩展板硬件资料 |
| `控制工程课设20261111(1).pptx` | 课程设计汇报材料 |
| `docs/raspberry-pi-ssh-guide.md` | 不含口令的树莓派连接与基础部署说明 |

## 快速入口

- 任务控制、部署方式、安全边界与参数说明：[`mission/README.md`](mission/README.md)
- 机械臂固件接线、构建与调试说明：[`dolphin_arm/README.md`](dolphin_arm/README.md)
- 树莓派热点、SSH 与远程桌面连接：[`docs/raspberry-pi-ssh-guide.md`](docs/raspberry-pi-ssh-guide.md)

任务控制的离线验证不依赖 ROS、串口或硬件：

```bash
cd mission
python3 -m unittest -v test_mission_core.py
python3 simulate_mission.py
```

## 安全提示

`mission_node.py` 默认使用只读预览模式。只有显式传入 `--execute` 或
`--manual` 才会向底盘和机械臂发送控制命令。部署到实物前应阅读
[`mission/README.md`](mission/README.md) 中的安全边界，并确认急停措施可用。

仓库仅保留源码、设计资料和实验记录；本地安装包、编译产物、Python
缓存及网络配置备份不纳入版本控制。
