# 机械手跟随项目（Robot Hand Teleoperation）

让 Gazebo 里的机械手跟随你真实手的动作。

## 原理

```
你的手 → 摄像头 → MediaPipe 识别 21 个关键点 → 算出每根手指 2 个关节角度
        → 发布到 ROS 话题 /hand_controller/commands → Gazebo 机械手关节转动
```

## 目录结构

```
~/robot_hand/
├── virtual_hand/               # 第一阶段：纯虚拟手（独立脚本，不需要 ROS）
│   ├── virtual_hand.py         #   摄像头画骨骼 + 算手指角度 + 2D 机械手仿真
│   └── hand_landmarker.task    #   MediaPipe 手部模型
└── hand_ws/                    # 第二阶段：ROS 2 工作空间（Gazebo 仿真）
    └── src/hand_teleop/
        ├── hand_teleop/bridge.py          # 核心桥接节点：读相机→识别手→发角度
        ├── urdf/hand.urdf.xacro           # 机械手 3D 模型（5 指 × 2 关节）
        ├── config/hand_controllers.yaml   # 控制器配置
        ├── launch/hand.launch.py          # 启动 Gazebo + 机械手 + 控制器
        └── models/hand_landmarker.task    # MediaPipe 模型
```

## 环境依赖

- Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11
- `ros-humble-gazebo-ros2-control`（关节控制插件）
- Python 包：`mediapipe`(1.3.0)、`opencv`、`numpy(<2)`

## 运行 Gazebo 机械手（两个终端）

**终端 1 —— Gazebo + 机械手：**

```bash
source /opt/ros/humble/setup.bash
source ~/robot_hand/hand_ws/install/setup.bash
ros2 launch hand_teleop hand.launch.py
```

**终端 2 —— 摄像头识别你的手：**

```bash
source /opt/ros/humble/setup.bash
source ~/robot_hand/hand_ws/install/setup.bash
ros2 run hand_teleop bridge
```

弹出 "相机画面" 窗口后，把手伸到相机前，Gazebo 里的机械手会跟着动。
退出按 Ctrl+C。

## 运行纯虚拟手（不需要 ROS/Gazebo）

```bash
cd ~/robot_hand/virtual_hand && python3 virtual_hand.py
```

## 常见问题

| 现象 | 处理 |
|------|------|
| 相机画面黑屏/读不出 | 这台是 Orbbec 相机，必须用 `CAP_V4L2` + `YUYV` 格式打开（bridge.py 里已配置好） |
| 手不跟着动 | 检查 `ros2 control list_controllers` 里 `hand_controller` 是 active；检查 `ros2 topic hz /hand_controller/commands` 约 30Hz |
| 改代码后没生效 | 重新编译：`cd ~/robot_hand/hand_ws && colcon build --symlink-install` |

## 相机

奥比中光 Astra Pro 深度相机。ROS 驱动（可选，一般用不上）在共享目录：
`/mnt/hgfs/astrapro/astra_ws_261111/astra_ws/`
