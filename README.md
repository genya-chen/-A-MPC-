# 基于A*与多参考点MPC的差动机器人路径规划与跟踪控制

复刻论文：《基于A*与多参考点MPC的差动机器人路径规划与跟踪控制》段孟滨

---

## 环境要求

- Ubuntu 22.04 (WSL2)
- ROS2 Humble
- Python 依赖：`casadi`, `scipy`, `matplotlib`

```bash
pip install casadi scipy matplotlib
```

---

## 一、编译工作空间

```bash
cd ~/mpc_robot_wsl
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

---

## 二、启动仿真（每次开新终端都需要 source）

### 终端 1 — Gazebo 仿真环境

```bash
cd ~/mpc_robot_wsl
source /opt/ros/humble/setup.bash && source install/setup.bash
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
ros2 launch robot_gazebo gazebo.launch.py
```

### 终端 2 — 机器人描述 + 状态发布

```bash
cd ~/mpc_robot_wsl
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch robot_gazebo simulation.launch.py
```

### 终端 3 — 路径规划节点

```bash
cd ~/mpc_robot_wsl
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run path_planner path_planner_node
```

### 终端 4 — 航向对齐节点

```bash
cd ~/mpc_robot_wsl
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run heading_aligner heading_aligner_node
```

### 终端 5 — MPC 控制节点

```bash
cd ~/mpc_robot_wsl
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run mpc_controller mpc_controller_node
```

---

## 三、发送目标点

在 RViz2 中使用 **2D Goal Pose** 工具点击目标位置，或用命令行：

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: "odom"}, pose: {position: {x: 10.0, y: 5.0, z: 0.0}, orientation: {w: 1.0}}}'
```

---

## 四、实时轨迹可视化（不依赖 RViz）

```bash
cd ~/mpc_robot_wsl
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run mpc_controller trajectory_plot_node
```

弹出 matplotlib 窗口，实时显示：
- 灰色矩形/圆形：障碍物
- 绿色虚线：参考路径
- 青色实线：实际轨迹
- 蓝色圆点：小车当前位置

---

## 五、复刻论文图5、图6、图7

需要分3次独立跑仿真，每次用不同路径跟踪，数据自动保存到 `~/mpc_results/`。

### 第1次：M-MPC-A（A*路径，无平滑）

**终端5**
```bash
cd ~/mpc_robot_wsl && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run mpc_controller mpc_controller_node --ros-args -p path_topic:=/reference_path_a
```
**终端6**
```bash
cd ~/mpc_robot_wsl && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run mpc_controller error_recorder_node
```
发目标点，跑完后 **Ctrl+C**，保存 `data_a_*.npy`

### 第2次：M-MPC-BA（B样条平滑）

重置 Gazebo（Ctrl+Shift+R），终端5改为：
```bash
ros2 run mpc_controller mpc_controller_node --ros-args -p path_topic:=/reference_path_ba
```
重新发同一目标点，跑完后 **Ctrl+C**，保存 `data_ba_*.npy`

### 第3次：M-MPC-EBA（论文方法，默认）

重置 Gazebo，终端5改为：
```bash
ros2 run mpc_controller mpc_controller_node
```
跑完后 **Ctrl+C**，自动合并3次数据生成图片到 `~/mpc_results/`：

| 文件 | 对应论文 |
|------|---------|
| `fig5_trajectory.png` | 图5 路径跟踪结果对比 |
| `fig6_displacement_error.png` | 图6 位移误差 |
| `fig7_heading_error.png` | 图7 航向误差 |

> 每次 Ctrl+C 都会重新绘图，有几条数据就画几条线。
> 清空历史数据重新跑：`rm ~/mpc_results/data_*.npy`

---

## 六、重置仿真

如果小车位置漂移或卡住，在 Gazebo 中按 **Ctrl+Shift+R** 重置世界，然后重新发目标点。

---

## 七、话题说明

| 话题 | 类型 | 说明 |
|------|------|------|
| `/goal_pose` | PoseStamped | 输入目标点 |
| `/reference_path` | Path | EBA 参考路径（主控制用） |
| `/reference_path_a` | Path | M-MPC-A 路径（无平滑） |
| `/reference_path_ba` | Path | M-MPC-BA 路径（B样条） |
| `/reference_path_eba` | Path | M-MPC-EBA 路径（等弧长+B样条） |
| `/raw_astar_path` | Path | A* 原始路径 |
| `/robot_trajectory` | Marker | 实际轨迹（RViz 用） |
| `/cmd_vel` | Twist | MPC 输出控制指令 |
| `/heading_aligned` | Bool | 航向对齐完成信号 |

---

## 八、项目结构

```
mpc_robot_wsl/
├── src/
│   ├── path_planner/          # A* + B样条 + 等弧长离散化
│   ├── mpc_controller/        # M-MPC 控制器 + 可视化工具
│   ├── heading_aligner/       # 初始航向对齐
│   ├── robot_gazebo/          # Gazebo world + launch
│   ├── robot_description/     # URDF 机器人描述
│   └── robot_gazebo/worlds/mpc_world.world  # 仿真场景
└── README.md
```
