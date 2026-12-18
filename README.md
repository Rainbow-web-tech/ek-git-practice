# RC2027 方向 A · 激光雷达建图导航（Cartographer 实验版）

单人仿真考核方向 A：2D 激光雷达建图 → 无真值定位 → 自主导航到目标点。本仓库为 Cartographer 对照实验版本，源码、配置、地图与分析脚本均在本目录。

- 环境：Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic 11
- 建图算法：Cartographer 2D（`config/maze_2d.lua`）
- 导航栈：`map_server` + AMCL 定位 + 自研 A\* / 纯跟踪 / 激光安全层（`student_lidar_mission.py`）

## 目录结构

```
rc2027_carto_ws/
├── src/rc2027_exam/          # ROS 包源码
│   ├── config/               # lua 建图参数、AMCL/任务参数、RViz 配置、迷宫真值
│   ├── launch/               # 仿真 / Cartographer 建图 / 导航启动文件
│   ├── rc2027_exam/          # 任务节点、定位节点、遥操、地图查看等 Python 节点
│   ├── urdf/ worlds/ models/ # 车体、雷达/相机模块、仿真世界、红方块模型
│   └── package.xml setup.py
├── maps_carto/               # 历次建图成果（pgm + yaml + 预览图）
tools/                        # 地图质检脚本、目标桥接、存图脚本
REPORT_TEMPLATE.md            # 考核报告模板
```

## 快速开始

在虚拟机内构建（工作空间路径以实际为准，下面记为 `~/rc2027_carto_ws`）：

```bash
cd ~/rc2027_carto_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

**终端 1 · 仿真**

```bash
ros2 launch rc2027_exam exam_sim.launch.py track:=lidar sensor_profile:=student \
  lidar_type:=cpu lidar_dim:=2d cube_preset:=absent gui:=true rviz:=false
```

**终端 2 · Cartographer 建图**（另开遥操终端手动探索迷宫）

```bash
ros2 launch rc2027_exam student_carto_slam.launch.py
ros2 run rc2027_exam exam_teleop      # W/S 前后，A/D 转向，空格停，Q 退
```

**保存地图**（阈值必须保留，否则概率值全落灰）

```bash
ros2 run nav2_map_server map_saver_cli -f ~/rc2027_carto_ws/maps_carto/maze_carto4 \
  --free 0.45 --occ 0.52 --ros-args -p use_sim_time:=true -p save_map_timeout:=20.0
```

**终端 3 · 导航**（替换为选用的地图 yaml）

```bash
ros2 launch rc2027_exam student_lidar_nav.launch.py \
  map:=$HOME/rc2027_carto_ws/maps_carto/maze_carto4_fixed.yaml
```

**终端 4 · 目标桥接**：RViz 的 2D Goal Pose 发布到 `/goal_pose`，由桥接转发到任务节点订阅的 `/exam/mission/goal`。

```bash
python3 tools/goal_bridge.py
```

之后在 RViz 工具栏选中 Goal 工具，地图上单击放置目标点、拖动设定朝向即可。

## 地图说明

| 文件 | 说明 |
|---|---|
| `maze_carto1/2/3/4.pgm` | 四次建图原始成果；分辨率 0.05 m/px |
| `maze_carto2_fixed.yaml` / `maze_carto4_fixed.yaml` | 整体平移补偿后的地图引用（origin 已校正），导航用这个 |
| `*_view.png` | 三倍放大预览图，便于人工检查墙是否闭合 |

## 工具脚本

| 脚本 | 作用 |
|---|---|
| `tools/check_map.py` | 读 pgm/yaml，输出尺寸、分辨率、原点、三色占比、墙范围并生成预览图 |
| `tools/wall_audit.py` | 未对齐坐标下逐墙覆盖率与迷宫外幽灵占据统计 |
| `tools/wall_align_audit.py` | 网格搜索最佳刚性平移后逐墙覆盖率 |
| `tools/wall_offsets.py` / `tools/wall_peaks.py` | 按真值带取墙位中位数 / 行列直方图峰值定位实测墙坐标 |
| `tools/goal_bridge.py` | `/goal_pose` → `/exam/mission/goal` 桥接 |
| `tools/save_carto.sh` / `tools/save_map_cli.sh` | 存图命令封装 |
| `tools/setup_carto_ws.sh` / `tools/smoke_test.sh` | 工作空间搭建与冒烟测试 |

## 接口约定（`ros_contract.py`）

- 速度：`/exam/drive_controller/cmd_vel_unstamped`
- 里程计：`/exam/drive_controller/odom`；IMU：`/exam/imu`；激光：`/exam/scan`
- 定位：`/exam/localization/pose`；状态：`/exam/mission/status`；目标：`/exam/mission/goal`
- 状态消息为 JSON 字符串：`track / state / pose / cmd_vel / elapsed_s / error_msg`
