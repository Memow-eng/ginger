# UAV Simulation Platform

PX4 + Gazebo Classic 无人机感知与自主导航仿真平台，用于后续接入
VINS-Fusion、EgoPlanner、FAST-LIO 和 WGOPlanner。

## 功能

- Iris 四旋翼模型，挂载 D435 风格 RGB、双目红外、深度相机和 IMU。
- Mid-360 风格 360 度雷达，默认使用 Gazebo block laser 插件输出 `/mid360/points` 点云。
- 城市楼宇仿真环境：道路、楼体、玻璃窗、天桥、车辆、路灯、树池和 overhead wires。
- 集群柱阵仿真环境：`swarm_cylinder_arena.world`，可配合 `swarm_planner` 做多机穿越规划演示。
- 静态传感器 TF：`base_link`、`imu_link`、D435 optical frames、`mid360_link`。
- `config/sensor_topics.yaml` 提供 VINS-Fusion、FAST-LIO、EgoPlanner、WGOPlanner 的 topic 映射参考。
- **室内/室外多场景**：办公区、仓库、XTDrone 风格高密度室内街区、迷宫、树林、农田、工地，自包含基础几何体，无需外部模型依赖。
- **集群编队仿真**（XTDrone 风格）：多机 PX4 SITL，一字/V 字/纵列/方阵/圆环/立体阶梯，运行时切换队形。见 `docs/SWARM_FORMATION.md`。
- **特技飞行**（迁移 ZJU Aerobatic-Planner 到 Gazebo）：红色训练垫 + 彩色门阵场景，`gate_course/planner_demo` SO3 顺滑预览，以及 loop/flip/split-S/桶滚的 PX4 姿态+角速率+油门执行。见 `docs/AEROBATIC_MIGRATION.md`。
- **FAST-LIO + EGO-Planner**：`fastlio_ego.launch` 串联 Gazebo/PX4、FAST-LIO 点云里程计、EGO-Planner 避障规划和 MAVROS 执行桥。
- **数据驱动场景注册表** `config/scenes.list`：加场景只需加一行，`ginger list` 自动识别。

## 目录

```text
uav_sim_platform/
├── config/
│   ├── sensor_topics.yaml
│   ├── fastlio_mid360_sim.yaml  # FAST-LIO 仿真参数
│   ├── ego_planner_sim.yaml     # EGO-Planner 仿真参数参考
│   ├── scenes.list              # 单机场景注册表 (驱动 ginger 启动器)
│   ├── formation_patterns.yaml  # 集群队形库 + leader 航迹
│   └── aerobatic_params.txt     # PX4 特技参数 (放开限幅/关失效保护)
├── launch/
│   ├── sim_platform.launch / gazebo_only.launch / static_sensor_tf.launch
│   ├── fastlio.launch / ego_planner_sim.launch / fastlio_ego.launch
│   ├── swarm_formation.launch   # 编队控制
│   ├── aerobatic_so3_replay.launch # SO3 顺滑预览 (无 PX4)
│   └── aerobatic_flight.launch     # PX4 特技飞行
├── models/
│   ├── iris_stereo_lidar/       # 感知机型 (D435 + Mid-360)
│   ├── iris_aerobatic/          # 轻载高推重比特技机型 (FPV + IMU)
│   └── gx35_vision_cinewhoop/   # 3.5寸涵道纯视觉机型 (顶置电池 + 前视相机)
├── scripts/
│   ├── swarm/                   # multi_sitl.sh, formation_control.py
│   └── aerobatic/               # diff_flat / flip_traj / so3_replay / aerobatic_bridge / tune_thrust_to_weight / preflight_check
├── docs/
│   ├── SWARM_FORMATION.md
│   └── AEROBATIC_MIGRATION.md
└── worlds/
    ├── urban_vins_lio_world / white_obstacle_world / swarm_cylinder_arena / inspection*
    ├── indoor_office / indoor_warehouse / xtdrone_dense_indoor / indoor_maze  # 室内
    ├── outdoor_forest / outdoor_farmland / outdoor_construction  # 室外
    └── swarm_grass_field / swarm_formation_field / aerobatic_arena # 编队场 / 特技场
```

## 启动

仅启动 Gazebo 场景和传感器模型：

```bash
roslaunch uav_sim_platform gazebo_only.launch
```

启动 PX4 SITL + Gazebo + MAVROS：

```bash
roslaunch uav_sim_platform sim_platform.launch
```

打开 RViz：

```bash
roslaunch uav_sim_platform sim_platform.launch rviz:=true
```

启动集群柱阵规划演示：

```bash
roslaunch swarm_planner swarm_arena_demo.launch
```

## ginger 快捷命令（推荐）

部署后（`bash deploy_ginger.sh`，新终端生效）：

```bash
ginger list                 # 列出所有场景
ginger urban                # 城市感知场景
ginger gx35                 # 空白场地查看 GX35 3.5寸纯视觉涵道机
ginger indoor_office        # 室内办公区
ginger xtdrone_dense        # 高密度室内街区/仓库/门架综合场
ginger outdoor_forest       # 室外树林避障
ginger indoor_maze gz       # 仅看场景, 不起 PX4
ginger ego                  # 城市场景 FAST-LIO + EGO-Planner
ginger ego white 1.5        # 白障碍场景, 最大速度 1.5 m/s

ginger formation_grass 6    # 室外草地集群编队, 自动起飞巡航
ginger formation 6          # 起 6 架编队 (另开终端 ginger formation_ctrl 6)
ginger aerobatic_so3        # 特技门阵 SO3 顺滑预览, 无 PX4/无解锁
ginger aerobatic_tune 4.0   # 特技前: 调 PX4 iris 推重比并写仿真参数
ginger aerobatic loop 4.0   # 特技: loop, 推重比 4
ginger aerobatic gate_course 4.0 # PX4 执行门阵航迹, 推重比 4
```

## 集群编队

多机 PX4 SITL + 编队控制（一字/V/纵列/方阵/圆环/阶梯，运行时可切换）。
完整步骤见 [`docs/SWARM_FORMATION.md`](docs/SWARM_FORMATION.md)。

## 特技飞行（Aerobatic-Planner → Gazebo）

推荐先用无 PX4 的 SO3 replay 看顺滑门阵航迹：

```bash
ginger aerobatic_so3
# 或显式指定参考项目风格航迹
ginger aerobatic_so3 gate_course
```

确认场景和轨迹效果后，再把同一份全状态 CSV 交给 PX4 姿态目标桥：

```bash
ginger aerobatic_tune 4.0
ginger aerobatic gate_course 4.0
```

桥接层把特技轨迹用微分平坦换成 姿态/角速率+油门，配高推重比 iris 执行 loop/翻滚/倒飞。
推重比调参、PX4 限幅放开、接真规划器，见
[`docs/AEROBATIC_MIGRATION.md`](docs/AEROBATIC_MIGRATION.md)。

## 主要 Topic

| 用途 | Topic | 类型 |
| --- | --- | --- |
| 左目 IR | `/d435/infra1/image_rect_raw` | `sensor_msgs/Image` |
| 左目内参 | `/d435/infra1/camera_info` | `sensor_msgs/CameraInfo` |
| 右目 IR | `/d435/infra2/image_rect_raw` | `sensor_msgs/Image` |
| 右目内参 | `/d435/infra2/camera_info` | `sensor_msgs/CameraInfo` |
| RGB | `/d435/color/image_raw` | `sensor_msgs/Image` |
| 深度图 | `/d435/depth/image_raw` | `sensor_msgs/Image` |
| 深度点云 | `/d435/depth/points` | `sensor_msgs/PointCloud2` |
| IMU | `/uav/imu/data` | `sensor_msgs/Imu` |
| Mid-360 点云 | `/mid360/points` | `sensor_msgs/PointCloud2` |
| MAVROS 里程计 | `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` |
| MAVROS 位置指令 | `/mavros/setpoint_position/local` | `geometry_msgs/PoseStamped` |
| FAST-LIO 里程计 | `/Odometry` | `nav_msgs/Odometry` |
| FAST-LIO 配准点云 | `/cloud_registered` | `sensor_msgs/PointCloud2` |
| EGO-Planner 指令 | `/planning/pos_cmd` | `quadrotor_msgs/PositionCommand` |

## 算法接入建议

VINS-Fusion:

```yaml
image0_topic: /d435/infra1/image_rect_raw
image1_topic: /d435/infra2/image_rect_raw
imu_topic: /uav/imu/data
```

EgoPlanner:

```yaml
odom_topic: /Odometry
cloud_topic: /cloud_registered
```

FAST-LIO / WGOPlanner:

```yaml
imu_topic: /uav/imu/data
lidar_topic: /mid360/points
fallback_cloud_topic: /d435/depth/points
```

默认模型的 Mid-360 使用 Gazebo `libgazebo_ros_block_laser.so` 输出 PointCloud2，
可直接给 FAST-LIO 使用。如果要更接近真实 Livox 非重复扫描，运行
`install_sensor_plugins.sh` 安装 Livox 仿真插件，再把 FAST-LIO 的
`lid_topic` 切到 `/livox/lidar`。

一键启动 FAST-LIO + EGO-Planner:

```bash
roslaunch uav_sim_platform fastlio_ego.launch
# 或部署 ginger 后:
ginger ego
```

外部依赖需要先在 `~/catkin_ws/src` 中可见并编译：

```bash
# FAST-LIO 当前工作空间已检测到: ~/catkin_ws/src/FAST_LIO
# EGO-Planner 如未安装:
cd ~/catkin_ws/src
git clone https://github.com/ZJU-FAST-Lab/ego-planner-swarm.git
cd ~/catkin_ws
catkin build fast_lio ego_planner -j1
source devel/setup.bash
```

## 验证

```bash
rostopic list | grep -E "d435|mid360|livox|imu"
rosrun rqt_image_view rqt_image_view /d435/color/image_raw
rosrun rviz rviz
```
