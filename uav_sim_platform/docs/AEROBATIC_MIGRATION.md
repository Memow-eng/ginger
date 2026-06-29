# Aerobatic-Planner → Gazebo 迁移指南

把 ZJU-FAST-Lab 的 [Aerobatic-Planner](https://github.com/ZJU-FAST-Lab/Aerobatic-Planner)
（论文 *Unlocking Aerobatic Potential of Quadcopters*, Science Robotics）的特技轨迹，
在本平台的 **Gazebo Classic / PX4 SITL** 里复现出来：先用无 PX4 的
SO3 replay 顺滑预览 `gate_course/planner_demo` 门阵航迹，再用 PX4 姿态目标桥执行
loop / flip / split-S / 桶滚 / 门阵轨迹。

> 上游 Aerobatic-Planner 采用 **GPL-3.0**，原生用 **Unity** 做可视化与执行。
> 本目录下的桥接 / 平坦映射 / 轨迹生成代码均为 ginger 原创实现，不含上游源码，
> 仅在“轨迹格式 / 接口”层与其对齐。要用真规划器时按下文第 5 节接入即可。

---

## 0. 为什么仿真里“肚皮朝天”、为什么要改推重比

特技轨迹（尤其 loop 顶点）需要机体大角度翻转，甚至**完全倒置**（推力方向朝下）。
这本身是对的——loop 顶点就应该是“肚皮朝天”。问题在两点：

1. **执行接口不对**：位置环（setpoint_position）发不出倒置姿态。必须改用
   **姿态 + 机体角速率 + 油门**（mavros `setpoint_raw/attitude`）。
2. **机动性不够**：默认 PX4 iris 推重比 **T2W ≈ 1.8**，loop 顶点要 ≥ 3，
   桶滚/急翻更高。推力顶不住，轨迹就“翻不过去”然后掉下来。

解决：① 用微分平坦把轨迹换成姿态/角速率+油门（`diff_flat.py` + `aerobatic_bridge.py`）；
② 把 iris 的**推重比调高**（`tune_thrust_to_weight.py`，改电机推力常数 / 质量）；
③ 放开 PX4 的姿态/角速率限幅与失效保护（`config/aerobatic_params.txt`）。
这套就是社区里在仿真中飞特技的常规做法。

---

## 1. 调高推重比（核心一步）

```bash
cd ~/catkin_ws/src/ginger/uav_sim_platform/scripts/aerobatic

# 先看当前 iris 的推重比
python3 tune_thrust_to_weight.py --inspect

# 调到 T2W=4.0 (改电机 motorConstant, 自动备份原 sdf)
python3 tune_thrust_to_weight.py --target 4.0

# 也可同时把质量降到 1.2kg 再补足推力，惯量会按质量等比缩放
python3 tune_thrust_to_weight.py --target 4.0 --mass 1.2 --auto-params --validate

# 部署 ginger 后的等价快捷命令
ginger aerobatic_tune 4.0 1.2

# 还原
python3 tune_thrust_to_weight.py --restore
```

原理：单旋翼最大推力 `F = motorConstant · maxRotVelocity²`，四旋翼总推力 `T = 4F`，
`T2W = T / (m·g)`。脚本按目标 T2W 反算 `motorConstant` 并就地改写 PX4 的 `iris.sdf`。
改完**重启 PX4 SITL** 生效。

> 若你的 PX4 里 iris 是 `.sdf.jinja` 模板（含变量），脚本会提示；
> 可对渲染后的 `iris.sdf` 用 `--sdf` 指定，或直接编辑模板里的常数。

---

## 2. 放开 PX4 限幅与失效保护

```bash
cat ~/catkin_ws/src/ginger/uav_sim_platform/config/aerobatic_params.txt >> \
  ~/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/px4-rc.params
```

放开了角速率上限（roll/pitch →1800°/s，yaw →720°/s）、最大倾角（→89°）、
油门上限（→1.0）、开 **airmode**
（大机动下保住姿态权限），并关掉 SITL 里碍事的 OFFBOARD/RC/电池失效保护。
其中 `FD_FAIL_R/P=0` 是为了避免 loop/roll 这种主动大姿态被 PX4 普通飞行
failure detector 误判成 `Attitude failure`。
重启 SITL 生效。（这些是仿真激进设置，**别原样上真机**。）

---

## 3. 先跑 SO3 顺滑预览

这是最像上游 Aerobatic-Planner/Unity 演示的路径：不启动 PX4、不解锁、不走动力学闭环，
只读取同一份全状态 CSV，通过微分平坦换成 SO3 姿态，然后把 `iris_aerobatic`
模型沿轨迹放进 Gazebo。它适合先确认门阵、姿态和镜头效果。

```bash
# 默认 gate_course: 红色训练垫 + 彩色门阵 + 顺滑 SO3 姿态
ginger aerobatic_so3

# 等价显式命令
ginger aerobatic_so3 gate_course

# 也可以预览 loop / roll / split_s
ginger aerobatic_so3 loop
```

手动分步：

```bash
python3 scripts/aerobatic/flip_traj.py --maneuver gate_course --duration 9 \
        --out /tmp/ginger_gate_course.csv
roslaunch uav_sim_platform aerobatic_so3_replay.launch \
        csv:=/tmp/ginger_gate_course.csv
```

这一步故意绕过 PX4，所以飞得会像规划器回放一样丝滑；它验证的是“轨迹接口 +
SO3 姿态 + Gazebo 场景”。要验证电机推力、PX4 控制器和 OFFBOARD 执行，再跑下一节。

## 4. PX4 一键飞特技

```bash
# loop（默认）, T2W=4
ginger aerobatic loop 4.0

# 也可: flip / split_s / roll / gate_course
ginger aerobatic split_s 4.5

# Aerobatic-Planner 风格门阵航迹, 默认 9s
ginger aerobatic gate_course 4.0
```

`ginger aerobatic` 会先用 `flip_traj.py` 生成该机动的全状态轨迹 CSV，再启动
`aerobatic_flight.launch`：拉起 Gazebo + 高推重比 `iris_aerobatic` + mavros，
然后 `aerobatic_bridge.py` 完成 解锁 → OFFBOARD → 飞到起点 → 沿轨迹高频
（100Hz）下发姿态/角速率+油门 → 跑完改出悬停。

手动分步（等价）：
```bash
python3 scripts/aerobatic/flip_traj.py --maneuver loop --radius 4 --duration 4 \
        --center 0 0 6 --out /tmp/loop.csv
roslaunch uav_sim_platform aerobatic_flight.launch csv:=/tmp/loop.csv t2w:=4.0
```

`flip_traj.py` 会顺带报告该机动**所需最小推重比**和峰值油门，照着把 T2W 调够即可。

启动前也可以单独跑预检：
```bash
ginger aerobatic_check 4.0 /tmp/ginger_loop.csv
```

---

## 5. 接入真正的 Aerobatic-Planner

桥接层是**规划器无关**的，两种接法：

**A. 离线 CSV**：把 Aerobatic-Planner 采样导出的轨迹写成同样列
`t,px,py,pz,vx,vy,vz,ax,ay,az,jx,jy,jz,yaw,yaw_rate`，然后
`ginger aerobatic` / `aerobatic_flight.launch csv:=你的.csv`。

**B. 在线话题**：真规划器在线发布全状态时，让 bridge 订阅它。上游
`traj_server.launch` 默认把 `~/position_command` remap 到 `/position_cmd`：
```bash
roslaunch uav_sim_platform aerobatic_flight.launch csv:= topic:=/position_cmd t2w:=4.0
```
`aerobatic_bridge.py` 已支持 `quadrotor_msgs/PositionCommand`（position / velocity /
acceleration / yaw，含 jerk 时一并用）。若上游是别的消息类型，只改 `_cmd_cb` 一处即可，
平坦映射与下发逻辑不变。

> 编译真规划器需要 Ubuntu 20.04 + ROS Noetic + Eigen 等，按其 README `catkin_make`。
> 本平台只负责“把它的轨迹在 Gazebo+PX4 上执行”这一段。

---

## 文件一览

| 文件 | 作用 |
|---|---|
| `scripts/aerobatic/diff_flat.py` | 微分平坦：全状态 → 姿态/角速率/油门（含倒置） |
| `scripts/aerobatic/flip_traj.py` | 解析生成 loop/flip/split_s/roll 全状态轨迹 CSV |
| `scripts/aerobatic/so3_replay.py` | Gazebo SO3 轨迹回放（无 PX4，顺滑预览） |
| `scripts/aerobatic/aerobatic_bridge.py` | 轨迹/话题 → mavros AttitudeTarget 执行 |
| `scripts/aerobatic/tune_thrust_to_weight.py` | 改 iris 电机/质量到目标推重比 |
| `scripts/aerobatic/preflight_check.py` | 检查 iris 推重比、CSV 轨迹和 ROS/MAVROS 依赖 |
| `config/aerobatic_params.txt` | PX4 放开限幅 + 关失效保护 |
| `models/iris_aerobatic/` | 轻载（仅 FPV+IMU）高推重比机型 |
| `worlds/aerobatic_arena.world` | Aerobatic-Planner 风格红色训练垫 + 彩色门阵特技场 |
| `launch/aerobatic_so3_replay.launch` | Gazebo-only SO3 顺滑预览 |
| `launch/aerobatic_flight.launch` | 上面这些的总装 launch |

---

## 安全提醒

以上推重比放大、限幅放开、失效保护关闭，都是**为了在仿真里复现特技动作**。
这些设置不代表真机可行，请勿原样用于真实飞行器。
