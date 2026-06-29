#!/bin/bash
# ============================================================================
#  multi_sitl.sh — 起 N 架 PX4 SITL + Gazebo + 命名空间化 mavros (uav0..uavN-1)
#  借鉴 XTDrone / PX4 sitl_multiple_run 的多机约定:
#    实例 i: 仿真 TCP 4560+i, MAVLink 本地 14540+i / 远端 14580+i,
#           MAV_SYS_ID = i+1, mavros 命名空间 /uav{i}
#  起飞编队由 formation_control.py 接管 (走各机 /uav{i}/mavros)。
#
#  用法:
#    ./multi_sitl.sh                 # 默认 6 架, 编队场
#    NUM_UAV=4 ./multi_sitl.sh
#    WORLD=/abs/path.world NUM_UAV=6 ./multi_sitl.sh
#    AUTO_CTRL=1 NUM_UAV=6 ./multi_sitl.sh  # 自动启动编队控制器
# ============================================================================
set -e

NUM_UAV="${NUM_UAV:-6}"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
CATKIN_WS="${CATKIN_WS:-$HOME/catkin_ws}"
if [ -z "${UAV_SIM:-}" ]; then
    if [ -d "$CATKIN_WS/src/ginger/uav_sim_platform" ]; then
        UAV_SIM="$CATKIN_WS/src/ginger/uav_sim_platform"
    else
        UAV_SIM="$CATKIN_WS/src/uav_sim_platform"
    fi
fi
WORLD="${WORLD:-$UAV_SIM/worlds/swarm_grass_field.world}"
VEHICLE="${VEHICLE:-iris}"
SIM_MODEL="${SIM_MODEL:-gazebo-classic_${VEHICLE}}"
SPACING="${SPACING:-3.0}"
GUI="${GUI:-true}"
AUTO_CTRL="${AUTO_CTRL:-0}"
CTRL_DELAY="${CTRL_DELAY:-$((20 + NUM_UAV * 5))}"
PATTERN="${PATTERN:-grid}"
FORMATION_CONFIG="${FORMATION_CONFIG:-$UAV_SIM/config/formation_patterns.yaml}"
TMP_MODEL_DIR="${TMP_MODEL_DIR:-/tmp/ginger_swarm_models}"

# 起飞阵位: 3 列网格, y=-18 一带, 与 formation_patterns.yaml 的 leader 起点对齐
spawn_xy() {
    local i=$1
    local col=$(( i % 3 ))
    local row=$(( i / 3 ))
    echo "$(python3 -c "print(($col-1)*$SPACING)") $(python3 -c "print(-18 + $row*$SPACING)")"
}

[ -d "$PX4_DIR" ] || { echo "找不到 PX4: $PX4_DIR"; exit 1; }

source /opt/ros/${ROS_DISTRO:-noetic}/setup.bash
[ -f "$CATKIN_WS/devel/setup.bash" ] && source "$CATKIN_WS/devel/setup.bash"

cd "$PX4_DIR"
source Tools/simulation/gazebo-classic/setup_gazebo.bash "$(pwd)" "$(pwd)/build/px4_sitl_default" 2>/dev/null \
  || source Tools/setup_gazebo.bash "$(pwd)" "$(pwd)/build/px4_sitl_default"
export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$(pwd):$(pwd)/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
export GAZEBO_MODEL_PATH="$UAV_SIM/models:$GAZEBO_MODEL_PATH"

IRIS_SDF="$PX4_DIR/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris/iris.sdf"
[ -f "$IRIS_SDF" ] || IRIS_SDF="$PX4_DIR/Tools/sitl_gazebo/models/iris/iris.sdf"
[ -f "$IRIS_SDF" ] || { echo "找不到 PX4 iris.sdf"; exit 1; }
mkdir -p "$TMP_MODEL_DIR"

echo "启动 Gazebo (world=$WORLD) ..."
roslaunch gazebo_ros empty_world.launch world_name:="$WORLD" gui:="$GUI" paused:=false use_sim_time:=true &
sleep 6

for (( i=0; i<NUM_UAV; i++ )); do
    read -r X Y <<< "$(spawn_xy $i)"
    sysid=$(( i + 1 ))
    udp_offboard=$(( 14540 + i ))
    udp_remote=$(( 14580 + i ))
    udp_sim=$(( 14560 + i ))
    udp_qgc=$(( 14550 + i ))
    sim_tcp=$(( 4560 + i ))
    sdf_i="$TMP_MODEL_DIR/iris_${i}.sdf"
    echo "  uav$i  pos=($X,$Y)  sysid=$sysid  sim_tcp=$sim_tcp  mavros=14540+$i"

    sed \
        -e "s#<model name='iris'>#<model name='iris_${i}'>#" \
        -e "s#<mavlink_tcp_port>4560</mavlink_tcp_port>#<mavlink_tcp_port>${sim_tcp}</mavlink_tcp_port>#" \
        -e "s#<mavlink_udp_port>14560</mavlink_udp_port>#<mavlink_udp_port>${udp_sim}</mavlink_udp_port>#" \
        -e "s#<qgc_udp_port>14550</qgc_udp_port>#<qgc_udp_port>${udp_qgc}</qgc_udp_port>#" \
        -e "s#<sdk_udp_port>14540</sdk_udp_port>#<sdk_udp_port>${udp_offboard}</sdk_udp_port>#" \
        "$IRIS_SDF" > "$sdf_i"

    # --- PX4 SITL 实例 i ---
    working_dir="$PX4_DIR/build/px4_sitl_default/instance_$i"
    mkdir -p "$working_dir"
    pushd "$working_dir" >/dev/null
    PX4_SIM_MODEL="$SIM_MODEL" \
    "$PX4_DIR/build/px4_sitl_default/bin/px4" -i "$i" -d \
        "$PX4_DIR/build/px4_sitl_default/etc" \
        -w sitl_${VEHICLE}_$i \
        -s "$PX4_DIR/build/px4_sitl_default/etc/init.d-posix/rcS" >/tmp/px4_$i.log 2>&1 &
    popd >/dev/null

    # --- 在 Gazebo 里 spawn 第 i 架 iris (连到实例 i 的仿真 TCP 端口) ---
    rosrun gazebo_ros spawn_model -sdf \
        -file "$sdf_i" \
        -model "iris_$i" -x "$X" -y "$Y" -z 0.1 \
        -robot_namespace "/uav$i" >/tmp/spawn_iris_$i.log 2>&1 &

    # --- 该机的 mavros (命名空间 uav{i}) ---
    ROS_NAMESPACE="uav$i" roslaunch mavros px4.launch \
        fcu_url:="udp://:${udp_offboard}@localhost:${udp_remote}" \
        tgt_system:="$sysid" tgt_component:=1 \
        >/tmp/mavros_$i.log 2>&1 &
    sleep 3
done

echo ""
echo "已起 $NUM_UAV 架。"
if [ "$AUTO_CTRL" = "1" ]; then
    echo "${CTRL_DELAY}s 后自动启动编队控制器 ..."
    (
        sleep "$CTRL_DELAY"
        rosrun uav_sim_platform formation_control.py _config:="$FORMATION_CONFIG" _num_uav:="$NUM_UAV" _pattern:="$PATTERN"
    ) &
else
    echo "等各机 /uavK/mavros/state connected=True 后, 另开终端运行:"
    echo "  rosrun uav_sim_platform formation_control.py"
fi
echo "切换队形:  rostopic pub /formation/pattern std_msgs/String \"data: 'circle'\" -1"
wait
