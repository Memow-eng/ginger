#!/bin/bash
# ============================================================
#  ginger UAV simulation bundle deployer
#  安装所有仿真场景并创建 `ginger` 终端快捷命令。
#  本版新增: 数据驱动场景注册表 (config/scenes.list)、
#            室内/室外多场景、集群编队、特技飞行。
# ============================================================

set -e

GREEN='\033[0;32m'; CYAN='\033[0;36m'; YELLOW='\033[1;33m'
RED='\033[0;31m'; BOLD='\033[1m'; NC='\033[0m'

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CATKIN_WS="${CATKIN_WS:-$HOME/catkin_ws}"
UAV_SIM="$CATKIN_WS/src/ginger/uav_sim_platform"
SOURCE_PKG="$SCRIPT_DIR/uav_sim_platform"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
PX4_PARAMS="$PX4_DIR/build/px4_sitl_default/etc/init.d-posix/px4-rc.params"

banner() {
    echo ""
    echo -e "${CYAN}============================================================${NC}"
    echo -e "${CYAN}  ginger UAV Simulation Setup${NC}"
    echo -e "${CYAN}============================================================${NC}"
    echo ""
}
fail() { echo -e "${RED}ERROR:${NC} $1"; exit 1; }

install_sim_package() {
    [ -d "$SOURCE_PKG" ] || fail "missing source package: $SOURCE_PKG"
    echo -e "${YELLOW}[1/4] Installing uav_sim_platform into catkin workspace...${NC}"
    
    # 避免原路径与目标路径相同时（在 src/ginger 下执行）产生 cp 报错
    if [ "$SOURCE_PKG" != "$UAV_SIM" ]; then
        mkdir -p "$CATKIN_WS/src/ginger" "$UAV_SIM"
        cp -a "$SOURCE_PKG/." "$UAV_SIM/"
    else
        echo -e "  ${GREEN}info${NC} Package already in target directory, skipping copy."
    fi

    find "$UAV_SIM/scripts" -name '*.py' -exec chmod +x {} \; 2>/dev/null || true
    find "$UAV_SIM/scripts" -name '*.sh' -exec chmod +x {} \; 2>/dev/null || true
    echo -e "  ${GREEN}ok${NC} $UAV_SIM"
}

install_flat_worlds() {
    echo -e "${YELLOW}[2/4] Syncing all ginger world files...${NC}"
    mkdir -p "$UAV_SIM/worlds"
    [ -d "$SCRIPT_DIR/worlds" ] && cp -a "$SCRIPT_DIR/worlds/." "$UAV_SIM/worlds/"
    echo -e "  ${GREEN}ok${NC} worlds:"
    ls "$UAV_SIM/worlds"/*.world 2>/dev/null | sed 's#^.*/#    - #'
}

write_px4_sim_params() {
    echo -e "${YELLOW}[3/4] Installing optional PX4 simulation parameters...${NC}"
    if [ -d "$(dirname "$PX4_PARAMS")" ]; then
        if grep -Eq ">>> ginger (simulation|aerobatic) params >>>" "$PX4_PARAMS" 2>/dev/null; then
            echo -e "  ${GREEN}ok${NC} ginger parameter block already exists in $PX4_PARAMS"
        elif [ -f "$UAV_SIM/config/aerobatic_params.txt" ]; then
            {
                echo ""
                echo "# >>> ginger simulation params >>>"
                cat "$UAV_SIM/config/aerobatic_params.txt"
                echo "# <<< ginger simulation params <<<"
            } >> "$PX4_PARAMS"
            echo -e "  ${GREEN}ok${NC} appended ginger params to $PX4_PARAMS"
        else
            echo -e "  ${YELLOW}skip${NC} missing $UAV_SIM/config/aerobatic_params.txt"
        fi
    else
        echo -e "  ${YELLOW}skip${NC} PX4 SITL params dir not found: $(dirname "$PX4_PARAMS")"
    fi
}

write_ginger_launcher() {
    echo -e "${YELLOW}[4/4] Installing ginger launcher...${NC}"
    cat > "$HOME/ginger_sim.sh" << 'SIMEOF'
#!/bin/bash
set -e
CYAN='\033[0;36m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; BOLD='\033[1m'; NC='\033[0m'

CATKIN_WS="${CATKIN_WS:-$HOME/catkin_ws}"
UAV_SIM="$CATKIN_WS/src/ginger/uav_sim_platform"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
SCENES="$UAV_SIM/config/scenes.list"

mode="${1:-urban}"; [ "$#" -gt 0 ] && shift

scene_rows() { grep -vE '^[[:space:]]*#|^[[:space:]]*$' "$SCENES"; }

list_scenes() {
    echo -e "${CYAN}ginger 场景列表 (单机):${NC}"
    printf "  %-22s %-7s %s\n" "name" "type" "描述"
    printf "  %-22s %-7s %s\n" "----" "----" "----"
    scene_rows | while IFS='|' read -r name world x y z Y type desc extra; do
        printf "  %-22s %-7s %s\n" "$name" "$type" "$desc"
    done
    echo ""
    echo -e "${CYAN}特殊流程:${NC}"
    echo "  formation       多机集群编队 (先起多机, 再 formation_ctrl)"
    echo "  formation_grass 室外草地集群编队, 自动起飞巡航"
    echo "  formation_ctrl  启动编队控制器 (另一终端)"
    echo "  ego             FAST-LIO + EGO-Planner 避障飞行"
    echo "  military_patrol 军队风基地巡检/跟随航线"
    echo "  military_preview  军队风基地 Gazebo-only 动态预览"
    echo "  aerobatic_so3   SO3 顺滑预览门阵航迹 (无 PX4, 类 Aerobatic-Planner)"
    echo "  aerobatic       PX4 特技飞行 (loop/flip/split_s/roll/gate_course)"
    echo "  aerobatic_tune  调 PX4 iris 推重比/质量并写仿真参数"
    echo "  aerobatic_check 检查推重比、轨迹和 ROS/MAVROS 依赖"
    echo "  patrol          自动巡检航线"
}

show_help() {
    echo -e "${CYAN}ginger UAV Simulation${NC}\n"
    echo "用法:"
    echo "  ginger <scene> [roslaunch args]      启动场景 (见 ginger list)"
    echo "  ginger list                          列出所有场景"
    echo "  ginger <scene> gz                    仅 Gazebo 场景 (不起 PX4)"
    echo "  ginger formation [N]                 起 N 架做编队 (默认 6)"
    echo "  ginger formation_grass [N]           草地场景一键起飞编队"
    echo "  ginger formation_ctrl [N]            启动编队控制器"
    echo "  ginger ego [urban|white|world] [v]   FAST-LIO + EGO-Planner"
    echo "  ginger military_patrol               军队风基地巡检/跟随航线"
    echo "  ginger military_preview              Gazebo-only 动态预览"
    echo "  ginger aerobatic_so3 [maneuver]      SO3 顺滑预览 (默认 gate_course)"
    echo "  ginger aerobatic [maneuver] [t2w]    PX4 特技飞行 (loop/flip/split_s/roll/gate_course)"
    echo "  ginger aerobatic_tune [t2w] [mass]   修改 PX4 iris 推重比/质量"
    echo "  ginger aerobatic_check [t2w] [csv]   特技飞行前置检查"
    echo "  ginger patrol | patrol_scene         巡检航线 / 仅巡检场景"
    echo ""
    list_scenes
}

source_environment() {
    conda deactivate 2>/dev/null || true
    unset PYTHONHOME PYTHONPATH CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_EXE CONDA_PYTHON_EXE
    unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH
    unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_PACKAGE_PATH CMAKE_PREFIX_PATH
    unset ROS_MASTER_URI ROS_IP ROS_HOSTNAME GAZEBO_MASTER_URI
    unset GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH GAZEBO_RESOURCE_PATH LD_LIBRARY_PATH
    export PYTHONNOUSERSITE=1
    export ROS_MASTER_URI="http://localhost:11311"
    export ROS_IP="127.0.0.1"
    export GAZEBO_MASTER_URI="http://localhost:11345"
    export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:$HOME/.local/bin"
    if [ -f /opt/ros/noetic/setup.bash ]; then source /opt/ros/noetic/setup.bash
    elif [ -f /opt/ros/melodic/setup.bash ]; then source /opt/ros/melodic/setup.bash
    else echo -e "${YELLOW}WARN:${NC} ROS setup.bash not found under /opt/ros"; fi
    if [ -f "$CATKIN_WS/devel/setup.bash" ]; then source "$CATKIN_WS/devel/setup.bash"
    else echo -e "${YELLOW}WARN:${NC} catkin workspace not built: $CATKIN_WS/devel/setup.bash"; fi
    if [ -d "$PX4_DIR" ]; then
        cd "$PX4_DIR"
        if [ -f Tools/simulation/gazebo-classic/setup_gazebo.bash ]; then
            source Tools/simulation/gazebo-classic/setup_gazebo.bash "$(pwd)" "$(pwd)/build/px4_sitl_default"
            export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$(pwd):$(pwd)/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
        elif [ -f Tools/setup_gazebo.bash ]; then
            source Tools/setup_gazebo.bash "$(pwd)" "$(pwd)/build/px4_sitl_default"
            export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$(pwd):$(pwd)/Tools/sitl_gazebo"
        fi
        export GAZEBO_PLUGIN_PATH="/opt/ros/${ROS_DISTRO:-noetic}/lib:${GAZEBO_PLUGIN_PATH:-}"
    else echo -e "${YELLOW}WARN:${NC} PX4 dir not found: $PX4_DIR"; fi
}

lookup_scene() {
    local row; row="$(scene_rows | awk -F'|' -v n="$1" '$1==n{print; exit}')"
    [ -z "$row" ] && return 1
    IFS='|' read -r SC_NAME SC_WORLD SC_X SC_Y SC_Z SC_Y_YAW SC_TYPE SC_DESC SC_EXTRA <<< "$row"
    return 0
}

run_scene() {
    if ! lookup_scene "$1"; then return 2; fi
    shift
    local world="$UAV_SIM/worlds/$SC_WORLD"
    local spawn="x:=$SC_X y:=$SC_Y z:=$SC_Z Y:=$SC_Y_YAW"
    local extra="${SC_EXTRA:-}"
    extra="${extra//\{UAV_SIM\}/$UAV_SIM}"
    echo -e "${GREEN}scene:${NC} $SC_NAME  ${GREEN}world:${NC} $SC_WORLD  ${GREEN}spawn:${NC} ($SC_X,$SC_Y,$SC_Z,Y=$SC_Y_YAW)"
    if [ "${FORCE_GZ:-0}" = "1" ] || [ "$SC_TYPE" = "gz" ]; then
        roslaunch uav_sim_platform gazebo_only.launch world:="$world" $spawn $extra "$@"
    elif [ "$SC_TYPE" = "ego" ]; then
        roslaunch uav_sim_platform fastlio_ego.launch world:="$world" $spawn $extra "$@"
    else
        roslaunch uav_sim_platform sim_platform.launch world:="$world" $spawn $extra "$@"
    fi
}

resolve_ego_world() {
    case "$1" in
        ""|urban) echo "urban_vins_lio_world.world";;
        white) echo "white_obstacle_world.world";;
        *.world) echo "$1";;
        *)
            if lookup_scene "$1"; then echo "$SC_WORLD"
            else echo "$1.world"
            fi
            ;;
    esac
}

case "$mode" in help|-h|--help) show_help; exit 0;; list|--list) list_scenes; exit 0;; esac

clear 2>/dev/null || true
echo -e "${CYAN}============================================================${NC}"
echo -e "${CYAN}  ginger UAV Autonomous Simulation Platform${NC}"
echo -e "${CYAN}============================================================${NC}"
echo -e "  ${GREEN}D435 + Mid-360 + PX4 SITL | 室内/室外/编队/特技${NC}\n"
source_environment

FORCE_GZ=0
if [ "${!#}" = "gz" ]; then FORCE_GZ=1; set -- "${@:1:$(($#-1))}"; fi

case "$mode" in
    patrol)        roslaunch uav_sim_platform inspection_patrol.launch "$@";;
    patrol_scene|patrol-scene) roslaunch uav_sim_platform inspection_gazebo_only.launch "$@";;
    military_patrol|military-patrol|military) roslaunch uav_sim_platform military_patrol.launch "$@";;
    military_preview|military-preview|military_demo|military-demo)
        roslaunch uav_sim_platform military_patrol_preview.launch "$@";;
    gazebo)        roslaunch uav_sim_platform gazebo_only.launch "$@";;

    ego|ego_planner)
        ego_world="$(resolve_ego_world "${1:-urban}")"; [ "$#" -gt 0 ] && shift || true
        max_vel="${1:-2.0}";                         [ "$#" -gt 0 ] && shift || true
        echo -e "${YELLOW}FAST-LIO + EGO-Planner:${NC} $ego_world  max_vel=$max_vel"
        roslaunch uav_sim_platform fastlio_ego.launch \
            world:="$UAV_SIM/worlds/$ego_world" max_vel:="$max_vel" "$@"
        ;;

    formation)
        N="${1:-6}"; [ "$#" -gt 0 ] && shift || true
        echo -e "${YELLOW}起 $N 架 PX4 SITL 编队场...${NC}"
        echo -e "等各机 connected=True 后, 另开终端: ${BOLD}ginger formation_ctrl${NC}"
        NUM_UAV="$N" bash "$UAV_SIM/scripts/swarm/multi_sitl.sh" "$@"
        ;;
    formation_grass|grass_formation|formation-fly|formation_fly)
        N="${1:-6}"; [ "$#" -gt 0 ] && shift || true
        echo -e "${YELLOW}室外草地集群编队: $N 架, 自动起飞巡航...${NC}"
        WORLD="$UAV_SIM/worlds/swarm_grass_field.world" NUM_UAV="$N" AUTO_CTRL=1 PATTERN=grid \
            bash "$UAV_SIM/scripts/swarm/multi_sitl.sh" "$@"
        ;;
    formation_ctrl|formation-ctrl)
        N="${1:-6}"; [ "$#" -gt 0 ] && shift || true
        roslaunch uav_sim_platform swarm_formation.launch num_uav:="$N" "$@"
        ;;

    aerobatic_so3|aero-so3|aerobatic_preview|aero-preview)
        maneuver="${1:-gate_course}"; [ "$#" -gt 0 ] && shift || true
        case "$maneuver" in
            gate_course|planner_demo) duration="${AEROBATIC_DURATION:-9}";;
            *)                        duration="${AEROBATIC_DURATION:-4}";;
        esac
        csv="/tmp/ginger_${maneuver}.csv"
        echo -e "${YELLOW}SO3 预览: 生成 $maneuver 轨迹 -> $csv (duration=${duration}s)${NC}"
        python3 "$UAV_SIM/scripts/aerobatic/flip_traj.py" --maneuver "$maneuver" \
            --duration "$duration" --radius 4 --center 0 0 6 --out "$csv"
        roslaunch uav_sim_platform aerobatic_so3_replay.launch csv:="$csv" "$@"
        ;;

    aerobatic)
        maneuver="${1:-loop}"; [ "$#" -gt 0 ] && shift || true
        t2w="${1:-4.0}";       [ "$#" -gt 0 ] && shift || true
        case "$maneuver" in
            gate_course|planner_demo) duration="${AEROBATIC_DURATION:-9}";;
            *)                        duration="${AEROBATIC_DURATION:-4}";;
        esac
        csv="/tmp/ginger_${maneuver}.csv"
        echo -e "${YELLOW}生成 $maneuver 轨迹 -> $csv (duration=${duration}s, T2W=$t2w)${NC}"
        python3 "$UAV_SIM/scripts/aerobatic/flip_traj.py" --maneuver "$maneuver" \
            --duration "$duration" --radius 4 --center 0 0 6 --out "$csv"
        python3 "$UAV_SIM/scripts/aerobatic/preflight_check.py" --t2w "$t2w" --csv "$csv" --skip-runtime
        roslaunch uav_sim_platform aerobatic_flight.launch csv:="$csv" t2w:="$t2w" "$@"
        ;;

    aerobatic_tune|aero-tune|tune_t2w)
        t2w="${1:-4.0}"; [ "$#" -gt 0 ] && shift || true
        if [ "$#" -gt 0 ]; then
            mass="$1"; shift || true
            python3 "$UAV_SIM/scripts/aerobatic/tune_thrust_to_weight.py" \
                --target "$t2w" --mass "$mass" --auto-params --validate "$@"
        else
            python3 "$UAV_SIM/scripts/aerobatic/tune_thrust_to_weight.py" \
                --target "$t2w" --auto-params --validate "$@"
        fi
        ;;

    aerobatic_check|aero-check)
        t2w="${1:-4.0}"; [ "$#" -gt 0 ] && shift || true
        csv="${1:-}"; [ "$#" -gt 0 ] && shift || true
        if [ -n "$csv" ]; then
            python3 "$UAV_SIM/scripts/aerobatic/preflight_check.py" --t2w "$t2w" --csv "$csv" "$@"
        else
            python3 "$UAV_SIM/scripts/aerobatic/preflight_check.py" --t2w "$t2w" "$@"
        fi
        ;;

    *)
        if lookup_scene "$mode"; then
            run_scene "$mode" "$@"
        else
            echo -e "${YELLOW}未知场景:${NC} $mode"; echo ""; list_scenes; exit 2
        fi
        ;;
esac
SIMEOF
    chmod +x "$HOME/ginger_sim.sh"

    if ! grep -q "alias ginger=" "$HOME/.bashrc" 2>/dev/null; then
        { echo ""; echo "# ginger UAV simulation"; echo "alias ginger='bash ~/ginger_sim.sh'"; } >> "$HOME/.bashrc"
    fi
    if ! grep -q "\[ginger\]" "$HOME/.bashrc" 2>/dev/null; then
        echo 'export PS1="\[\033[0;36m\][ginger]\[\033[0m\] \[\033[0;32m\]\u@\h\[\033[0m\]:\[\033[0;34m\]\w\[\033[0m\]\$ "' >> "$HOME/.bashrc"
    fi
    echo -e "  ${GREEN}ok${NC} ~/ginger_sim.sh"
}

print_done() {
    echo ""
    echo -e "${GREEN}============================================================${NC}"
    echo -e "${GREEN}  ginger setup complete${NC}"
    echo -e "${GREEN}============================================================${NC}\n"
    echo -e "${BOLD}先编译:${NC}"
    echo "  cd $CATKIN_WS && catkin build && source devel/setup.bash"
    echo ""
    echo -e "${BOLD}打开新终端后:${NC}"
    echo "  ginger list                     # 看所有场景"
    echo "  ginger urban                    # 城市场景"
    echo "  ginger gx35                     # 空白场地查看 GX35 纯视觉涵道机"
    echo "  ginger ego                      # FAST-LIO + EGO-Planner 城市避障"
    echo "  ginger ego white 1.5            # 白障碍避障, 最大速度 1.5m/s"
    echo "  ginger indoor_office            # 室内办公区"
    echo "  ginger xtdrone_dense            # 高密度室内街区/仓库/门架综合场"
    echo "  ginger outdoor_forest           # 室外树林"
    echo "  ginger military_patrol          # 军队风基地巡检/跟随航线"
    echo "  ginger military_preview         # 军队风基地动态预览 (不起 PX4)"
    echo "  ginger military_scene           # 仅看军队风基地场景 (不起 PX4)"
    echo "  ginger indoor_maze gz           # 仅看迷宫场景 (不起 PX4)"
    echo "  ginger formation 6              # 起 6 架编队 (另开终端 ginger formation_ctrl)"
    echo "  ginger formation_grass 6        # 室外草地场景, 自动起飞并巡航编队"
    echo "  ginger aerobatic_so3            # SO3 顺滑预览门阵航迹 (无 PX4)"
    echo "  ginger aerobatic_tune 4.0 1.2   # 特技前: 调 iris 推重比/质量并写 PX4 参数"
    echo "  ginger aerobatic gate_course 4.0 # PX4 执行门阵航迹, T2W=4"
    echo ""
    echo -e "${BOLD}特技前置一次性设置:${NC} 见 uav_sim_platform/docs/AEROBATIC_MIGRATION.md"
}

banner
install_sim_package
install_flat_worlds
write_px4_sim_params
write_ginger_launcher
print_done
