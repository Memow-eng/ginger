#!/bin/bash
# ============================================================
#  UAV Simulation Platform - Setup Script
#  
#  This script sets up the complete environment:
#  1. Checks dependencies (ROS, PX4, MAVROS, Gazebo)
#  2. Builds the catkin workspace
#  3. Configures environment variables
#
#  Usage:
#    chmod +x setup.sh
#    ./setup.sh
# ============================================================

set -e

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

echo -e "${CYAN}"
echo "============================================================"
echo "  UAV Simulation Platform - Setup"
echo "  PX4 + Gazebo + Stereo Camera + LiDAR"
echo "============================================================"
echo -e "${NC}"

# ---- Check ROS ----
echo -e "${YELLOW}[1/6] Checking ROS installation...${NC}"
if [ -z "$ROS_DISTRO" ]; then
    echo -e "${RED}ERROR: ROS not found. Please install ROS first.${NC}"
    echo "  For Ubuntu 20.04: sudo apt install ros-noetic-desktop-full"
    echo "  For Ubuntu 18.04: sudo apt install ros-melodic-desktop-full"
    exit 1
fi
echo -e "${GREEN}  ROS $ROS_DISTRO found${NC}"

# ---- Check Gazebo ----
echo -e "${YELLOW}[2/6] Checking Gazebo...${NC}"
if ! command -v gazebo &> /dev/null; then
    echo -e "${RED}ERROR: Gazebo not found.${NC}"
    echo "  sudo apt install gazebo11 libgazebo11-dev"
    exit 1
fi
GAZEBO_VER=$(gazebo --version 2>/dev/null | head -1 | grep -oP '[\d.]+' || echo "unknown")
echo -e "${GREEN}  Gazebo $GAZEBO_VER found${NC}"

# ---- Check PX4 ----
echo -e "${YELLOW}[3/6] Checking PX4-Autopilot...${NC}"
PX4_DIR="$HOME/PX4-Autopilot"
if [ ! -d "$PX4_DIR" ]; then
    echo -e "${YELLOW}  PX4-Autopilot not found at $PX4_DIR${NC}"
    echo "  Would you like to clone it? (y/n)"
    read -r answer
    if [ "$answer" = "y" ]; then
        echo "  Cloning PX4-Autopilot..."
        git clone https://github.com/PX4/PX4-Autopilot.git --recursive "$PX4_DIR"
        cd "$PX4_DIR"
        bash ./Tools/setup/ubuntu.sh --no-nuttx
        DONT_RUN=1 make px4_sitl_default gazebo
        cd -
    else
        echo -e "${YELLOW}  Skipping PX4. You can still use gazebo_only.launch${NC}"
    fi
else
    echo -e "${GREEN}  PX4-Autopilot found at $PX4_DIR${NC}"
fi

# ---- Install MAVROS ----
echo -e "${YELLOW}[4/6] Checking MAVROS...${NC}"
if ! rospack find mavros &> /dev/null 2>&1; then
    echo "  Installing MAVROS..."
    sudo apt-get install -y \
        ros-${ROS_DISTRO}-mavros \
        ros-${ROS_DISTRO}-mavros-extras
    # Install GeographicLib datasets
    sudo /opt/ros/${ROS_DISTRO}/lib/mavros/install_geographiclib_datasets.sh
else
    echo -e "${GREEN}  MAVROS found${NC}"
fi

# ---- Install other dependencies ----
echo -e "${YELLOW}[5/6] Installing ROS dependencies...${NC}"
sudo apt-get install -y \
    ros-${ROS_DISTRO}-gazebo-ros-pkgs \
    ros-${ROS_DISTRO}-gazebo-ros-control \
    ros-${ROS_DISTRO}-cv-bridge \
    ros-${ROS_DISTRO}-image-transport \
    ros-${ROS_DISTRO}-tf2-ros \
    ros-${ROS_DISTRO}-rviz \
    2>/dev/null || true
echo -e "${GREEN}  Dependencies installed${NC}"

# ---- Build workspace ----
echo -e "${YELLOW}[6/6] Building catkin workspace...${NC}"

# Determine workspace root (one level above src/)
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/../../.." && pwd)"

cd "$WS_DIR"
catkin_make

echo ""
echo -e "${GREEN}============================================================${NC}"
echo -e "${GREEN}  Setup Complete!${NC}"
echo -e "${GREEN}============================================================${NC}"
echo ""
echo -e "  Source the workspace:"
echo -e "    ${CYAN}source $WS_DIR/devel/setup.bash${NC}"
echo ""
echo -e "  Add to ~/.bashrc for auto-sourcing:"
echo -e "    ${CYAN}echo 'source $WS_DIR/devel/setup.bash' >> ~/.bashrc${NC}"
echo ""
echo -e "  ${YELLOW}Quick Start:${NC}"
echo -e "    # Full simulation (PX4 + Gazebo + MAVROS):"
echo -e "    ${CYAN}roslaunch uav_sim_platform sim_platform.launch${NC}"
echo ""
echo -e "    # Gazebo only (no PX4 needed):"
echo -e "    ${CYAN}roslaunch uav_sim_platform gazebo_only.launch${NC}"
echo ""
echo -e "    # Run MPC control demo (in a new terminal):"
echo -e "    ${CYAN}rosrun uav_sim_platform mpc_control_demo.py${NC}"
echo ""
echo -e "    # With RViz visualization:"
echo -e "    ${CYAN}roslaunch uav_sim_platform sim_platform.launch rviz:=true${NC}"
echo ""
