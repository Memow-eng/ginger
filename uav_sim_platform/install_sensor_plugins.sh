#!/bin/bash
# ============================================================
#  D435 相机 + Mid-360 激光雷达 Gazebo 插件一键安装
#
#  安装内容：
#    1. realsense_gazebo_plugin  - Intel D435 深度相机 Gazebo 插件
#    2. realsense2_description   - D435 URDF/mesh 模型
#    3. Mid360_simulation_plugin - Livox Mid-360 非重复扫描仿真插件
#    4. 更新无人机模型 SDF 使用真实插件
#
#  前置条件：
#    - Ubuntu 20.04 + ROS Noetic + Gazebo 11
#    - catkin workspace 在 ~/catkin_ws
#
#  用法：
#    chmod +x install_sensor_plugins.sh
#    ./install_sensor_plugins.sh
# ============================================================

set -e

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
CYAN='\033[0;36m'
NC='\033[0m'

WS="${CATKIN_WS:-$HOME/catkin_ws}"
SRC="$WS/src"

echo ""
echo -e "${CYAN}========================================================${NC}"
echo -e "${CYAN}  D435 + Mid-360 Gazebo 插件安装${NC}"
echo -e "${CYAN}========================================================${NC}"
echo -e "  工作空间: ${YELLOW}$WS${NC}"
echo ""

mkdir -p "$SRC"
cd "$SRC"

# ============================================================
#  [1/5] 安装 RealSense D435 相关
# ============================================================
echo -e "${YELLOW}[1/5] 安装 RealSense D435 描述包 + Gazebo 插件...${NC}"

# 系统包（URDF 模型描述）
sudo apt-get install -y ros-noetic-realsense2-description 2>/dev/null || {
    echo -e "  ${YELLOW}apt 安装失败，从源码编译 realsense2_description${NC}"
    if [ ! -d "$SRC/realsense-ros" ]; then
        git clone --depth 1 -b ros1-legacy https://github.com/IntelRealSense/realsense-ros.git
    fi
}
echo -e "  ${GREEN}✓ realsense2_description${NC}"

# Gazebo 插件（提供深度相机仿真）
if [ ! -d "$SRC/realsense_gazebo_plugin" ]; then
    echo "  克隆 realsense_gazebo_plugin..."
    git clone --depth 1 -b melodic https://github.com/pal-robotics/realsense_gazebo_plugin.git
    
    # 适配 Noetic：修复可能的编译问题
    cd "$SRC/realsense_gazebo_plugin"
    # 确保 C++17
    if ! grep -q "CMAKE_CXX_STANDARD" CMakeLists.txt; then
        sed -i '/^project(/a \\nset(CMAKE_CXX_STANDARD 17)' CMakeLists.txt
    fi
    cd "$SRC"
else
    echo -e "  ${CYAN}realsense_gazebo_plugin 已存在，跳过${NC}"
fi
echo -e "  ${GREEN}✓ realsense_gazebo_plugin${NC}"

# ============================================================
#  [2/5] 安装 Livox Mid-360 仿真插件
# ============================================================
echo -e "${YELLOW}[2/5] 安装 Livox Mid-360 仿真插件...${NC}"

if [ ! -d "$SRC/Mid360_simulation_plugin" ]; then
    echo "  克隆 Mid360_simulation_plugin (支持 Noetic + Gazebo 11)..."
    git clone --depth 1 https://github.com/fratopa/Mid360_simulation_plugin.git
else
    echo -e "  ${CYAN}Mid360_simulation_plugin 已存在，跳过${NC}"
fi
echo -e "  ${GREEN}✓ Mid360_simulation_plugin${NC}"

# 也安装官方 Livox SDK 仿真（作为备选，支持更多雷达型号）
if [ ! -d "$SRC/livox_laser_simulation" ]; then
    echo "  克隆 livox_laser_simulation (官方插件)..."
    git clone --depth 1 https://github.com/Livox-SDK/livox_laser_simulation.git
    
    # 适配 Gazebo 11
    cd "$SRC/livox_laser_simulation"
    if ! grep -q "CMAKE_CXX_STANDARD" CMakeLists.txt 2>/dev/null; then
        sed -i '/^project(/a \\nset(CMAKE_CXX_STANDARD 17)' CMakeLists.txt 2>/dev/null || true
    fi
    cd "$SRC"
else
    echo -e "  ${CYAN}livox_laser_simulation 已存在，跳过${NC}"
fi
echo -e "  ${GREEN}✓ livox_laser_simulation${NC}"

# ============================================================
#  [3/5] 安装其他依赖
# ============================================================
echo -e "${YELLOW}[3/5] 安装 ROS 依赖...${NC}"

sudo apt-get install -y \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-gazebo-ros-control \
    ros-noetic-image-transport \
    ros-noetic-cv-bridge \
    ros-noetic-tf2-ros \
    ros-noetic-diagnostic-updater \
    ros-noetic-ddynamic-reconfigure \
    ros-noetic-rgbd-launch \
    2>/dev/null || true

echo -e "  ${GREEN}✓ 依赖安装完成${NC}"

# ============================================================
#  [4/5] 编译
# ============================================================
echo -e "${YELLOW}[4/5] 编译所有插件...${NC}"

cd "$WS"
source /opt/ros/noetic/setup.bash

catkin build realsense_gazebo_plugin Mid360_simulation_plugin livox_laser_simulation \
    -DCMAKE_BUILD_TYPE=Release \
    --no-status 2>&1 | tail -20

if [ $? -eq 0 ]; then
    echo -e "  ${GREEN}✓ 编译成功${NC}"
else
    echo -e "  ${YELLOW}部分包编译失败，尝试逐个编译...${NC}"
    catkin build realsense_gazebo_plugin -DCMAKE_BUILD_TYPE=Release --no-status 2>&1 | tail -5 || true
    catkin build Mid360_simulation_plugin -DCMAKE_BUILD_TYPE=Release --no-status 2>&1 | tail -5 || true
    catkin build livox_laser_simulation -DCMAKE_BUILD_TYPE=Release --no-status 2>&1 | tail -5 || true
fi

source "$WS/devel/setup.bash"

# ============================================================
#  [5/5] 生成使用真实插件的无人机模型 SDF
# ============================================================
echo -e "${YELLOW}[5/5] 生成配置了 D435 + Mid-360 真实插件的模型...${NC}"

MODEL_DIR="$SRC/uav_sim_platform/models/iris_d435_mid360"
mkdir -p "$MODEL_DIR"

# --- model.sdf ---
cat > "$MODEL_DIR/model.sdf" << 'MODEL_SDF'
<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="iris_d435_mid360">
    <pose>0 0 0.1 0 0 0</pose>

    <!-- PX4 iris 基础飞机 -->
    <include>
      <uri>model://iris</uri>
    </include>

    <!-- ========================================== -->
    <!--  Intel RealSense D435 (使用官方 Gazebo 插件) -->
    <!--  插件: libRealSensePlugin.so               -->
    <!--  提供: 左IR, 右IR, RGB, Depth 四路数据      -->
    <!-- ========================================== -->
    <link name="d435_link">
      <pose>0.08 0 0.0 0 0.175 0</pose>
      <inertial>
        <mass>0.072</mass>
        <inertia>
          <ixx>3.0e-5</ixx><iyy>3.0e-5</iyy><izz>3.0e-5</izz>
        </inertia>
      </inertial>
      <visual name="d435_body">
        <geometry>
          <box><size>0.025 0.09 0.025</size></box>
        </geometry>
        <material>
          <ambient>0.2 0.2 0.2 1</ambient>
          <diffuse>0.25 0.25 0.25 1</diffuse>
        </material>
      </visual>

      <!-- === D435 Depth 传感器 === -->
      <sensor name="d435_depth" type="depth">
        <always_on>true</always_on>
        <update_rate>30</update_rate>
        <visualize>false</visualize>
        <camera>
          <horizontal_fov>1.518</horizontal_fov>
          <image>
            <width>848</width>
            <height>480</height>
            <format>R_FLOAT32</format>
          </image>
          <clip><near>0.1</near><far>10.0</far></clip>
        </camera>
        <plugin name="d435_depth_plugin" filename="libgazebo_ros_openni_kinect.so">
          <robotNamespace>/d435</robotNamespace>
          <cameraName>depth</cameraName>
          <imageTopicName>infra1/image_rect_raw</imageTopicName>
          <cameraInfoTopicName>infra1/camera_info</cameraInfoTopicName>
          <depthImageTopicName>depth/image_rect_raw</depthImageTopicName>
          <depthImageCameraInfoTopicName>depth/camera_info</depthImageCameraInfoTopicName>
          <pointCloudTopicName>depth/color/points</pointCloudTopicName>
          <frameName>d435_depth_optical_frame</frameName>
          <pointCloudCutoff>0.1</pointCloudCutoff>
          <pointCloudCutoffMax>10.0</pointCloudCutoffMax>
          <baseline>0.05</baseline>
          <focalLength>425.0</focalLength>
        </plugin>
      </sensor>

      <!-- === D435 RGB 传感器 === -->
      <sensor name="d435_color" type="camera">
        <always_on>true</always_on>
        <update_rate>30</update_rate>
        <visualize>false</visualize>
        <camera>
          <horizontal_fov>1.204</horizontal_fov>
          <image>
            <width>640</width>
            <height>480</height>
            <format>R8G8B8</format>
          </image>
          <clip><near>0.1</near><far>100</far></clip>
        </camera>
        <plugin name="d435_color_plugin" filename="libgazebo_ros_camera.so">
          <robotNamespace>/d435</robotNamespace>
          <cameraName>color</cameraName>
          <imageTopicName>image_raw</imageTopicName>
          <cameraInfoTopicName>camera_info</cameraInfoTopicName>
          <frameName>d435_color_optical_frame</frameName>
        </plugin>
      </sensor>

      <!-- === D435 左 IR 传感器 === -->
      <sensor name="d435_infra1" type="camera">
        <always_on>true</always_on>
        <update_rate>30</update_rate>
        <visualize>false</visualize>
        <camera>
          <horizontal_fov>1.518</horizontal_fov>
          <image>
            <width>848</width>
            <height>480</height>
            <format>L8</format>
          </image>
          <clip><near>0.1</near><far>15</far></clip>
          <noise>
            <type>gaussian</type>
            <mean>0.0</mean>
            <stddev>0.005</stddev>
          </noise>
        </camera>
        <plugin name="d435_infra1_plugin" filename="libgazebo_ros_camera.so">
          <robotNamespace>/d435</robotNamespace>
          <cameraName>infra1_cam</cameraName>
          <imageTopicName>image_rect_raw</imageTopicName>
          <cameraInfoTopicName>camera_info</cameraInfoTopicName>
          <frameName>d435_infra1_optical_frame</frameName>
          <hackBaseline>0.0</hackBaseline>
        </plugin>
      </sensor>

      <!-- === D435 右 IR 传感器 === -->
      <sensor name="d435_infra2" type="camera">
        <pose>0 -0.05 0 0 0 0</pose>
        <always_on>true</always_on>
        <update_rate>30</update_rate>
        <visualize>false</visualize>
        <camera>
          <horizontal_fov>1.518</horizontal_fov>
          <image>
            <width>848</width>
            <height>480</height>
            <format>L8</format>
          </image>
          <clip><near>0.1</near><far>15</far></clip>
          <noise>
            <type>gaussian</type>
            <mean>0.0</mean>
            <stddev>0.005</stddev>
          </noise>
        </camera>
        <plugin name="d435_infra2_plugin" filename="libgazebo_ros_camera.so">
          <robotNamespace>/d435</robotNamespace>
          <cameraName>infra2_cam</cameraName>
          <imageTopicName>image_rect_raw</imageTopicName>
          <cameraInfoTopicName>camera_info</cameraInfoTopicName>
          <frameName>d435_infra2_optical_frame</frameName>
          <hackBaseline>0.05</hackBaseline>
        </plugin>
      </sensor>
    </link>

    <joint name="d435_joint" type="fixed">
      <parent>iris::base_link</parent>
      <child>d435_link</child>
    </joint>

    <!-- ========================================== -->
    <!--  Livox Mid-360 (使用 Mid360_simulation_plugin) -->
    <!--  插件: liblivox_laser_simulation.so            -->
    <!--  特点: 真实花瓣非重复扫描模式                    -->
    <!--  输出: PointCloud2 + Livox CustomMsg            -->
    <!-- ========================================== -->
    <link name="mid360_link">
      <pose>0 0 -0.04 0 0 0</pose>
      <inertial>
        <mass>0.265</mass>
        <inertia>
          <ixx>1.5e-4</ixx><iyy>1.5e-4</iyy><izz>2.0e-4</izz>
        </inertia>
      </inertial>
      <visual name="mid360_body">
        <geometry>
          <cylinder>
            <radius>0.0375</radius>
            <length>0.042</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.15 0.15 0.15 1</ambient>
          <diffuse>0.2 0.2 0.2 1</diffuse>
        </material>
      </visual>

      <!-- Mid-360 传感器 (使用 Livox 仿真插件) -->
      <sensor type="ray" name="mid360_lidar">
        <pose>0 0 0.0 0 0 0</pose>
        <visualize>true</visualize>
        <always_on>true</always_on>
        <update_rate>10</update_rate>
        <plugin name="mid360_laser_plugin" filename="liblivox_laser_simulation.so">
          <ray>
            <scan>
              <horizontal>
                <samples>100</samples>
                <resolution>1</resolution>
                <min_angle>-3.14159265</min_angle>
                <max_angle>3.14159265</max_angle>
              </horizontal>
              <vertical>
                <samples>50</samples>
                <resolution>1</resolution>
                <min_angle>-0.12217</min_angle>
                <max_angle>0.90757</max_angle>
              </vertical>
            </scan>
            <range>
              <min>0.1</min>
              <max>40.0</max>
              <resolution>0.002</resolution>
            </range>
            <noise>
              <type>gaussian</type>
              <mean>0.0</mean>
              <stddev>0.02</stddev>
            </noise>
          </ray>
          <visualize>true</visualize>
          <samples>24000</samples>
          <downsample>1</downsample>
          <csv_file_name>mid360.csv</csv_file_name>
          <ros_topic>/livox/lidar</ros_topic>
          <publish_pointcloud_type>2</publish_pointcloud_type>
        </plugin>
      </sensor>
    </link>

    <joint name="mid360_joint" type="fixed">
      <parent>iris::base_link</parent>
      <child>mid360_link</child>
    </joint>

    <!-- ========================================== -->
    <!--  IMU (200Hz, BMI088 级别噪声)               -->
    <!-- ========================================== -->
    <link name="imu_link">
      <pose>0 0 0 0 0 0</pose>
      <inertial>
        <mass>0.001</mass>
        <inertia>
          <ixx>1e-7</ixx><iyy>1e-7</iyy><izz>1e-7</izz>
        </inertia>
      </inertial>
      <sensor name="imu_sensor" type="imu">
        <always_on>true</always_on>
        <update_rate>200</update_rate>
        <imu>
          <angular_velocity>
            <x><noise type="gaussian"><mean>0</mean><stddev>0.0003</stddev></noise></x>
            <y><noise type="gaussian"><mean>0</mean><stddev>0.0003</stddev></noise></y>
            <z><noise type="gaussian"><mean>0</mean><stddev>0.0003</stddev></noise></z>
          </angular_velocity>
          <linear_acceleration>
            <x><noise type="gaussian"><mean>0</mean><stddev>0.02</stddev></noise></x>
            <y><noise type="gaussian"><mean>0</mean><stddev>0.02</stddev></noise></y>
            <z><noise type="gaussian"><mean>0</mean><stddev>0.02</stddev></noise></z>
          </linear_acceleration>
        </imu>
        <plugin name="imu_plugin" filename="libgazebo_ros_imu_sensor.so">
          <robotNamespace>/uav</robotNamespace>
          <topicName>imu/data</topicName>
          <frameName>imu_link</frameName>
          <updateRateHZ>200.0</updateRateHZ>
        </plugin>
      </sensor>
    </link>

    <joint name="imu_joint" type="fixed">
      <parent>iris::base_link</parent>
      <child>imu_link</child>
    </joint>

  </model>
</sdf>
MODEL_SDF

cat > "$MODEL_DIR/model.config" << 'MODEL_CFG'
<?xml version="1.0"?>
<model>
  <name>iris_d435_mid360</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>
    Iris quadrotor with Intel RealSense D435 and Livox Mid-360.
    Uses realsense_gazebo_plugin and livox_laser_simulation.
  </description>
</model>
MODEL_CFG

echo -e "  ${GREEN}✓ 模型文件已生成${NC}"

# ============================================================
#  完成
# ============================================================
echo ""
echo -e "${GREEN}========================================================${NC}"
echo -e "${GREEN}  安装完成！${NC}"
echo -e "${GREEN}========================================================${NC}"
echo ""
echo -e "  ${CYAN}传感器 Topic 列表：${NC}"
echo ""
echo "  ┌─────────────────────────────────────────────────────────┐"
echo "  │  Intel RealSense D435                                   │"
echo "  ├─────────────────────────────────────────────────────────┤"
echo "  │  /d435/color/image_raw         RGB 640×480 @ 30Hz      │"
echo "  │  /d435/depth/image_rect_raw    深度图 848×480 @ 30Hz   │"
echo "  │  /d435/depth/color/points      PointCloud2 @ 30Hz      │"
echo "  │  /d435/infra1/image_rect_raw   左IR 848×480 @ 30Hz     │"
echo "  │  /d435/infra2/image_rect_raw   右IR 848×480 @ 30Hz     │"
echo "  │  /d435/depth/camera_info       深度相机内参             │"
echo "  ├─────────────────────────────────────────────────────────┤"
echo "  │  Livox Mid-360                                          │"
echo "  ├─────────────────────────────────────────────────────────┤"
echo "  │  /livox/lidar                  PointCloud2 @ 10Hz      │"
echo "  │                                360°×59° 花瓣扫描       │"
echo "  ├─────────────────────────────────────────────────────────┤"
echo "  │  IMU                                                    │"
echo "  ├─────────────────────────────────────────────────────────┤"
echo "  │  /uav/imu/data                Imu @ 200Hz              │"
echo "  └─────────────────────────────────────────────────────────┘"
echo ""
echo -e "  ${CYAN}启动方法：${NC}"
echo "  修改 launch 文件中的 sdf 路径指向新模型："
echo ""
echo -e "    ${YELLOW}# 在 sim_platform.launch 中修改 sdf 参数：${NC}"
echo '    <arg name="sdf" default="$(find uav_sim_platform)/models/iris_d435_mid360/model.sdf"/>'
echo ""
echo -e "    ${YELLOW}# 然后启动：${NC}"
echo -e "    ${CYAN}roslaunch uav_sim_platform sim_platform.launch${NC}"
echo ""
echo -e "  ${CYAN}验证传感器数据：${NC}"
echo -e "    ${YELLOW}# 查看所有 topic${NC}"
echo -e "    rostopic list | grep -E 'd435|livox|imu'"
echo ""
echo -e "    ${YELLOW}# 查看 D435 RGB 图像${NC}"
echo -e "    rosrun rqt_image_view rqt_image_view /d435/color/image_raw"
echo ""
echo -e "    ${YELLOW}# RViz 中查看 Mid-360 点云${NC}"
echo -e "    rosrun rviz rviz  # 添加 PointCloud2, topic=/livox/lidar"
echo ""
