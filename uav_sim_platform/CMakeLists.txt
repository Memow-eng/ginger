cmake_minimum_required(VERSION 3.0.2)
project(uav_sim_platform)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  mavros_msgs
  nav_msgs
  tf2_ros
  cv_bridge
  image_transport
)

catkin_package(
  CATKIN_DEPENDS roscpp rospy std_msgs geometry_msgs sensor_msgs mavros_msgs nav_msgs
)

include_directories(${catkin_INCLUDE_DIRS})

install(DIRECTORY launch worlds models config rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

catkin_install_python(PROGRAMS
  scripts/offboard_control.py
  scripts/mpc_control_demo.py
  scripts/inspection_patrol.py
  scripts/aerobatic/diff_flat.py
  scripts/ego_bridge.py
  scripts/aerobatic/flip_traj.py
  scripts/aerobatic/aerobatic_bridge.py
  scripts/aerobatic/so3_replay.py
  scripts/aerobatic/tune_thrust_to_weight.py
  scripts/aerobatic/preflight_check.py
  scripts/swarm/formation_control.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS
  scripts/swarm/multi_sitl.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
