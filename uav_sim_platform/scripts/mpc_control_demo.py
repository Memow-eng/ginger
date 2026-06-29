#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MPC Control Demo Node
=====================
Template for Model Predictive Control integration with PX4 SITL.
Subscribes to sensor data (LiDAR, stereo, pose) and publishes
velocity/position commands for obstacle avoidance.

This is a skeleton — replace the MPC solver section with your
actual implementation (e.g., acados, CasADi, OSQP).

ROS Topics Subscribed:
    /mid360/scan                      (LaserScan)     - Built-in radar/LiDAR scan
    /d435/infra1/image_rect_raw       (Image)         - Left IR camera
    /d435/infra2/image_rect_raw       (Image)         - Right IR camera
    /mavros/local_position/pose       (PoseStamped)   - Current pose
    /mavros/local_position/velocity_local (TwistStamped) - Current velocity

ROS Topics Published:
    /mavros/setpoint_velocity/cmd_vel_unstamped (Twist)
    /mavros/setpoint_position/local             (PoseStamped)
    /mpc/predicted_path                         (Path)

Usage:
    rosrun uav_sim_platform mpc_control_demo.py
"""

import rospy
import numpy as np
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from sensor_msgs.msg import LaserScan, Image
from nav_msgs.msg import Path
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode, SetModeRequest, CommandBool, CommandBoolRequest


class MPCControlDemo:
    def __init__(self):
        rospy.init_node('mpc_control_demo', anonymous=True)

        # ---- Parameters ----
        self.control_rate = rospy.get_param('~control_rate', 20)   # Hz
        self.horizon_N = rospy.get_param('~horizon', 20)           # MPC horizon steps
        self.dt = rospy.get_param('~dt', 0.1)                     # Time step
        self.max_vel = rospy.get_param('~max_velocity', 1.0)      # m/s
        self.safe_dist = rospy.get_param('~safe_distance', 0.8)   # m
        self.target_height = rospy.get_param('~target_height', 1.5)
        self.scan_topic = rospy.get_param('~scan_topic', '/mid360/scan')
        self.left_image_topic = rospy.get_param(
            '~left_image_topic', '/d435/infra1/image_rect_raw'
        )
        self.right_image_topic = rospy.get_param(
            '~right_image_topic', '/d435/infra2/image_rect_raw'
        )

        # ---- State variables ----
        self.current_pose = None
        self.current_vel = None
        self.scan_data = None
        self.uav_state = State()
        self.target_waypoint = np.array([3.0, 0.0, self.target_height])

        # ---- Publishers ----
        self.vel_pub = rospy.Publisher(
            '/mavros/setpoint_velocity/cmd_vel_unstamped',
            Twist, queue_size=10
        )
        self.pos_pub = rospy.Publisher(
            '/mavros/setpoint_position/local',
            PoseStamped, queue_size=10
        )
        self.path_pub = rospy.Publisher(
            '/mpc/predicted_path',
            Path, queue_size=1
        )

        # ---- Subscribers ----
        rospy.Subscriber('/mavros/state', State, self._state_cb)
        rospy.Subscriber('/mavros/local_position/pose', PoseStamped, self._pose_cb)
        rospy.Subscriber('/mavros/local_position/velocity_local', TwistStamped, self._vel_cb)
        rospy.Subscriber(self.scan_topic, LaserScan, self._scan_cb)
        rospy.Subscriber(self.left_image_topic, Image, self._left_img_cb)
        rospy.Subscriber(self.right_image_topic, Image, self._right_img_cb)

        # ---- Services ----
        rospy.wait_for_service('/mavros/cmd/arming', timeout=30)
        rospy.wait_for_service('/mavros/set_mode', timeout=30)
        self.arming_client = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
        self.set_mode_client = rospy.ServiceProxy('/mavros/set_mode', SetMode)

        rospy.loginfo("=" * 50)
        rospy.loginfo("  MPC Control Demo Initialized")
        rospy.loginfo(f"  Horizon: {self.horizon_N}, dt: {self.dt}")
        rospy.loginfo(f"  Max velocity: {self.max_vel} m/s")
        rospy.loginfo(f"  Safe distance: {self.safe_dist} m")
        rospy.loginfo(f"  Scan topic: {self.scan_topic}")
        rospy.loginfo(f"  Left image topic: {self.left_image_topic}")
        rospy.loginfo(f"  Right image topic: {self.right_image_topic}")
        rospy.loginfo("=" * 50)

    # ================================================================
    # Callbacks
    # ================================================================
    def _state_cb(self, msg):
        self.uav_state = msg

    def _pose_cb(self, msg):
        self.current_pose = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z
        ])

    def _vel_cb(self, msg):
        self.current_vel = np.array([
            msg.twist.linear.x,
            msg.twist.linear.y,
            msg.twist.linear.z
        ])

    def _scan_cb(self, msg):
        self.scan_data = msg

    def _left_img_cb(self, msg):
        # Process left stereo image here (e.g., feature extraction for VIO)
        pass

    def _right_img_cb(self, msg):
        # Process right stereo image here
        pass

    # ================================================================
    # LiDAR obstacle extraction
    # ================================================================
    def extract_obstacles_from_scan(self):
        """
        Extract obstacle positions from 2D LiDAR scan.
        Returns list of (x, y) obstacle positions in body frame.
        """
        if self.scan_data is None:
            return []

        obstacles = []
        scan = self.scan_data
        angle = scan.angle_min

        for r in scan.ranges:
            if scan.range_min < r < scan.range_max:
                ox = r * np.cos(angle)
                oy = r * np.sin(angle)
                obstacles.append((ox, oy))
            angle += scan.angle_increment

        return obstacles

    def get_min_obstacle_distance(self):
        """Get minimum distance to any obstacle from LiDAR."""
        if self.scan_data is None:
            return float('inf')

        ranges = np.array(self.scan_data.ranges)
        valid = ranges[
            (ranges > self.scan_data.range_min) &
            (ranges < self.scan_data.range_max)
        ]
        return np.min(valid) if len(valid) > 0 else float('inf')

    # ================================================================
    # MPC Solver (PLACEHOLDER - Replace with your implementation)
    # ================================================================
    def solve_mpc(self, current_state, target, obstacles):
        """
        Solve the MPC optimization problem.
        
        REPLACE THIS with your actual MPC implementation using:
        - acados (recommended for real-time NMPC)
        - CasADi + IPOPT
        - OSQP (for linear MPC)
        - scipy.optimize
        
        Args:
            current_state: np.array [x, y, z, vx, vy, vz]
            target: np.array [x_target, y_target, z_target]
            obstacles: list of (ox, oy) tuples in body frame
            
        Returns:
            optimal_vel: np.array [vx, vy, vz] - velocity command
            predicted_path: list of np.array [x, y, z] - predicted trajectory
        """
        # --- Simple potential field placeholder ---
        # (Replace with real MPC)
        pos = current_state[:3]
        
        # Attraction to target
        direction = target - pos
        dist_to_target = np.linalg.norm(direction)
        if dist_to_target > 0.01:
            attractive = direction / dist_to_target * min(self.max_vel, dist_to_target)
        else:
            attractive = np.zeros(3)

        # Repulsion from obstacles
        repulsive = np.zeros(3)
        for ox, oy in obstacles:
            dist = np.sqrt(ox**2 + oy**2)
            if dist < self.safe_dist * 2 and dist > 0.01:
                rep_strength = (1.0/dist - 1.0/(self.safe_dist*2)) * 2.0
                repulsive[0] -= rep_strength * ox / dist
                repulsive[1] -= rep_strength * oy / dist

        # Combined velocity
        vel = attractive + repulsive
        speed = np.linalg.norm(vel)
        if speed > self.max_vel:
            vel = vel / speed * self.max_vel

        # Height control
        vel[2] = (self.target_height - pos[2]) * 1.5

        # Generate predicted path (straight-line approximation)
        predicted_path = []
        pred_pos = pos.copy()
        for i in range(self.horizon_N):
            pred_pos = pred_pos + vel * self.dt
            predicted_path.append(pred_pos.copy())

        return vel, predicted_path

    # ================================================================
    # Publish predicted trajectory for visualization
    # ================================================================
    def publish_predicted_path(self, predicted_positions):
        """Publish the MPC predicted trajectory as nav_msgs/Path."""
        path_msg = Path()
        path_msg.header.stamp = rospy.Time.now()
        path_msg.header.frame_id = "map"

        for pos in predicted_positions:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = pos[0]
            pose.pose.position.y = pos[1]
            pose.pose.position.z = pos[2]
            path_msg.poses.append(pose)

        self.path_pub.publish(path_msg)

    # ================================================================
    # Main control loop
    # ================================================================
    def run(self):
        rate = rospy.Rate(self.control_rate)

        # Wait for connection
        rospy.loginfo("Waiting for FCU connection...")
        while not rospy.is_shutdown() and not self.uav_state.connected:
            rate.sleep()
        rospy.loginfo("FCU connected!")

        # Send initial setpoints
        rospy.loginfo("Sending initial setpoints...")
        target_pose = PoseStamped()
        target_pose.header.frame_id = "map"
        target_pose.pose.position.z = self.target_height
        for _ in range(100):
            if rospy.is_shutdown():
                return
            target_pose.header.stamp = rospy.Time.now()
            self.pos_pub.publish(target_pose)
            rate.sleep()

        # Arm and set OFFBOARD
        last_req = rospy.Time.now()
        while not rospy.is_shutdown():
            if self.uav_state.mode != "OFFBOARD" and \
               (rospy.Time.now() - last_req > rospy.Duration(5.0)):
                self.set_mode_client(SetModeRequest(custom_mode="OFFBOARD"))
                last_req = rospy.Time.now()
            elif not self.uav_state.armed and \
                 (rospy.Time.now() - last_req > rospy.Duration(5.0)):
                self.arming_client(CommandBoolRequest(value=True))
                last_req = rospy.Time.now()

            if self.uav_state.mode == "OFFBOARD" and self.uav_state.armed:
                break

            target_pose.header.stamp = rospy.Time.now()
            self.pos_pub.publish(target_pose)
            rate.sleep()

        rospy.loginfo("OFFBOARD active, armed. Starting MPC control loop...")

        # --- Main MPC loop ---
        while not rospy.is_shutdown():
            if self.current_pose is None or self.current_vel is None:
                rate.sleep()
                continue

            # Build state vector
            state = np.concatenate([self.current_pose, self.current_vel])

            # Extract obstacles
            obstacles = self.extract_obstacles_from_scan()

            # Solve MPC
            vel_cmd, predicted_path = self.solve_mpc(
                state, self.target_waypoint, obstacles
            )

            # Publish velocity command
            twist = Twist()
            twist.linear.x = vel_cmd[0]
            twist.linear.y = vel_cmd[1]
            twist.linear.z = vel_cmd[2]
            self.vel_pub.publish(twist)

            # Publish predicted path for RViz
            self.publish_predicted_path(predicted_path)

            # Log status
            min_dist = self.get_min_obstacle_distance()
            dist_target = np.linalg.norm(self.current_pose - self.target_waypoint)
            rospy.loginfo_throttle(2.0,
                f"[MPC] dist_target={dist_target:.2f}m, "
                f"min_obs={min_dist:.2f}m, "
                f"vel=({vel_cmd[0]:.2f},{vel_cmd[1]:.2f},{vel_cmd[2]:.2f})"
            )

            # Check if reached target
            if dist_target < 0.3:
                rospy.loginfo("Target reached!")
                # Set next waypoint or hover
                self.hover_at_current()
                break

            rate.sleep()

    def hover_at_current(self):
        """Hover at current position."""
        rate = rospy.Rate(self.control_rate)
        rospy.loginfo("Hovering at target...")
        while not rospy.is_shutdown():
            twist = Twist()  # Zero velocity = hover
            self.vel_pub.publish(twist)
            rate.sleep()


if __name__ == '__main__':
    try:
        mpc = MPCControlDemo()
        mpc.run()
    except rospy.ROSInterruptException:
        pass
