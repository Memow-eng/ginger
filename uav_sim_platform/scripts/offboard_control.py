#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Offboard Control Node for PX4 SITL
===================================
Provides basic flight control (takeoff, hover, waypoint) via MAVROS offboard mode.
Serves as the foundation for MPC / autonomous navigation integration.

ROS Topics Published:
    /mavros/setpoint_position/local  (PoseStamped)

ROS Topics Subscribed:
    /mavros/state                    (State)
    /mavros/local_position/pose      (PoseStamped)

ROS Services Used:
    /mavros/cmd/arming               (CommandBool)
    /mavros/set_mode                 (SetMode)

Usage:
    rosrun uav_sim_platform offboard_control.py
    rosrun uav_sim_platform offboard_control.py _target_height:=2.0
"""

import rospy
import math
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandBoolRequest
from mavros_msgs.srv import SetMode, SetModeRequest


class OffboardControl:
    def __init__(self):
        rospy.init_node('offboard_control', anonymous=True)

        # Parameters
        self.target_height = rospy.get_param('~target_height', 1.5)
        self.rate_hz = rospy.get_param('~rate', 20)

        # State
        self.current_state = State()
        self.current_pose = PoseStamped()
        self.connected = False

        # Publishers
        self.setpoint_pub = rospy.Publisher(
            '/mavros/setpoint_position/local',
            PoseStamped,
            queue_size=10
        )

        # Subscribers
        rospy.Subscriber('/mavros/state', State, self.state_cb)
        rospy.Subscriber('/mavros/local_position/pose', PoseStamped, self.pose_cb)

        # Service proxies (wait for services)
        rospy.loginfo("Waiting for MAVROS services...")
        rospy.wait_for_service('/mavros/cmd/arming', timeout=30)
        rospy.wait_for_service('/mavros/set_mode', timeout=30)
        self.arming_client = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
        self.set_mode_client = rospy.ServiceProxy('/mavros/set_mode', SetMode)

        rospy.loginfo("Offboard control node initialized")
        rospy.loginfo(f"  Target height: {self.target_height}m")

    def state_cb(self, msg):
        self.current_state = msg
        if msg.connected and not self.connected:
            self.connected = True
            rospy.loginfo("FCU connected!")

    def pose_cb(self, msg):
        self.current_pose = msg

    def make_pose(self, x, y, z, yaw=0.0):
        """Create a PoseStamped message."""
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        # Convert yaw to quaternion (simplified, only yaw rotation)
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def wait_for_connection(self):
        """Wait until MAVROS is connected to FCU."""
        rate = rospy.Rate(1)
        while not rospy.is_shutdown() and not self.current_state.connected:
            rospy.loginfo("Waiting for FCU connection...")
            rate.sleep()

    def set_offboard_and_arm(self):
        """Switch to OFFBOARD mode and arm the vehicle."""
        rate = rospy.Rate(self.rate_hz)

        # Send a few setpoints before switching to OFFBOARD
        rospy.loginfo("Sending initial setpoints...")
        target = self.make_pose(0, 0, self.target_height)
        for _ in range(100):
            if rospy.is_shutdown():
                return False
            self.setpoint_pub.publish(target)
            rate.sleep()

        # Switch to OFFBOARD mode
        last_request = rospy.Time.now()
        while not rospy.is_shutdown():
            if self.current_state.mode != "OFFBOARD" and \
               (rospy.Time.now() - last_request > rospy.Duration(5.0)):
                try:
                    resp = self.set_mode_client(SetModeRequest(custom_mode="OFFBOARD"))
                    if resp.mode_sent:
                        rospy.loginfo("OFFBOARD mode set")
                except rospy.ServiceException as e:
                    rospy.logwarn(f"Set mode failed: {e}")
                last_request = rospy.Time.now()

            elif not self.current_state.armed and \
                 (rospy.Time.now() - last_request > rospy.Duration(5.0)):
                try:
                    resp = self.arming_client(CommandBoolRequest(value=True))
                    if resp.success:
                        rospy.loginfo("Vehicle armed!")
                except rospy.ServiceException as e:
                    rospy.logwarn(f"Arming failed: {e}")
                last_request = rospy.Time.now()

            if self.current_state.mode == "OFFBOARD" and self.current_state.armed:
                rospy.loginfo("OFFBOARD mode active and armed!")
                return True

            self.setpoint_pub.publish(target)
            rate.sleep()

        return False

    def fly_to(self, x, y, z, yaw=0.0, tolerance=0.3):
        """Fly to a target position and hover until within tolerance."""
        rate = rospy.Rate(self.rate_hz)
        target = self.make_pose(x, y, z, yaw)

        rospy.loginfo(f"Flying to ({x:.1f}, {y:.1f}, {z:.1f})...")

        while not rospy.is_shutdown():
            self.setpoint_pub.publish(target)

            # Check if reached target
            dx = self.current_pose.pose.position.x - x
            dy = self.current_pose.pose.position.y - y
            dz = self.current_pose.pose.position.z - z
            dist = math.sqrt(dx*dx + dy*dy + dz*dz)

            if dist < tolerance:
                rospy.loginfo(f"Reached target ({x:.1f}, {y:.1f}, {z:.1f})")
                return True

            rate.sleep()
        return False

    def hover(self, duration=5.0):
        """Hover at current position for a given duration."""
        rate = rospy.Rate(self.rate_hz)
        x = self.current_pose.pose.position.x
        y = self.current_pose.pose.position.y
        z = self.current_pose.pose.position.z
        target = self.make_pose(x, y, z)

        rospy.loginfo(f"Hovering for {duration}s at ({x:.1f}, {y:.1f}, {z:.1f})")
        start = rospy.Time.now()
        while not rospy.is_shutdown() and \
              (rospy.Time.now() - start) < rospy.Duration(duration):
            self.setpoint_pub.publish(target)
            rate.sleep()

    def land(self):
        """Switch to AUTO.LAND mode."""
        try:
            resp = self.set_mode_client(SetModeRequest(custom_mode="AUTO.LAND"))
            if resp.mode_sent:
                rospy.loginfo("Landing...")
        except rospy.ServiceException as e:
            rospy.logwarn(f"Land mode failed: {e}")

    def run_demo(self):
        """
        Demo flight: takeoff -> hover -> fly between obstacles -> land.
        Replace this with your MPC / navigation algorithm.
        """
        self.wait_for_connection()

        if not self.set_offboard_and_arm():
            rospy.logerr("Failed to set offboard mode and arm")
            return

        # Phase 1: Takeoff and hover
        self.fly_to(0, 0, self.target_height)
        self.hover(3.0)

        # Phase 2: Fly a simple pattern between obstacles
        # (Modify these waypoints for your specific obstacle layout)
        waypoints = [
            (1.0, 0.0, self.target_height),
            (1.0, 1.0, self.target_height),
            (0.0, 1.0, self.target_height),
            (0.0, 0.0, self.target_height),
        ]

        for wp in waypoints:
            self.fly_to(*wp)
            self.hover(2.0)

        # Phase 3: Land
        self.land()
        rospy.loginfo("Demo complete!")


# ================================================================
# External interface for MPC / SLAM integration
# ================================================================
def send_position_command(x, y, z, yaw=0.0):
    """
    Convenience function for external algorithms (MPC, VIO, etc.)
    to send position commands.
    
    Usage from your MPC node:
        from offboard_control import send_position_command
        send_position_command(2.0, 1.0, 1.5, yaw=0.5)
    """
    pub = rospy.Publisher(
        '/mavros/setpoint_position/local',
        PoseStamped, queue_size=1
    )
    pose = PoseStamped()
    pose.header.stamp = rospy.Time.now()
    pose.header.frame_id = "map"
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    pub.publish(pose)


if __name__ == '__main__':
    try:
        ctrl = OffboardControl()
        ctrl.run_demo()
    except rospy.ROSInterruptException:
        pass
