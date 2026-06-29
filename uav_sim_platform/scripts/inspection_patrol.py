#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Run an inspection patrol route in the Gazebo inspection scene."""

import math

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandBoolRequest
from mavros_msgs.srv import SetMode, SetModeRequest
from nav_msgs.msg import Path
from std_msgs.msg import String


class InspectionPatrol:
    def __init__(self):
        rospy.init_node("inspection_patrol", anonymous=False)

        self.rate_hz = rospy.get_param("~rate", 20)
        self.target_height = rospy.get_param("~target_height", 1.8)
        self.hover_time = rospy.get_param("~hover_time", 1.5)
        self.tolerance = rospy.get_param("~tolerance", 0.35)
        self.auto_land = rospy.get_param("~auto_land", True)
        self.waypoints = rospy.get_param("~waypoints", [])
        if not self.waypoints:
            raise RuntimeError("~waypoints is empty; load inspection_patrol_route.yaml")

        self.state = State()
        self.pose = PoseStamped()

        self.setpoint_pub = rospy.Publisher(
            "/mavros/setpoint_position/local", PoseStamped, queue_size=10
        )
        self.event_pub = rospy.Publisher("/inspection/events", String, queue_size=100)
        self.path_pub = rospy.Publisher("/inspection/patrol_path", Path, queue_size=1, latch=True)

        rospy.Subscriber("/mavros/state", State, self.state_cb)
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped, self.pose_cb)

        rospy.wait_for_service("/mavros/cmd/arming", timeout=30)
        rospy.wait_for_service("/mavros/set_mode", timeout=30)
        self.arm_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)

        self.publish_path()
        self.event("PATROL NODE READY")

    def state_cb(self, msg):
        self.state = msg

    def pose_cb(self, msg):
        self.pose = msg

    def event(self, text):
        msg = String()
        msg.data = text
        self.event_pub.publish(msg)
        rospy.loginfo("[Inspection] %s", text)

    @staticmethod
    def make_pose(x, y, z, yaw):
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        msg.pose.orientation.z = math.sin(float(yaw) / 2.0)
        msg.pose.orientation.w = math.cos(float(yaw) / 2.0)
        return msg

    def publish_path(self):
        path = Path()
        path.header.stamp = rospy.Time.now()
        path.header.frame_id = "map"
        for wp in self.waypoints:
            path.poses.append(
                self.make_pose(
                    wp.get("x", 0.0),
                    wp.get("y", 0.0),
                    wp.get("z", self.target_height),
                    wp.get("yaw", 0.0),
                )
            )
        self.path_pub.publish(path)

    def wait_for_connection(self):
        rate = rospy.Rate(1)
        while not rospy.is_shutdown() and not self.state.connected:
            rospy.loginfo("Waiting for FCU connection...")
            rate.sleep()
        self.event("FCU CONNECTED")

    def set_offboard_and_arm(self):
        rate = rospy.Rate(self.rate_hz)
        first = self.waypoints[0]
        warmup = self.make_pose(
            first.get("x", 0.0),
            first.get("y", 0.0),
            first.get("z", self.target_height),
            first.get("yaw", 0.0),
        )

        for _ in range(100):
            if rospy.is_shutdown():
                return False
            warmup.header.stamp = rospy.Time.now()
            self.setpoint_pub.publish(warmup)
            rate.sleep()

        last_request = rospy.Time.now()
        while not rospy.is_shutdown():
            if self.state.mode != "OFFBOARD" and rospy.Time.now() - last_request > rospy.Duration(2.0):
                try:
                    resp = self.mode_client(SetModeRequest(custom_mode="OFFBOARD"))
                    if resp.mode_sent:
                        self.event("OFFBOARD SENT")
                except rospy.ServiceException as exc:
                    rospy.logwarn("Set mode failed: %s", exc)
                last_request = rospy.Time.now()

            elif not self.state.armed and rospy.Time.now() - last_request > rospy.Duration(2.0):
                try:
                    resp = self.arm_client(CommandBoolRequest(value=True))
                    if resp.success:
                        self.event("ARMED")
                except rospy.ServiceException as exc:
                    rospy.logwarn("Arming failed: %s", exc)
                last_request = rospy.Time.now()

            if self.state.mode == "OFFBOARD" and self.state.armed:
                self.event("PATROL CONTROL READY")
                return True

            warmup.header.stamp = rospy.Time.now()
            self.setpoint_pub.publish(warmup)
            rate.sleep()
        return False

    def reached(self, x, y, z):
        dx = self.pose.pose.position.x - float(x)
        dy = self.pose.pose.position.y - float(y)
        dz = self.pose.pose.position.z - float(z)
        return math.sqrt(dx * dx + dy * dy + dz * dz) < self.tolerance

    def hover(self, target, duration):
        rate = rospy.Rate(self.rate_hz)
        deadline = rospy.Time.now() + rospy.Duration(duration)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            target.header.stamp = rospy.Time.now()
            self.setpoint_pub.publish(target)
            rate.sleep()

    def fly_to(self, wp):
        rate = rospy.Rate(self.rate_hz)
        x = wp.get("x", 0.0)
        y = wp.get("y", 0.0)
        z = wp.get("z", self.target_height)
        yaw = wp.get("yaw", 0.0)
        label = wp.get("label", "waypoint")
        target = self.make_pose(x, y, z, yaw)

        self.event("GOTO %s %.2f %.2f %.2f" % (label, x, y, z))
        while not rospy.is_shutdown():
            target.header.stamp = rospy.Time.now()
            self.setpoint_pub.publish(target)
            if self.reached(x, y, z):
                self.event("REACHED %s" % label)
                self.hover(target, self.hover_time)
                return True
            rate.sleep()
        return False

    def land(self):
        try:
            resp = self.mode_client(SetModeRequest(custom_mode="AUTO.LAND"))
            if resp.mode_sent:
                self.event("AUTO.LAND SENT")
        except rospy.ServiceException as exc:
            rospy.logwarn("Land mode failed: %s", exc)

    def run(self):
        self.wait_for_connection()
        if not self.set_offboard_and_arm():
            self.event("PATROL ABORT OFFBOARD_ARM_FAILED")
            return

        self.event("PATROL START")
        for wp in self.waypoints:
            if not self.fly_to(wp):
                self.event("PATROL ABORT")
                return
        self.event("PATROL COMPLETE")
        if self.auto_land:
            self.land()


if __name__ == "__main__":
    try:
        InspectionPatrol().run()
    except rospy.ROSInterruptException:
        pass
