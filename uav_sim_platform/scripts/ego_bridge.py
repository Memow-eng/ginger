#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Bridge EGO-Planner PositionCommand messages to MAVROS OFFBOARD setpoints."""

import argparse
import math

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, CommandBoolRequest, SetMode, SetModeRequest
from nav_msgs.msg import Odometry


class EgoBridge:
    def __init__(self, args):
        rospy.init_node("ego_bridge")

        self.hover_alt = args.hover_alt
        self.max_vel = args.max_vel
        self.rate_hz = args.rate
        self.cmd_timeout = rospy.Duration(args.cmd_timeout)
        self.cmd_topic = args.cmd_topic
        self.auto_goal = args.auto_goal
        self.goal_delay = args.goal_delay
        self.goal = (args.goal_x, args.goal_y,
                     args.goal_z if args.goal_z > 0.0 else args.hover_alt)

        self.state = State()
        self.pose = PoseStamped()
        self.last_cmd_time = rospy.Time(0)
        self.got_cmd = False
        self.pending_cmd = None

        self.setpoint_pub = rospy.Publisher(
            "/mavros/setpoint_raw/local", PositionTarget, queue_size=10)
        self.pos_pub = rospy.Publisher(
            "/mavros/setpoint_position/local", PoseStamped, queue_size=10)
        self.goal_pub = rospy.Publisher(
            "/move_base_simple/goal", PoseStamped, queue_size=1, latch=True)

        rospy.Subscriber("/mavros/state", State,
                         lambda msg: setattr(self, "state", msg))
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped,
                         lambda msg: setattr(self, "pose", msg))
        self._connect_planner()

        rospy.wait_for_service("/mavros/cmd/arming", timeout=30)
        rospy.wait_for_service("/mavros/set_mode", timeout=30)
        self.arm_srv = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.mode_srv = rospy.ServiceProxy("/mavros/set_mode", SetMode)

    def _connect_planner(self):
        try:
            from quadrotor_msgs.msg import PositionCommand
            topics = [
                self.cmd_topic,
                "/position_cmd",
                "/planning/pos_cmd",
                "/drone_0_planning/pos_cmd",
            ]
            for topic in sorted(set(topics)):
                rospy.Subscriber(topic, PositionCommand, self._cmd_cb)
            rospy.loginfo("Subscribed EGO PositionCommand topics: %s",
                          ", ".join(sorted(set(topics))))
        except ImportError:
            rospy.logwarn("quadrotor_msgs not found; using /planning/odom_cmd fallback")
            rospy.Subscriber("/planning/odom_cmd", Odometry, self._odom_cmd_cb)

    def _cmd_cb(self, msg):
        self.pending_cmd = msg
        self.last_cmd_time = rospy.Time.now()
        self.got_cmd = True

    def _odom_cmd_cb(self, msg):
        class FakeCmd:
            pass

        cmd = FakeCmd()
        cmd.position = msg.pose.pose.position
        cmd.velocity = msg.twist.twist.linear
        cmd.acceleration = type("", (), {"x": 0.0, "y": 0.0, "z": 0.0})()
        cmd.yaw = 0.0
        self.pending_cmd = cmd
        self.last_cmd_time = rospy.Time.now()
        self.got_cmd = True

    def _pos_msg(self, x, y, z, yaw=0.0):
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        return msg

    def _target_msg(self, cmd):
        msg = PositionTarget()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        msg.type_mask = PositionTarget.IGNORE_YAW_RATE

        msg.position.x = cmd.position.x
        msg.position.y = cmd.position.y
        msg.position.z = cmd.position.z

        clamp = self.max_vel
        msg.velocity.x = float(np.clip(cmd.velocity.x, -clamp, clamp))
        msg.velocity.y = float(np.clip(cmd.velocity.y, -clamp, clamp))
        msg.velocity.z = float(np.clip(cmd.velocity.z, -clamp, clamp))

        msg.acceleration_or_force.x = cmd.acceleration.x
        msg.acceleration_or_force.y = cmd.acceleration.y
        msg.acceleration_or_force.z = cmd.acceleration.z
        msg.yaw = getattr(cmd, "yaw", 0.0)
        return msg

    def _reached(self, x, y, z, tol=0.5):
        pos = self.pose.pose.position
        return (pos.x - x) ** 2 + (pos.y - y) ** 2 + (pos.z - z) ** 2 < tol * tol

    def wait_fcu(self):
        rate = rospy.Rate(2)
        while not rospy.is_shutdown() and not self.state.connected:
            rate.sleep()
        rospy.loginfo("FCU connected")

    def takeoff(self):
        rate = rospy.Rate(self.rate_hz)
        hover = self._pos_msg(0.0, 0.0, self.hover_alt)

        for _ in range(100):
            hover.header.stamp = rospy.Time.now()
            self.pos_pub.publish(hover)
            rate.sleep()

        last_req = rospy.Time.now()
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            if self.state.mode != "OFFBOARD" and now - last_req > rospy.Duration(2):
                self.mode_srv(SetModeRequest(custom_mode="OFFBOARD"))
                last_req = now
            elif not self.state.armed and now - last_req > rospy.Duration(2):
                self.arm_srv(CommandBoolRequest(value=True))
                last_req = now

            hover.header.stamp = rospy.Time.now()
            self.pos_pub.publish(hover)

            if self.state.mode == "OFFBOARD" and self.state.armed and self._reached(0.0, 0.0, self.hover_alt):
                rospy.loginfo("Takeoff complete; waiting for EGO-Planner commands")
                return True
            rate.sleep()
        return False

    def send_goal(self):
        if not self.auto_goal:
            rospy.loginfo("Auto goal disabled; use RViz 2D Nav Goal")
            return

        if self.goal_delay > 0.0:
            rospy.sleep(self.goal_delay)

        goal_msg = self._pos_msg(*self.goal)
        rospy.loginfo("Publishing EGO goal: x=%.2f y=%.2f z=%.2f", *self.goal)
        for _ in range(10):
            goal_msg.header.stamp = rospy.Time.now()
            self.goal_pub.publish(goal_msg)
            rospy.sleep(0.05)

    def run(self):
        self.wait_fcu()
        if not self.takeoff():
            return
        self.send_goal()

        rate = rospy.Rate(self.rate_hz)
        hover_pos = None

        while not rospy.is_shutdown():
            now = rospy.Time.now()
            if self.got_cmd and now - self.last_cmd_time < self.cmd_timeout:
                self.setpoint_pub.publish(self._target_msg(self.pending_cmd))
                hover_pos = None
            else:
                if hover_pos is None:
                    pos = self.pose.pose.position
                    hover_pos = self._pos_msg(pos.x, pos.y, max(pos.z, self.hover_alt))
                    if self.got_cmd:
                        rospy.logwarn("EGO-Planner command timeout %.1fs; holding position",
                                      self.cmd_timeout.to_sec())
                hover_pos.header.stamp = rospy.Time.now()
                self.pos_pub.publish(hover_pos)
            rate.sleep()


def _bool_arg(value):
    return str(value).lower() in ("1", "true", "yes", "on")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--hover_alt", type=float, default=2.5)
    parser.add_argument("--max_vel", type=float, default=3.0)
    parser.add_argument("--rate", type=float, default=50.0)
    parser.add_argument("--cmd_timeout", type=float, default=0.5)
    parser.add_argument("--cmd_topic", default="/position_cmd")
    parser.add_argument("--auto_goal", type=_bool_arg, default=True)
    parser.add_argument("--goal_x", type=float, default=10.0)
    parser.add_argument("--goal_y", type=float, default=0.0)
    parser.add_argument("--goal_z", type=float, default=0.0)
    parser.add_argument("--goal_delay", type=float, default=1.0)
    args, _ = parser.parse_known_args(rospy.myargv()[1:])
    EgoBridge(args).run()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
