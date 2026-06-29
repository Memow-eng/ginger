#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ego_bridge.py — EGO-Planner trajectory → PX4 MAVROS execution bridge.

Subscribes to EGO-Planner's PositionCommand, converts to MAVROS
setpoint_raw/local with position + velocity + acceleration feedforward.
Includes OFFBOARD mode switching, arming, takeoff, and hover protection.

Usage:
  rosrun uav_sim_platform ego_bridge.py
  rosrun uav_sim_platform ego_bridge.py --hover_alt 2.5 --max_vel 3.0

Topic wiring:
  Subscribe: /planning/pos_cmd  (quadrotor_msgs/PositionCommand)
  Publish:   /mavros/setpoint_raw/local  (mavros_msgs/PositionTarget)
             /mavros/setpoint_position/local  (for takeoff + hover fallback)
"""
import argparse
import math
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import (CommandBool, CommandBoolRequest,
                              SetMode, SetModeRequest)
from nav_msgs.msg import Odometry


class EgoBridge:

    def __init__(self, args):
        rospy.init_node("ego_bridge")

        self.hover_alt = args.hover_alt
        self.max_vel = args.max_vel
        self.rate_hz = args.rate
        self.cmd_timeout = rospy.Duration(args.cmd_timeout)

        self.state = State()
        self.pose = PoseStamped()
        self.last_cmd_time = rospy.Time(0)
        self.got_cmd = False
        self.pending_cmd = None

        # Publishers
        self.setpoint_pub = rospy.Publisher(
            "/mavros/setpoint_raw/local", PositionTarget, queue_size=10)
        self.pos_pub = rospy.Publisher(
            "/mavros/setpoint_position/local", PoseStamped, queue_size=10)

        # Subscribers
        rospy.Subscriber("/mavros/state", State,
                         lambda m: setattr(self, "state", m))
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped,
                         lambda m: setattr(self, "pose", m))

        # EGO-Planner output — try quadrotor_msgs first, fallback to generic
        self._connect_planner()

        # MAVROS services
        rospy.wait_for_service("/mavros/cmd/arming", timeout=30)
        rospy.wait_for_service("/mavros/set_mode", timeout=30)
        self.arm_srv = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.mode_srv = rospy.ServiceProxy("/mavros/set_mode", SetMode)

    def _connect_planner(self):
        try:
            from quadrotor_msgs.msg import PositionCommand
            rospy.Subscriber("/planning/pos_cmd", PositionCommand,
                             self._cmd_cb)
            rospy.loginfo("Subscribed /planning/pos_cmd (PositionCommand)")
        except ImportError:
            rospy.logwarn("quadrotor_msgs not installed; "
                          "falling back to Odometry-based command")
            rospy.Subscriber("/planning/odom_cmd", Odometry,
                             self._odom_cmd_cb)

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
        cmd.acceleration = type('', (), {'x': 0, 'y': 0, 'z': 0})()
        cmd.yaw = 0.0
        cmd.yaw_dot = 0.0
        self.pending_cmd = cmd
        self.last_cmd_time = rospy.Time.now()
        self.got_cmd = True

    def _pos_msg(self, x, y, z, yaw=0.0):
        m = PoseStamped()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = "map"
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = z
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        return m

    def _target_msg(self, cmd):
        """PositionCommand → PositionTarget with pos+vel+acc feedforward."""
        m = PositionTarget()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = "map"
        m.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        m.type_mask = PositionTarget.IGNORE_YAW_RATE

        m.position.x = cmd.position.x
        m.position.y = cmd.position.y
        m.position.z = cmd.position.z

        clamp = self.max_vel
        m.velocity.x = float(np.clip(cmd.velocity.x, -clamp, clamp))
        m.velocity.y = float(np.clip(cmd.velocity.y, -clamp, clamp))
        m.velocity.z = float(np.clip(cmd.velocity.z, -clamp, clamp))

        m.acceleration_or_force.x = cmd.acceleration.x
        m.acceleration_or_force.y = cmd.acceleration.y
        m.acceleration_or_force.z = cmd.acceleration.z

        m.yaw = getattr(cmd, 'yaw', 0.0)
        return m

    def _reached(self, x, y, z, tol=0.5):
        d = self.pose.pose.position
        return (d.x - x)**2 + (d.y - y)**2 + (d.z - z)**2 < tol * tol

    def wait_fcu(self):
        r = rospy.Rate(2)
        while not rospy.is_shutdown() and not self.state.connected:
            r.sleep()
        rospy.loginfo("FCU connected")

    def takeoff(self):
        rate = rospy.Rate(self.rate_hz)
        hover = self._pos_msg(0, 0, self.hover_alt)

        # Warm up setpoints (PX4 requires ~2s of continuous setpoints
        # before OFFBOARD mode switch)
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

            if (self.state.mode == "OFFBOARD" and self.state.armed
                    and self._reached(0, 0, self.hover_alt)):
                rospy.loginfo("Takeoff complete — waiting for EGO-Planner commands")
                return True
            rate.sleep()
        return False

    def run(self):
        self.wait_fcu()
        if not self.takeoff():
            return

        rate = rospy.Rate(self.rate_hz)
        hover_pos = None

        while not rospy.is_shutdown():
            now = rospy.Time.now()

            if self.got_cmd and (now - self.last_cmd_time) < self.cmd_timeout:
                # Active planning command → forward to PX4
                self.setpoint_pub.publish(self._target_msg(self.pending_cmd))
                hover_pos = None
            else:
                # No command or timeout → hold position
                if hover_pos is None:
                    d = self.pose.pose.position
                    hover_pos = self._pos_msg(
                        d.x, d.y, max(d.z, self.hover_alt))
                    if self.got_cmd:
                        rospy.logwarn(
                            "EGO-Planner cmd timeout (%.1fs) — holding position",
                            self.cmd_timeout.to_sec())
                hover_pos.header.stamp = rospy.Time.now()
                self.pos_pub.publish(hover_pos)

            rate.sleep()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hover_alt", type=float, default=2.5)
    ap.add_argument("--max_vel", type=float, default=3.0)
    ap.add_argument("--rate", type=float, default=50.0)
    ap.add_argument("--cmd_timeout", type=float, default=0.5)
    args, _ = ap.parse_known_args(rospy.myargv()[1:])
    EgoBridge(args).run()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
