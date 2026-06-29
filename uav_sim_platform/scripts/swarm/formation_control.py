#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""formation_control.py — 多机集群编队控制 (XTDrone 风格)。

一个虚拟 leader 跟 leader_waypoints 走, 每架真机按所选队形的相对偏移
跟随 leader 当前位姿。支持运行时切换队形 (在 leader yaw 朝向下应用偏移)。

每架机走各自的 mavros 命名空间: /uav0, /uav1, ... (与 launch 里一致)。
全部以 OFFBOARD + 位置设定点控制 (编队不做特技, 位置环足够稳)。

运行时切换队形 (另开终端):
  rostopic pub /formation/pattern std_msgs/String "data: 'circle'" -1

用法:
  rosrun uav_sim_platform formation_control.py            # 读默认 config
  rosrun uav_sim_platform formation_control.py _config:=/path/to/patterns.yaml
"""
import math
import os

import rospy
import yaml
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandBoolRequest, SetMode, SetModeRequest
from std_msgs.msg import String


class Vehicle:
    """单机的 mavros 接口封装。"""
    def __init__(self, ns):
        self.ns = ns
        self.state = State()
        self.pose = PoseStamped()
        self.sp_pub = rospy.Publisher(f"/{ns}/mavros/setpoint_position/local",
                                      PoseStamped, queue_size=10)
        rospy.Subscriber(f"/{ns}/mavros/state", State, lambda m: setattr(self, "state", m))
        rospy.Subscriber(f"/{ns}/mavros/local_position/pose", PoseStamped,
                         lambda m: setattr(self, "pose", m))
        rospy.wait_for_service(f"/{ns}/mavros/cmd/arming", timeout=30)
        rospy.wait_for_service(f"/{ns}/mavros/set_mode", timeout=30)
        self.arm = rospy.ServiceProxy(f"/{ns}/mavros/cmd/arming", CommandBool)
        self.mode = rospy.ServiceProxy(f"/{ns}/mavros/set_mode", SetMode)

    def send(self, x, y, z, yaw=0.0):
        m = PoseStamped()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = "map"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        self.sp_pub.publish(m)


class Formation:
    def __init__(self):
        rospy.init_node("formation_control")
        cfg_path = rospy.get_param("~config",
                                   os.path.join(os.path.dirname(__file__),
                                                "..", "config", "formation_patterns.yaml"))
        with open(os.path.abspath(cfg_path)) as f:
            cfg = yaml.safe_load(f)
        self.cfg = cfg
        f = cfg["formation"]
        self.n = int(rospy.get_param("~num_uav", f["num_uav"]))
        self.height = float(f["takeoff_height"])
        self.speed = float(f["leader_speed"])
        self.spacing = float(f.get("spacing", 2.5))
        self.rate_hz = 30
        self.patterns = cfg["patterns"]
        self.pattern = rospy.get_param("~pattern", f["default_pattern"])
        self.waypoints = cfg.get("leader_waypoints", [])

        self.vehicles = [Vehicle(f"uav{i}") for i in range(self.n)]
        rospy.Subscriber("/formation/pattern", String, self._pattern_cb)
        self.leader = None  # (x,y,z,yaw)

    def _pattern_cb(self, msg):
        if msg.data in self.patterns:
            rospy.loginfo("切换队形 -> %s", msg.data)
            self.pattern = msg.data
        else:
            rospy.logwarn("未知队形: %s", msg.data)

    def offset(self, i):
        off = self.patterns[self.pattern]
        if i < len(off):
            return off[i]
        # Fallback for larger swarms: extend as a compact trailing grid.
        row = i // 3
        col = i % 3
        return [-row * self.spacing, (col - 1) * self.spacing, 0.0]

    def follower_target(self, i, leader):
        lx, ly, lz, lyaw = leader
        dx, dy, dz = self.offset(i)
        # 把机体系偏移按 leader yaw 旋到世界系
        c, s = math.cos(lyaw), math.sin(lyaw)
        wx = lx + c * dx - s * dy
        wy = ly + s * dx + c * dy
        wz = lz + dz
        return wx, wy, wz, lyaw

    def all_in_offboard_armed(self):
        return all(v.state.mode == "OFFBOARD" and v.state.armed for v in self.vehicles)

    def takeoff(self):
        rate = rospy.Rate(self.rate_hz)
        # leader 初始在第一个航点 (或原点) 上方
        if self.waypoints:
            w0 = self.waypoints[0]
            self.leader = (w0["x"], w0["y"], self.height, 0.0)
        else:
            self.leader = (0.0, 0.0, self.height, 0.0)

        # 先持续发设定点 (OFFBOARD 前置), 再逐机切 OFFBOARD+解锁
        for _ in range(100):
            self._publish_formation()
            rate.sleep()
        last = rospy.Time.now()
        rospy.loginfo("编队解锁 + 进 OFFBOARD ...")
        while not rospy.is_shutdown() and not self.all_in_offboard_armed():
            now = rospy.Time.now()
            if now - last > rospy.Duration(2.0):
                for v in self.vehicles:
                    if v.state.mode != "OFFBOARD":
                        v.mode(SetModeRequest(custom_mode="OFFBOARD"))
                    elif not v.state.armed:
                        v.arm(CommandBoolRequest(value=True))
                last = now
            self._publish_formation()
            rate.sleep()
        rospy.loginfo("编队就绪, 队形: %s", self.pattern)

    def _publish_formation(self):
        for i, v in enumerate(self.vehicles):
            x, y, z, yaw = self.follower_target(i, self.leader)
            v.send(x, y, z, yaw)

    def fly_leader(self):
        rate = rospy.Rate(self.rate_hz)
        if not self.waypoints:
            rospy.loginfo("无 leader 航迹, 原地保持队形。Ctrl-C 结束。")
            while not rospy.is_shutdown():
                self._publish_formation()
                rate.sleep()
            return
        lx, ly, lz, _ = self.leader
        for wp in self.waypoints:
            tx, ty, tz = wp["x"], wp["y"], wp["z"]
            rospy.loginfo("leader -> (%.1f, %.1f, %.1f)", tx, ty, tz)
            while not rospy.is_shutdown():
                dx, dy, dz = tx - lx, ty - ly, tz - lz
                dist = math.sqrt(dx * dx + dy * dy + dz * dz)
                if dist < 0.3:
                    break
                step = min(self.speed / self.rate_hz, dist)
                lx += dx / dist * step
                ly += dy / dist * step
                lz += dz / dist * step
                lyaw = math.atan2(dy, dx) if (dx * dx + dy * dy) > 0.04 else self.leader[3]
                self.leader = (lx, ly, lz, lyaw)
                self._publish_formation()
                rate.sleep()
        rospy.loginfo("航迹完成, 保持队形悬停。")
        while not rospy.is_shutdown():
            self._publish_formation()
            rate.sleep()

    def run(self):
        rate = rospy.Rate(1)
        for v in self.vehicles:
            while not rospy.is_shutdown() and not v.state.connected:
                rospy.loginfo_throttle(3, "等待 %s FCU ...", v.ns)
                rate.sleep()
        self.takeoff()
        self.fly_leader()


if __name__ == "__main__":
    try:
        Formation().run()
    except rospy.ROSInterruptException:
        pass
