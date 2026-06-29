#!/usr/bin/env python3
"""Replay the military patrol route by moving the Gazebo UAV model directly."""

import math

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetModelState, SetModelState, SpawnModel
from geometry_msgs.msg import Quaternion


def yaw_to_quaternion(yaw):
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def shortest_yaw_delta(a, b):
    return (b - a + math.pi) % (2.0 * math.pi) - math.pi


class MilitaryPatrolPreview:
    def __init__(self):
        rospy.init_node("military_patrol_preview", anonymous=False)

        self.model = rospy.get_param("~model", "iris_stereo_lidar")
        self.speed = max(0.2, float(rospy.get_param("~speed", 2.4)))
        self.rate_hz = max(5.0, float(rospy.get_param("~rate", 30.0)))
        self.loop = bool(rospy.get_param("~loop", True))
        self.start_delay = max(0.0, float(rospy.get_param("~start_delay", 3.0)))
        self.hover_time = max(0.0, float(rospy.get_param("~hover_time", 1.0)))
        self.default_z = float(rospy.get_param("~target_height", 2.4))
        self.waypoints = rospy.get_param("~waypoints", [])
        self.marker_enabled = bool(rospy.get_param("~marker", True))
        self.marker_model = rospy.get_param("~marker_model", "patrol_preview_marker")
        if len(self.waypoints) < 2:
            raise RuntimeError("~waypoints must contain at least two route points")

        rospy.wait_for_service("/gazebo/set_model_state", timeout=30)
        rospy.wait_for_service("/gazebo/get_model_state", timeout=30)
        self.set_model_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        self.get_model_state = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
        if self.marker_enabled:
            rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=30)
            self.spawn_model = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        else:
            self.spawn_model = None

    @staticmethod
    def marker_sdf():
        return """<?xml version='1.0'?>
<sdf version='1.6'>
  <model name='patrol_preview_marker'>
    <static>false</static>
    <allow_auto_disable>false</allow_auto_disable>
    <link name='link'>
      <gravity>false</gravity>
      <visual name='magenta_beacon'>
        <pose>0 0 0.45 0 0 0</pose>
        <geometry><sphere><radius>0.45</radius></sphere></geometry>
        <material>
          <ambient>1.0 0.05 0.85 1</ambient>
          <diffuse>1.0 0.05 0.85 1</diffuse>
          <emissive>0.45 0.0 0.35 1</emissive>
        </material>
      </visual>
      <visual name='cyan_stem'>
        <pose>0 0 -0.15 0 0 0</pose>
        <geometry><cylinder><radius>0.08</radius><length>1.2</length></cylinder></geometry>
        <material>
          <ambient>0.0 0.75 1.0 1</ambient>
          <diffuse>0.0 0.85 1.0 1</diffuse>
          <emissive>0.0 0.25 0.35 1</emissive>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""

    def spawn_marker(self):
        if not self.marker_enabled:
            return
        try:
            if self.get_model_state(self.marker_model, "world").success:
                return
        except rospy.ServiceException:
            pass
        first = self.normalized_wp(self.waypoints[0])
        try:
            self.spawn_model(
                self.marker_model,
                self.marker_sdf(),
                "",
                self.make_pose(first["x"], first["y"], first["z"] + 0.8, first["yaw"]),
                "world",
            )
        except rospy.ServiceException as exc:
            rospy.logwarn("Could not spawn preview marker: %s", exc)

    @staticmethod
    def make_pose(x, y, z, yaw):
        from geometry_msgs.msg import Pose

        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        pose.orientation = yaw_to_quaternion(yaw)
        return pose

    def wait_for_model(self):
        rate = rospy.Rate(2)
        while not rospy.is_shutdown():
            try:
                if self.get_model_state(self.model, "world").success:
                    return
            except rospy.ServiceException:
                pass
            rospy.loginfo("Waiting for Gazebo model: %s", self.model)
            rate.sleep()

    def normalized_wp(self, wp):
        return {
            "label": wp.get("label", "waypoint"),
            "x": float(wp.get("x", 0.0)),
            "y": float(wp.get("y", 0.0)),
            "z": float(wp.get("z", self.default_z)),
            "yaw": float(wp.get("yaw", 0.0)),
        }

    def set_pose(self, x, y, z, yaw):
        state = ModelState()
        state.model_name = self.model
        state.reference_frame = "world"
        state.pose.position.x = x
        state.pose.position.y = y
        state.pose.position.z = z
        state.pose.orientation = yaw_to_quaternion(yaw)
        ok = self.set_model_state(state).success

        if self.marker_enabled:
            marker = ModelState()
            marker.model_name = self.marker_model
            marker.reference_frame = "world"
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = z + 0.8
            marker.pose.orientation = yaw_to_quaternion(yaw)
            try:
                self.set_model_state(marker)
            except rospy.ServiceException:
                pass
        return ok

    def hover(self, wp):
        rate = rospy.Rate(self.rate_hz)
        deadline = rospy.Time.now() + rospy.Duration(self.hover_time)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            self.set_pose(wp["x"], wp["y"], wp["z"], wp["yaw"])
            rate.sleep()

    def fly_segment(self, start, end):
        dx = end["x"] - start["x"]
        dy = end["y"] - start["y"]
        dz = end["z"] - start["z"]
        distance = math.sqrt(dx * dx + dy * dy + dz * dz)
        duration = max(distance / self.speed, 0.6)
        steps = max(2, int(duration * self.rate_hz))
        yaw_delta = shortest_yaw_delta(start["yaw"], end["yaw"])
        rate = rospy.Rate(self.rate_hz)

        rospy.loginfo("Preview route: %s -> %s", start["label"], end["label"])
        for step in range(steps + 1):
            if rospy.is_shutdown():
                return False
            t = float(step) / float(steps)
            s = t * t * (3.0 - 2.0 * t)
            x = start["x"] + dx * s
            y = start["y"] + dy * s
            z = start["z"] + dz * s
            yaw = start["yaw"] + yaw_delta * s
            self.set_pose(x, y, z, yaw)
            rate.sleep()
        return True

    def run_once(self):
        route = [self.normalized_wp(wp) for wp in self.waypoints]
        self.set_pose(route[0]["x"], route[0]["y"], route[0]["z"], route[0]["yaw"])
        self.hover(route[0])
        for start, end in zip(route, route[1:]):
            if not self.fly_segment(start, end):
                return False
            self.hover(end)
        return True

    def run(self):
        self.wait_for_model()
        self.spawn_marker()
        if self.start_delay:
            rospy.sleep(self.start_delay)
        rospy.loginfo("Military patrol preview started for model %s", self.model)
        while not rospy.is_shutdown():
            if not self.run_once() or not self.loop:
                break


if __name__ == "__main__":
    try:
        MilitaryPatrolPreview().run()
    except rospy.ROSInterruptException:
        pass
