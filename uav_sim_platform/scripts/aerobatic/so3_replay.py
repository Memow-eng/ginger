#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SO3-style Gazebo replay for Aerobatic-Planner trajectories.

This is the smooth "planner visualization" path: read the same full-state CSV
used by aerobatic_bridge.py, map acceleration/jerk/yaw to SO3 attitude, and
kinematically place the Gazebo model through /gazebo/set_model_state.

It intentionally bypasses PX4 dynamics. Use it to verify the migrated planner
trajectory and arena first; then use aerobatic_bridge.py for the hard PX4
attitude-target execution.
"""
import argparse
import os
import sys

import numpy as np
import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from diff_flat import flat_to_attitude  # noqa: E402


def load_csv(path):
    data = np.loadtxt(path, delimiter=",", skiprows=1)
    if data.ndim != 2 or data.shape[1] < 15:
        raise RuntimeError("CSV must have columns: t,px,py,pz,vx,vy,vz,ax,ay,az,jx,jy,jz,yaw,yaw_rate")
    return data


def sample(data, t):
    ts = data[:, 0]
    i = np.searchsorted(ts, t)
    i = min(max(i, 1), len(ts) - 1)
    t1, t2 = ts[i - 1], ts[i]
    w = 0.0 if t2 == t1 else (t - t1) / (t2 - t1)
    return data[i - 1] * (1.0 - w) + data[i] * w


def state_from_row(model, row, t2w):
    p = row[1:4]
    a = row[7:10]
    j = row[10:13]
    yaw = row[13]
    yaw_rate = row[14]
    quat, _body_rate, _thrust = flat_to_attitude(a, j, yaw, yaw_rate, t2w)

    state = ModelState()
    state.model_name = model
    state.reference_frame = "world"
    state.pose.position.x = float(p[0])
    state.pose.position.y = float(p[1])
    state.pose.position.z = float(p[2])
    state.pose.orientation.w = float(quat[0])
    state.pose.orientation.x = float(quat[1])
    state.pose.orientation.y = float(quat[2])
    state.pose.orientation.z = float(quat[3])
    state.twist.linear.x = float(row[4])
    state.twist.linear.y = float(row[5])
    state.twist.linear.z = float(row[6])
    return state


def run(args):
    if not rospy.core.is_initialized():
        rospy.init_node("aerobatic_so3_replay")
    data = load_csv(args.csv)
    T = float(data[-1, 0])
    rospy.wait_for_service("/gazebo/set_model_state", timeout=30)
    set_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
    rate = rospy.Rate(args.rate)

    rospy.loginfo("SO3 replay: %s, %d samples, T=%.2fs, model=%s",
                  args.csv, len(data), T, args.model)
    while not rospy.is_shutdown():
        t0 = rospy.Time.now().to_sec()
        while not rospy.is_shutdown():
            t = (rospy.Time.now().to_sec() - t0) * args.speed
            if t > T:
                break
            resp = set_state(state_from_row(args.model, sample(data, t), args.t2w))
            if not resp.success:
                rospy.logwarn_throttle(1.0, "set_model_state failed: %s", resp.status_message)
            rate.sleep()
        if not args.loop:
            break
    rospy.loginfo("SO3 replay done")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default=None)
    ap.add_argument("--model", default="iris_aerobatic")
    ap.add_argument("--t2w", type=float, default=4.0)
    ap.add_argument("--rate", type=float, default=120.0)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--loop", action="store_true")
    args, _ = ap.parse_known_args(rospy.myargv()[1:])
    args.csv = args.csv or rospy.get_param("~csv", None)
    args.model = rospy.get_param("~model", args.model)
    args.t2w = rospy.get_param("~t2w", args.t2w)
    args.rate = rospy.get_param("~rate", args.rate)
    args.speed = rospy.get_param("~speed", args.speed)
    args.loop = rospy.get_param("~loop", args.loop)
    if not args.csv:
        rospy.logerr("SO3 replay needs --csv or private param ~csv")
        sys.exit(2)
    run(args)


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
