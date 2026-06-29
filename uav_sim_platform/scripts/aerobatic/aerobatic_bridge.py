#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""aerobatic_bridge.py — 把特技轨迹在 PX4 SITL + Gazebo 上执行出来。

迁移思路 (Aerobatic-Planner -> Gazebo):
  Aerobatic-Planner 原生用 Unity 可视化, 输出 MINCO/SE(3) 的全状态轨迹。
  要在 Gazebo+PX4 上飞, 关键不是改场景, 而是改"执行接口":
  位置环发不出倒飞, 必须把全状态用微分平坦换成 姿态+角速率+油门,
  通过 mavros 的 setpoint_raw/attitude (OFFBOARD) 高频下发。

输入两种 (二选一):
  1) --csv <file>     读 flip_traj.py 或 Aerobatic-Planner 导出的全状态 CSV
                      列: t,px,py,pz,vx,vy,vz,ax,ay,az,jx,jy,jz,yaw,yaw_rate
  2) --topic <name>   订阅真规划器实时全状态 (quadrotor_msgs/PositionCommand)
                      —— 想接真规划器时用这个, 其余逻辑不变

流程:
  连接 FCU -> 在起点位置悬停热身 -> 切 OFFBOARD + 解锁 -> 飞到轨迹起点
  -> 沿轨迹高频发姿态/角速率+油门 -> 跑完回到位置保持。

前置:
  - 机型推重比要够 (loop≈3.0, 翻滚更高), 见 tune_thrust_to_weight.py
  - PX4 放开姿态/角速率限幅与失效保护, 见 config/aerobatic_params.txt
"""
import argparse
import os
import sys

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import AttitudeTarget, State
from mavros_msgs.srv import CommandBool, CommandBoolRequest, SetMode, SetModeRequest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from diff_flat import flat_to_attitude  # noqa: E402


class AerobaticBridge:
    def __init__(self, args):
        if not rospy.core.is_initialized():
            rospy.init_node("aerobatic_bridge")
        self.t2w = args.t2w
        self.rate_hz = args.rate
        self.start_alt = args.start_alt

        self.traj = self._load_csv(args.csv) if args.csv else None
        self.live = None  # 实时全状态 (接真规划器时填充)

        self.state = State()
        self.pose = PoseStamped()
        self.att_pub = rospy.Publisher("/mavros/setpoint_raw/attitude",
                                       AttitudeTarget, queue_size=10)
        self.pos_pub = rospy.Publisher("/mavros/setpoint_position/local",
                                       PoseStamped, queue_size=10)
        rospy.Subscriber("/mavros/state", State, lambda m: setattr(self, "state", m))
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped,
                         lambda m: setattr(self, "pose", m))

        if args.topic:
            # 接真规划器: quadrotor_msgs/PositionCommand (position/velocity/acceleration/jerk/yaw)
            try:
                from quadrotor_msgs.msg import PositionCommand
                rospy.Subscriber(args.topic, PositionCommand, self._cmd_cb)
                rospy.loginfo("订阅实时轨迹: %s", args.topic)
            except ImportError:
                rospy.logwarn("没装 quadrotor_msgs, --topic 不可用, 退回 CSV 模式")

        rospy.wait_for_service("/mavros/cmd/arming", timeout=30)
        rospy.wait_for_service("/mavros/set_mode", timeout=30)
        self.arm = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)

    @staticmethod
    def _load_csv(path):
        data = np.loadtxt(path, delimiter=",", skiprows=1)
        rospy.loginfo("载入轨迹 %s: %d 点, 时长 %.1fs", path, len(data), data[-1, 0])
        return data

    def _cmd_cb(self, msg):
        p = np.array([msg.position.x, msg.position.y, msg.position.z])
        v = np.array([msg.velocity.x, msg.velocity.y, msg.velocity.z])
        a = np.array([msg.acceleration.x, msg.acceleration.y, msg.acceleration.z])
        j = np.zeros(3)
        for attr in ("jerk",):  # 有的版本带 jerk
            if hasattr(msg, attr):
                jk = getattr(msg, attr)
                j = np.array([jk.x, jk.y, jk.z])
        self.live = (p, v, a, j, msg.yaw, getattr(msg, "yaw_dot", 0.0))

    # ---------- helpers ----------
    def _pos_msg(self, x, y, z, yaw=0.0):
        m = PoseStamped()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = "map"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.pose.orientation.z = np.sin(yaw / 2.0)
        m.pose.orientation.w = np.cos(yaw / 2.0)
        return m

    def _att_msg(self, quat, rate, thrust):
        m = AttitudeTarget()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = "map"
        # 同时给姿态和角速率, 用 type_mask 选用机体角速率前馈更稳
        m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = quat
        m.body_rate.x, m.body_rate.y, m.body_rate.z = rate
        m.thrust = thrust
        # 不忽略任何字段 (PX4 会用 attitude + 角速率前馈 + thrust)
        m.type_mask = 0
        return m

    def _reached(self, x, y, z, tol=0.4):
        d = self.pose.pose.position
        return (d.x - x) ** 2 + (d.y - y) ** 2 + (d.z - z) ** 2 < tol * tol

    # ---------- phases ----------
    def wait_fcu(self):
        r = rospy.Rate(2)
        while not rospy.is_shutdown() and not self.state.connected:
            r.sleep()
        rospy.loginfo("FCU connected")

    def takeoff(self, start):
        rate = rospy.Rate(self.rate_hz)
        sx, sy, sz = start
        warm = self._pos_msg(sx, sy, max(sz, self.start_alt))
        for _ in range(100):
            warm.header.stamp = rospy.Time.now()
            self.pos_pub.publish(warm)
            rate.sleep()
        last_mode_req = rospy.Time(0)
        last_arm_req = rospy.Time(0)
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            if self.state.mode != "OFFBOARD" and now - last_mode_req > rospy.Duration(1):
                try:
                    resp = self.mode(SetModeRequest(custom_mode="OFFBOARD"))
                    rospy.loginfo("请求 OFFBOARD: sent=%s, current=%s", resp.mode_sent, self.state.mode)
                except rospy.ServiceException as exc:
                    rospy.logwarn("请求 OFFBOARD 失败: %s", exc)
                last_mode_req = now
            if not self.state.armed and now - last_arm_req > rospy.Duration(1):
                try:
                    resp = self.arm(CommandBoolRequest(value=True))
                    rospy.loginfo("请求解锁: success=%s, result=%s", resp.success, resp.result)
                except rospy.ServiceException as exc:
                    rospy.logwarn("请求解锁失败: %s", exc)
                last_arm_req = now
            warm.header.stamp = rospy.Time.now()
            self.pos_pub.publish(warm)
            if self.state.mode == "OFFBOARD" and self.state.armed and self._reached(sx, sy, max(sz, self.start_alt)):
                rospy.loginfo("到达起点, 准备进入特技段")
                return True
            rate.sleep()
        return False

    def run_csv(self):
        rate = rospy.Rate(self.rate_hz)
        t0 = rospy.Time.now().to_sec()
        T = self.traj[-1, 0]
        rospy.loginfo("=== AEROBATIC START (T=%.1fs, T2W=%.1f) ===", T, self.t2w)
        while not rospy.is_shutdown():
            t = rospy.Time.now().to_sec() - t0
            if t > T:
                break
            row = self._sample(t)
            a, j, yaw, yr = row[7:10], row[10:13], row[13], row[14]
            quat, brate, thr = flat_to_attitude(a, j, yaw, yr, self.t2w)
            self.att_pub.publish(self._att_msg(quat, brate, thr))
            rate.sleep()
        rospy.loginfo("=== AEROBATIC DONE, 改出悬停 ===")
        self.recover()

    def run_live(self):
        rate = rospy.Rate(self.rate_hz)
        rospy.loginfo("=== AEROBATIC (live topic) ===")
        while not rospy.is_shutdown():
            if self.live is None:
                rate.sleep(); continue
            p, v, a, j, yaw, yr = self.live
            quat, brate, thr = flat_to_attitude(a, j, yaw, yr, self.t2w)
            self.att_pub.publish(self._att_msg(quat, brate, thr))
            rate.sleep()

    def _sample(self, t):
        ts = self.traj[:, 0]
        i = np.searchsorted(ts, t)
        i = min(max(i, 1), len(ts) - 1)
        t1, t2 = ts[i - 1], ts[i]
        w = 0.0 if t2 == t1 else (t - t1) / (t2 - t1)
        return self.traj[i - 1] * (1 - w) + self.traj[i] * w

    def recover(self):
        rate = rospy.Rate(self.rate_hz)
        d = self.pose.pose.position
        hold = self._pos_msg(d.x, d.y, max(d.z, self.start_alt))
        self.mode(SetModeRequest(custom_mode="OFFBOARD"))
        for _ in range(int(self.rate_hz * 4)):
            if rospy.is_shutdown():
                break
            hold.header.stamp = rospy.Time.now()
            self.pos_pub.publish(hold)
            rate.sleep()

    def run(self):
        self.wait_fcu()
        start = (self.traj[0, 1], self.traj[0, 2], self.traj[0, 3]) if self.traj is not None else (0, 0, self.start_alt)
        if not self.takeoff(start):
            return
        if self.traj is not None:
            self.run_csv()
        else:
            self.run_live()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default=None)
    ap.add_argument("--topic", default=None)
    ap.add_argument("--t2w", type=float, default=4.0)
    ap.add_argument("--rate", type=float, default=100.0)
    ap.add_argument("--start_alt", type=float, default=3.0)
    # 兼容 rosrun 直接传, 也兼容 launch 的 _param
    args, _ = ap.parse_known_args(rospy.myargv()[1:])
    if not rospy.core.is_initialized():
        rospy.init_node("aerobatic_bridge")
    # 允许通过 rosparam 覆盖
    args.csv = args.csv or rospy.get_param("~csv", None)
    args.topic = args.topic or rospy.get_param("~topic", None)
    args.t2w = rospy.get_param("~t2w", args.t2w)
    args.rate = rospy.get_param("~rate", args.rate)
    args.start_alt = rospy.get_param("~start_alt", args.start_alt)
    if not args.csv and not args.topic:
        rospy.logerr("需要 --csv <file> 或 --topic <name> 之一")
        sys.exit(2)
    AerobaticBridge(args).run()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
