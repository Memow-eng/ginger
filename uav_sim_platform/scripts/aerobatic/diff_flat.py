#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""diff_flat.py — 四旋翼微分平坦 (differential flatness) 映射。

把轨迹的全状态 (位置 p, 速度 v, 加速度 a, jerk j, yaw, yaw_rate)
映射成执行所需的:
    - 姿态 R / 四元数 (允许倒置, 这就是 loop 顶点"肚皮朝天"的来源)
    - 机体角速率 ω = (ωx, ωy, ωz)
    - 归一化油门 thrust ∈ [0,1]  (送给 PX4 mavros AttitudeTarget)

坐标系: 世界 ENU, 机体 FLU, 推力沿机体 +z (向上)。
参考: Mellinger & Kumar, "Minimum snap trajectory generation and control
for quadrotors", ICRA 2011; Faessler et al. 2018.

只依赖 numpy, 没有 ROS 依赖, 方便单测。
"""
import numpy as np

G = 9.80665
EZ = np.array([0.0, 0.0, 1.0])


def _normalize(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else v


def rot_to_quat(R):
    """旋转矩阵 -> 四元数 (w, x, y, z)。"""
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def flat_to_attitude(acc, jerk, yaw, yaw_rate,
                     thrust_to_weight=4.0, mass=1.0):
    """全状态 -> (quat, body_rate, thrust_norm)。

    acc, jerk: 世界系 3-向量 (m/s^2, m/s^3)
    yaw, yaw_rate: 期望偏航 (rad, rad/s)
    thrust_to_weight: 机型最大推重比 (决定归一化油门标定)
    返回:
      quat        : (w,x,y,z)
      body_rate   : (wx,wy,wz) rad/s
      thrust_norm : [0,1]
    """
    # 所需比推力向量 (specific thrust = 推力/质量), 含抵消重力
    f = acc + G * EZ                      # m/s^2
    c = np.linalg.norm(f)                 # 比推力大小
    if c < 1e-6:
        # 自由落体附近, 姿态不定, 维持水平
        z_b = EZ.copy()
        c = 1e-6
    else:
        z_b = f / c                       # 机体 z 轴 = 推力方向 (可朝下 -> 倒飞)

    # 由 yaw 约束机体 x/y 轴
    x_c = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    y_b = _normalize(np.cross(z_b, x_c))
    # 退化保护: 当 z_b 与 x_c 几乎平行 (接近垂直俯冲) 时换参考轴
    if np.linalg.norm(np.cross(z_b, x_c)) < 1e-3:
        y_c = np.array([-np.sin(yaw), np.cos(yaw), 0.0])
        x_b = _normalize(np.cross(y_c, z_b))
        y_b = _normalize(np.cross(z_b, x_b))
    else:
        x_b = _normalize(np.cross(y_b, z_b))

    R = np.column_stack((x_b, y_b, z_b))
    quat = rot_to_quat(R)

    # 机体角速率 (由 jerk 投影到机体 x/y; yaw_rate 前馈到 z)
    # h_w = (jerk 在垂直于 z_b 的分量) / c
    j_perp = jerk - np.dot(jerk, z_b) * z_b
    h_w = j_perp / c
    wx = -float(np.dot(h_w, y_b))
    wy = float(np.dot(h_w, x_b))
    wz = float(yaw_rate * np.dot(EZ, z_b))
    body_rate = np.array([wx, wy, wz])

    # 归一化油门: hover 油门 ≈ 1/T2W; thrust_norm = (c/g)*(1/T2W)
    thrust_norm = (c / G) / thrust_to_weight
    thrust_norm = float(np.clip(thrust_norm, 0.0, 1.0))

    return quat, body_rate, thrust_norm


def yaw_from_quat(q):
    """四元数 (w,x,y,z) -> yaw。"""
    w, x, y, z = q
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


if __name__ == "__main__":
    # 自测: 悬停应得到水平姿态 + thrust≈1/T2W
    q, w, thr = flat_to_attitude(np.zeros(3), np.zeros(3), 0.0, 0.0,
                                 thrust_to_weight=4.0)
    print("hover quat:", np.round(q, 4), "rate:", np.round(w, 4), "thrust:", round(thr, 4))
    # 自测: loop 顶点, 向心加速度向下且 > g -> 推力方向朝下 -> 倒飞
    q2, w2, thr2 = flat_to_attitude(np.array([0, 0, -25.0]), np.zeros(3), 0.0, 0.0,
                                    thrust_to_weight=4.0)
    print("loop-top quat:", np.round(q2, 4), "(z<0 表示机体翻转/倒飞)", "thrust:", round(thr2, 4))
