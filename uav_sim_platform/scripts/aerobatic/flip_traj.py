#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""flip_traj.py — 生成特技机动的全状态轨迹。

支持 loop / flip / split-S / roll，以及 Aerobatic-Planner 风格的
gate_course / planner_demo 门阵航迹。

输出列: t,px,py,pz,vx,vy,vz,ax,ay,az,jx,jy,jz,yaw,yaw_rate
这套全状态 CSV 正是 aerobatic_bridge.py 期望的输入, 也和
Aerobatic-Planner 采样导出的轨迹格式对齐 —— 想跑真规划器时, 把它导出的
轨迹按同样列写成 CSV 喂给 bridge 即可, 无需改 bridge。

为什么不用位置控制直接发: loop 顶点需要机体翻成"肚皮朝天", 位置环发不出
这种姿态, 必须走 姿态/角速率+油门。bridge 会用 diff_flat 把这里的全状态
换成姿态+油门。要翻得过去, 机型推重比得够 (见 tune_thrust_to_weight.py)。

用法:
  python3 flip_traj.py --maneuver loop --radius 4 --duration 4 --out loop.csv
  python3 flip_traj.py --maneuver flip --duration 1.5 --out flip.csv
  python3 flip_traj.py --maneuver split_s --out splits.csv
  python3 flip_traj.py --maneuver gate_course --duration 9 --out gates.csv
"""
import argparse
import numpy as np

G = 9.80665


def smootherstep(u):
    """6u^5-15u^4+10u^3, 端点一/二阶导为 0。返回 s, s', s'', s'''(对 u)。"""
    s = 6 * u**5 - 15 * u**4 + 10 * u**3
    ds = 30 * u**4 - 60 * u**3 + 30 * u**2
    dds = 120 * u**3 - 180 * u**2 + 60 * u
    ddds = 360 * u**2 - 360 * u + 60
    return s, ds, dds, ddds


def vertical_loop(t, T, r, center, entry_yaw=0.0):
    """x-z 平面竖直 loop。θ=0 起于底部, 逆时针一周。"""
    u = np.clip(t / T, 0, 1)
    s, ds, dds, ddds = smootherstep(u)
    th = 2 * np.pi * s
    dth = 2 * np.pi * ds / T
    ddth = 2 * np.pi * dds / T**2
    dddth = 2 * np.pi * ddds / T**3
    cx, cy, cz = center
    sin, cos = np.sin(th), np.cos(th)
    # 位置 (沿机头方向 x 前进, z 上爬)
    p = np.array([cx + r * sin, cy, cz + r * (1 - cos)])
    # 一阶
    v = np.array([r * cos * dth, 0, r * sin * dth])
    # 二阶
    a = np.array([r * (-sin * dth**2 + cos * ddth),
                  0,
                  r * (cos * dth**2 + sin * ddth)])
    # 三阶 (jerk)
    j = np.array([
        r * (-cos * dth**3 - sin * 3 * dth * ddth + cos * dddth),
        0,
        r * (-sin * dth**3 + cos * 3 * dth * ddth + sin * dddth),
    ])
    return p, v, a, j, entry_yaw, 0.0


def in_place_flip(t, T, axis="pitch"):
    """原地快速翻滚一周 (近似: 小幅位移 + 让 a 在竖直面绕一圈)。

    用一个半径很小、转得很快的竖直圆来逼"翻一圈", 顶点 a 向下 > g -> 倒置。
    """
    return vertical_loop(t, T, r=1.2, center=(0, 0, 0))


def split_s(t, T, r, top_z):
    """Split-S: 先半个横滚转倒置, 再拉半个 loop 反向俯冲改出。

    简化为下半 loop: 从倒置顶部 (z=top_z) 拉半圈到底部并反向。
    这里用上半 loop 的镜像: θ 从 π 到 2π。
    """
    u = np.clip(t / T, 0, 1)
    s, ds, dds, ddds = smootherstep(u)
    th = np.pi + np.pi * s          # π -> 2π
    dth = np.pi * ds / T
    ddth = np.pi * dds / T**2
    dddth = np.pi * ddds / T**3
    sin, cos = np.sin(th), np.cos(th)
    p = np.array([r * sin, 0, top_z + r * (1 - cos) - 2 * r])
    v = np.array([r * cos * dth, 0, r * sin * dth])
    a = np.array([r * (-sin * dth**2 + cos * ddth), 0,
                  r * (cos * dth**2 + sin * ddth)])
    j = np.array([r * (-cos * dth**3 - sin * 3 * dth * ddth + cos * dddth), 0,
                  r * (-sin * dth**3 + cos * 3 * dth * ddth + sin * dddth)])
    return p, v, a, j, 0.0, 0.0


def barrel_roll(t, T, fwd_speed, r):
    """桶滚: 沿 x 前进, 推力向量在 y-z 平面绕一圈 (机体绕速度轴 360°)。"""
    u = np.clip(t / T, 0, 1)
    s, ds, dds, ddds = smootherstep(u)
    phi = 2 * np.pi * s
    dphi = 2 * np.pi * ds / T
    ddphi = 2 * np.pi * dds / T**2
    dddphi = 2 * np.pi * ddds / T**3
    sin, cos = np.sin(phi), np.cos(phi)
    x = fwd_speed * t
    p = np.array([x, r * sin, r * (1 - cos)])
    v = np.array([fwd_speed, r * cos * dphi, r * sin * dphi])
    a = np.array([0, r * (-sin * dphi**2 + cos * ddphi),
                  r * (cos * dphi**2 + sin * ddphi)])
    j = np.array([0,
                  r * (-cos * dphi**3 - sin * 3 * dphi * ddphi + cos * dddphi),
                  r * (-sin * dphi**3 + cos * 3 * dphi * ddphi + sin * dddphi)])
    return p, v, a, j, 0.0, 0.0


def _quintic_hermite(t, T, p0, p1, v0, v1, a0=None, a1=None):
    """Quintic Hermite segment with analytic p/v/a/j.

    This gives C2-continuous waypoints when neighboring segments share
    velocities and zero endpoint accelerations. It is a compact stand-in for
    the MINCO sample stream exported by Aerobatic-Planner.
    """
    a0 = np.zeros(3) if a0 is None else np.asarray(a0, dtype=float)
    a1 = np.zeros(3) if a1 is None else np.asarray(a1, dtype=float)
    p0 = np.asarray(p0, dtype=float)
    p1 = np.asarray(p1, dtype=float)
    v0 = np.asarray(v0, dtype=float)
    v1 = np.asarray(v1, dtype=float)

    c0 = p0
    c1 = v0
    c2 = 0.5 * a0
    rhs = np.vstack((
        p1 - (c0 + c1 * T + c2 * T**2),
        v1 - (c1 + 2.0 * c2 * T),
        a1 - (2.0 * c2),
    ))
    M = np.array([
        [T**3, T**4, T**5],
        [3.0 * T**2, 4.0 * T**3, 5.0 * T**4],
        [6.0 * T, 12.0 * T**2, 20.0 * T**3],
    ])
    c3, c4, c5 = np.linalg.solve(M, rhs)

    p = c0 + c1 * t + c2 * t**2 + c3 * t**3 + c4 * t**4 + c5 * t**5
    v = c1 + 2.0 * c2 * t + 3.0 * c3 * t**2 + 4.0 * c4 * t**3 + 5.0 * c5 * t**4
    a = 2.0 * c2 + 6.0 * c3 * t + 12.0 * c4 * t**2 + 20.0 * c5 * t**3
    j = 6.0 * c3 + 24.0 * c4 * t + 60.0 * c5 * t**2
    return p, v, a, j


def gate_course(t, T):
    """Planner-style gate course through the new aerobatic arena.

    The waypoints align with the red platform and three ring groups in
    aerobatic_arena.world. The output is a smooth full-state stream, ready for
    SO3 replay or PX4 attitude-target execution.
    """
    pts = np.array([
        [-18.0, -5.8, 2.8],
        [-14.0, -2.0, 4.2],
        [-12.0,  0.0, 5.4],
        [ -5.0,  0.0, 4.2],
        [  0.0,  0.0, 5.8],
        [  6.0,  0.0, 4.5],
        [ 12.0,  0.0, 6.0],
        [ 18.0,  4.5, 3.2],
    ])
    # Relative segment weights: slower through gates, faster on transitions.
    weights = np.array([1.05, 0.75, 1.15, 0.95, 1.05, 1.05, 1.25])
    durations = T * weights / weights.sum()
    knots = np.concatenate(([0.0], np.cumsum(durations)))

    vels = np.zeros_like(pts)
    nominal_speed = 4.2
    for i in range(len(pts)):
        if i == 0:
            tangent = pts[1] - pts[0]
        elif i == len(pts) - 1:
            tangent = pts[-1] - pts[-2]
        else:
            tangent = pts[i + 1] - pts[i - 1]
        n = np.linalg.norm(tangent)
        if n > 1e-6:
            vels[i] = tangent / n * nominal_speed
    vels[0] *= 0.55
    vels[-1] *= 0.55

    idx = np.searchsorted(knots, np.clip(t, 0, T), side="right") - 1
    idx = int(np.clip(idx, 0, len(durations) - 1))
    tau = np.clip(t - knots[idx], 0, durations[idx])
    p, v, a, j = _quintic_hermite(
        tau, durations[idx], pts[idx], pts[idx + 1], vels[idx], vels[idx + 1])
    yaw = float(np.arctan2(v[1], v[0])) if np.linalg.norm(v[:2]) > 1e-6 else 0.0
    return p, v, a, j, yaw, 0.0


def generate(maneuver, T, dt, r, center, fwd):
    n = int(T / dt) + 1
    rows = []
    for k in range(n):
        t = k * dt
        if maneuver == "loop":
            p, v, a, j, yaw, yr = vertical_loop(t, T, r, center)
        elif maneuver == "flip":
            p, v, a, j, yaw, yr = in_place_flip(t, T)
        elif maneuver == "split_s":
            p, v, a, j, yaw, yr = split_s(t, T, r, center[2] + 2 * r)
        elif maneuver == "roll":
            p, v, a, j, yaw, yr = barrel_roll(t, T, fwd, r)
        elif maneuver in ("gate_course", "planner_demo"):
            p, v, a, j, yaw, yr = gate_course(t, T)
        else:
            raise ValueError(maneuver)
        rows.append([t, *p, *v, *a, *j, yaw, yr])
    return np.array(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--maneuver",
                    choices=["loop", "flip", "split_s", "roll", "gate_course", "planner_demo"],
                    default="loop")
    ap.add_argument("--duration", type=float, default=4.0)
    ap.add_argument("--dt", type=float, default=0.01)
    ap.add_argument("--radius", type=float, default=4.0)
    ap.add_argument("--fwd", type=float, default=4.0, help="roll 前进速度 m/s")
    ap.add_argument("--center", type=float, nargs=3, default=[0, 0, 6.0],
                    help="机动起始/中心点 (loop 起于底部该点)")
    ap.add_argument("--out", default="aerobatic_traj.csv")
    args = ap.parse_args()
    if args.maneuver in ("gate_course", "planner_demo") and args.duration == 4.0:
        args.duration = 9.0

    data = generate(args.maneuver, args.duration, args.dt,
                    args.radius, args.center, args.fwd)
    header = "t,px,py,pz,vx,vy,vz,ax,ay,az,jx,jy,jz,yaw,yaw_rate"
    np.savetxt(args.out, data, delimiter=",", header=header, comments="")

    # 报告: 峰值法向加速度 & 需要的最小推重比
    a_norm = np.linalg.norm(data[:, 7:10], axis=1)
    a_peak = a_norm.max()
    # 顶点处所需比推力 = |a + g e_z| 峰值
    f = data[:, 7:10] + np.array([0, 0, G])
    t2w_need = (np.linalg.norm(f, axis=1).max()) / G
    print(f"[ok] {args.maneuver}: {len(data)} 点, 时长 {args.duration}s -> {args.out}")
    print(f"     峰值加速度 {a_peak:.1f} m/s^2 ({a_peak/G:.1f} g)")
    if t2w_need <= 1.8:
        t2w_note = "默认 iris≈1.8 理论够用；PX4 特技建议仍调到 4.0 留控制余量"
    else:
        t2w_note = (
            "默认 iris≈1.8 不够, 用 tune_thrust_to_weight.py "
            f"调到 {max(4.0, round(t2w_need + 0.5, 1))}"
        )
    print(f"     执行所需最小推重比 T2W >= {t2w_need:.2f}  ({t2w_note})")
    if data[:, 3].min() < 0:
        print("     [!] 轨迹有 z<0 段, 调整 --center 抬高, 别撞地。")


if __name__ == "__main__":
    main()
