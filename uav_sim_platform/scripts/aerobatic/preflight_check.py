#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""preflight_check.py — 特技飞行前置检查。

在启动 aerobatic_bridge 之前跑一遍，确保所有前置条件满足。
避免"飞到一半才发现推重比没改"这类惨剧。

用法:
  python3 preflight_check.py --t2w 4.0
  python3 preflight_check.py --t2w 4.0 --csv /tmp/ginger_loop.csv
"""
import argparse
import os
import sys
import subprocess
import numpy as np

G = 9.80665


def check_mark(ok, msg):
    sym = "\033[32m✓\033[0m" if ok else "\033[31m✗\033[0m"
    print(f"  {sym} {msg}")
    return ok


def check_px4_sdf(px4_dir, min_t2w):
    """检查 iris.sdf 的推重比。"""
    # 复用 tune 脚本的逻辑
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    try:
        from tune_thrust_to_weight import find_iris_sdf, current_t2w
    except ImportError:
        return check_mark(False, f"找不到 tune_thrust_to_weight 脚本")

    sdf = find_iris_sdf(px4_dir)
    if not sdf:
        return check_mark(False, f"找不到 iris.sdf (PX4 目录: {px4_dir})")

    with open(sdf) as f:
        text = f.read()

    payload_tokens = ("d435", "mid360", "block_laser")
    has_payload = any(tok in text for tok in payload_tokens)
    check_mark(not has_payload,
        "PX4 全局 iris 未内嵌 D435/Mid360 载荷"
        if not has_payload else
        "PX4 全局 iris 检测到 D435/Mid360 载荷 — 特技机应使用纯 iris，传感器请放在 ginger 模型层")
    if has_payload:
        return False

    info = current_t2w(text)
    if info is None:
        return check_mark(False, "无法解析 SDF 中的电机参数")

    thrust, mass = info[0], info[1]
    t2w = thrust / (mass * G)

    ok = t2w >= min_t2w * 0.95  # 允许 5% 误差
    return check_mark(ok,
        f"推重比 T2W = {t2w:.2f} (需要 ≥ {min_t2w:.1f})"
        + ("" if ok else f" — 运行 tune_thrust_to_weight.py --target {min_t2w}"))


def check_csv(csv_path, t2w):
    """检查轨迹 CSV 的峰值推力需求。"""
    if not csv_path:
        return check_mark(True, "无 CSV (将使用实时 topic)")

    if not os.path.isfile(csv_path):
        return check_mark(False, f"CSV 文件不存在: {csv_path}")

    try:
        data = np.loadtxt(csv_path, delimiter=",", skiprows=1)
    except Exception as e:
        return check_mark(False, f"CSV 读取失败: {e}")

    if data.shape[1] < 15:
        return check_mark(False, f"CSV 列数不足: {data.shape[1]} < 15")

    n_points = len(data)
    duration = data[-1, 0]

    # 检查峰值推力需求
    acc = data[:, 7:10]
    f = acc + np.array([0, 0, G])
    f_norm = np.linalg.norm(f, axis=1)
    t2w_need = f_norm.max() / G

    ok_t2w = t2w >= t2w_need
    check_mark(ok_t2w,
        f"轨迹 {n_points} 点, {duration:.1f}s, 峰值 T2W 需求 = {t2w_need:.2f}"
        + ("" if ok_t2w else f" > 当前设定 {t2w:.1f}!"))

    # 检查高度
    z_min = data[:, 3].min()
    ok_z = z_min > 0.5
    check_mark(ok_z,
        f"最低高度 z = {z_min:.1f}m"
        + ("" if ok_z else " — 轨迹过低, 可能撞地!"))

    return ok_t2w and ok_z


def check_ros():
    """检查 ROS 和 MAVROS 是否可用。"""
    try:
        import rospy
        ok = True
    except ImportError:
        ok = False
    check_mark(ok, "ROS Python (rospy)" + ("" if ok else " — 未安装或未 source"))

    try:
        from mavros_msgs.msg import AttitudeTarget, State
        ok2 = True
    except ImportError:
        ok2 = False
    check_mark(ok2, "MAVROS 消息类型" + ("" if ok2 else " — apt install ros-*-mavros-msgs"))

    return ok and ok2


def check_px4_running():
    """检查 PX4 SITL 是否在运行。"""
    try:
        result = subprocess.run(["pgrep", "-f", "px4"], capture_output=True)
        running = result.returncode == 0
    except FileNotFoundError:
        running = False
    return check_mark(running,
        "PX4 SITL 进程" + (" (运行中)" if running else " (未检测到 — 先启动仿真)"))


def check_gazebo_running():
    """检查 Gazebo 是否在运行。"""
    try:
        result = subprocess.run(["pgrep", "-f", "gzserver"], capture_output=True)
        running = result.returncode == 0
    except FileNotFoundError:
        running = False
    return check_mark(running,
        "Gazebo 进程" + (" (运行中)" if running else " (未检测到)"))


def main():
    ap = argparse.ArgumentParser(description="特技飞行前置检查")
    ap.add_argument("--t2w", type=float, default=4.0, help="目标推重比")
    ap.add_argument("--csv", default=None, help="轨迹 CSV 路径")
    ap.add_argument("--px4", default=os.path.expanduser(
        os.environ.get("PX4_DIR", "~/PX4-Autopilot")))
    ap.add_argument("--skip-runtime", action="store_true",
                    help="跳过运行时检查 (PX4/Gazebo 是否在跑)")
    args = ap.parse_args()

    print("\n\033[1m=== 特技飞行前置检查 ===\033[0m\n")

    all_ok = True

    print("[模型配置]")
    all_ok &= check_px4_sdf(args.px4, args.t2w)
    print()

    if args.csv:
        print("[轨迹验证]")
        all_ok &= check_csv(args.csv, args.t2w)
        print()

    print("[依赖检查]")
    all_ok &= check_ros()
    print()

    if not args.skip_runtime:
        print("[运行时]")
        check_px4_running()
        check_gazebo_running()
        print()

    if all_ok:
        print("\033[32m[PASS]\033[0m 所有前置检查通过，可以起飞!\n")
    else:
        print("\033[31m[FAIL]\033[0m 有检查项未通过，请修复后重试。\n")
        sys.exit(1)


if __name__ == "__main__":
    main()
