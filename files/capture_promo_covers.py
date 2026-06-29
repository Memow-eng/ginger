#!/usr/bin/env python3
"""Capture promotional cover shots from the running Gazebo scene."""

from __future__ import annotations

import argparse
import math
import subprocess
import time
from pathlib import Path

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState
from sensor_msgs.msg import Image


SHOTS = [
    {
        "name": "01_gate_runway_neon",
        "pose": (-24.0, -2.6, 2.2, 0.06, 0.20, 0.02),
        "caption": "low pass along the colorful gate corridor",
    },
    {
        "name": "02_warehouse_canyon",
        "pose": (-30.5, 7.4, 3.1, 0.12, 0.23, 0.18),
        "caption": "warehouse racks and indoor logistics canyon",
    },
    {
        "name": "03_uav_service_hub",
        "pose": (22.0, -14.8, 1.65, -0.08, -0.05, 0.52),
        "caption": "low cinematic view of the UAV service hub",
    },
    {
        "name": "04_dense_city_overview",
        "pose": (-9.5, -9.0, 5.2, 0.14, 0.47, 0.52),
        "caption": "high oblique overview of offices, road, gates and signs",
    },
]


def quaternion_from_euler(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def set_model_pose(set_state: rospy.ServiceProxy, model: str, pose: tuple[float, float, float, float, float, float]) -> None:
    x, y, z, roll, pitch, yaw = pose
    qx, qy, qz, qw = quaternion_from_euler(roll, pitch, yaw)

    state = ModelState()
    state.model_name = model
    state.reference_frame = "world"
    state.pose.position.x = x
    state.pose.position.y = y
    state.pose.position.z = z
    state.pose.orientation.x = qx
    state.pose.orientation.y = qy
    state.pose.orientation.z = qz
    state.pose.orientation.w = qw
    state.twist.linear.x = 0
    state.twist.linear.y = 0
    state.twist.linear.z = 0
    state.twist.angular.x = 0
    state.twist.angular.y = 0
    state.twist.angular.z = 0
    result = set_state(state)
    if not result.success:
        raise RuntimeError(result.status_message)


def image_to_rgb_rows(msg: Image) -> list[bytes]:
    channels = {
        "rgb8": 3,
        "bgr8": 3,
        "rgba8": 4,
        "bgra8": 4,
    }.get(msg.encoding)
    if channels is None:
        raise RuntimeError(f"unsupported image encoding: {msg.encoding}")

    rows: list[bytes] = []
    raw = bytes(msg.data)
    for y in range(msg.height):
        row = raw[y * msg.step : y * msg.step + msg.width * channels]
        if msg.encoding == "rgb8":
            rows.append(row)
        elif msg.encoding == "bgr8":
            rows.append(bytes(v for px in range(0, len(row), 3) for v in (row[px + 2], row[px + 1], row[px])))
        elif msg.encoding == "rgba8":
            rows.append(bytes(v for px in range(0, len(row), 4) for v in (row[px], row[px + 1], row[px + 2])))
        elif msg.encoding == "bgra8":
            rows.append(bytes(v for px in range(0, len(row), 4) for v in (row[px + 2], row[px + 1], row[px])))
    return rows


def save_ppm(msg: Image, path: Path) -> None:
    rows = image_to_rgb_rows(msg)
    with path.open("wb") as out:
        out.write(f"P6\n{msg.width} {msg.height}\n255\n".encode("ascii"))
        for row in rows:
            out.write(row)


def convert_to_cover_png(ppm: Path, png: Path) -> bool:
    cmd = [
        "ffmpeg",
        "-y",
        "-hide_banner",
        "-loglevel",
        "error",
        "-i",
        str(ppm),
        "-vf",
        "scale=1280:960,crop=1280:720,eq=contrast=1.12:saturation=1.22:gamma=0.96,unsharp=5:5:0.65",
        str(png),
    ]
    try:
        subprocess.run(cmd, check=True)
        return True
    except (FileNotFoundError, subprocess.CalledProcessError):
        return False


def capture_shots(model: str, topic: str, out_dir: Path) -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    cover_dir = out_dir / "cover_16x9"
    cover_dir.mkdir(parents=True, exist_ok=True)

    rospy.init_node("ginger_promo_cover_capture", anonymous=True)
    rospy.wait_for_service("/gazebo/set_model_state", timeout=10)
    set_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)

    outputs: list[Path] = []
    for shot in SHOTS:
        name = shot["name"]
        pose = shot["pose"]
        print(f"[capture] {name}: {shot['caption']}")

        # Keep the model fixed for a short moment; the gazebo_only UAV is dynamic.
        for _ in range(10):
            set_model_pose(set_state, model, pose)
            time.sleep(0.05)

        msg = rospy.wait_for_message(topic, Image, timeout=8)
        set_model_pose(set_state, model, pose)
        msg = rospy.wait_for_message(topic, Image, timeout=8)

        ppm = out_dir / f"{name}.ppm"
        png = cover_dir / f"{name}_cover.png"
        save_ppm(msg, ppm)
        outputs.append(ppm)
        if convert_to_cover_png(ppm, png):
            outputs.append(png)
    return outputs


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", default="iris_stereo_lidar")
    parser.add_argument("--topic", default="/d435/color/image_raw")
    parser.add_argument("--out", default="promo_covers")
    args = parser.parse_args()

    outputs = capture_shots(args.model, args.topic, Path(args.out).resolve())
    for output in outputs:
        print(output)


if __name__ == "__main__":
    main()
