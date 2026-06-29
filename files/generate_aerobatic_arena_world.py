#!/usr/bin/env python3
"""Generate the Aerobatic-Planner-style Gazebo training arena."""

from __future__ import annotations

import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
OUTPUTS = [
    ROOT / "uav_sim_platform" / "worlds" / "aerobatic_arena.world",
    ROOT / "worlds" / "aerobatic_arena.world",
]


def f(value: float) -> str:
    text = f"{value:.4f}".rstrip("0").rstrip(".")
    return "0" if text == "-0" else text


def vec(values) -> str:
    return " ".join(f(v) for v in values)


def mat(rgba, spec=(0.08, 0.08, 0.08, 1.0)) -> str:
    return (
        "<material>"
        f"<ambient>{vec(rgba)}</ambient>"
        f"<diffuse>{vec(rgba)}</diffuse>"
        f"<specular>{vec(spec)}</specular>"
        "</material>"
    )


def box(name, xyz, size, rgba, rpy=(0, 0, 0), collision=True, spec=(0.08, 0.08, 0.08, 1.0)) -> str:
    c = f"<collision name=\"collision\"><geometry><box><size>{vec(size)}</size></box></geometry></collision>" if collision else ""
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{vec((*xyz, *rpy))}</pose>
      <link name="link">
        {c}
        <visual name="visual"><geometry><box><size>{vec(size)}</size></box></geometry>{mat(rgba, spec)}</visual>
      </link>
    </model>"""


def cylinder(name, xyz, radius, length, rgba, rpy=(0, 0, 0), collision=True, spec=(0.08, 0.08, 0.08, 1.0)) -> str:
    c = (
        f"<collision name=\"collision\"><geometry><cylinder><radius>{f(radius)}</radius><length>{f(length)}</length></cylinder></geometry></collision>"
        if collision
        else ""
    )
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{vec((*xyz, *rpy))}</pose>
      <link name="link">
        {c}
        <visual name="visual"><geometry><cylinder><radius>{f(radius)}</radius><length>{f(length)}</length></cylinder></geometry>{mat(rgba, spec)}</visual>
      </link>
    </model>"""


def sphere(name, xyz, radius, rgba, collision=False, spec=(0.05, 0.05, 0.05, 1.0)) -> str:
    c = f"<collision name=\"collision\"><geometry><sphere><radius>{f(radius)}</radius></sphere></geometry></collision>" if collision else ""
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{vec((*xyz, 0, 0, 0))}</pose>
      <link name="link">
        {c}
        <visual name="visual"><geometry><sphere><radius>{f(radius)}</radius></sphere></geometry>{mat(rgba, spec)}</visual>
      </link>
    </model>"""


def point_light(name, xyz, rgba, range_m=12.0) -> str:
    return f"""
    <light type="point" name="{name}">
      <cast_shadows>false</cast_shadows>
      <pose>{vec((*xyz, 0, 0, 0))}</pose>
      <diffuse>{vec(rgba)}</diffuse>
      <specular>{vec((min(1, rgba[0] * 0.5), min(1, rgba[1] * 0.5), min(1, rgba[2] * 0.5), 1))}</specular>
      <attenuation><range>{f(range_m)}</range><constant>0.55</constant><linear>0.02</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""


def vertical_ring(name, x, y, z, radius, tube, palette, segments=36) -> list[str]:
    """Ring in the Y-Z plane, so the UAV flies through it along X."""
    parts: list[str] = []
    chord = 2.0 * radius * math.sin(math.pi / segments)
    for i in range(segments):
        a0 = 2.0 * math.pi * i / segments
        a1 = 2.0 * math.pi * (i + 1) / segments
        am = 0.5 * (a0 + a1)
        ym = y + radius * math.cos(am)
        zm = z + radius * math.sin(am)
        dy = math.cos(a1) - math.cos(a0)
        dz = math.sin(a1) - math.sin(a0)
        roll = -math.atan2(dy, dz)
        color = palette[i % len(palette)]
        parts.append(cylinder(f"{name}_seg_{i:02d}", (x, ym, zm), tube, chord, color, rpy=(roll, 0, 0), collision=True, spec=(0.35, 0.35, 0.4, 1)))
    parts.append(point_light(f"{name}_glow", (x, y, z), palette[0], range_m=10 + radius * 2))
    return parts


def gate_tower(name, x, y, z, radius, palette, height_scale=1.0) -> list[str]:
    base_z = 0.08
    parts = [
        box(f"{name}_red_base", (x, y, base_z), (4.6, 2.6, 0.12), (0.92, 0.08, 0.04, 1), collision=False),
        box(f"{name}_left_block", (x, y - radius * 0.72, 1.0), (0.9, 0.85, 1.9), (0.15, 0.95, 0.35, 1)),
        box(f"{name}_right_block", (x, y + radius * 0.72, 1.0), (0.9, 0.85, 1.9), (0.08, 0.75, 0.95, 1)),
        cylinder(f"{name}_left_post", (x, y - radius * 0.72, z * 0.5), 0.055, z * height_scale, (0.0, 0.95, 0.95, 1)),
        cylinder(f"{name}_right_post", (x, y + radius * 0.72, z * 0.5), 0.055, z * height_scale, (0.0, 0.95, 0.95, 1)),
    ]
    parts.extend(vertical_ring(name, x, y, z, radius, 0.08, palette))
    return parts


def plane() -> str:
    return """
    <model name="white_grid_floor">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>90 70</size></plane></geometry>
          <surface><friction><ode><mu>80</mu><mu2>60</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>90 70</size></plane></geometry>
          <material><ambient>0.88 0.88 0.86 1</ambient><diffuse>0.90 0.90 0.88 1</diffuse><specular>0.05 0.05 0.05 1</specular></material>
        </visual>
      </link>
    </model>"""


def build_world() -> str:
    parts: list[str] = [plane()]

    # Floor grid, styled like the upstream Unity/RViz demos.
    for i, x in enumerate(range(-44, 45, 2)):
        color = (0.58, 0.58, 0.58, 1) if x % 10 else (0.38, 0.38, 0.38, 1)
        parts.append(box(f"floor_grid_x_{i}", (x, 0, 0.012), (0.018, 68, 0.012), color, collision=False))
    for i, y in enumerate(range(-34, 35, 2)):
        color = (0.58, 0.58, 0.58, 1) if y % 10 else (0.38, 0.38, 0.38, 1)
        parts.append(box(f"floor_grid_y_{i}", (0, y, 0.013), (88, 0.018, 0.012), color, collision=False))

    parts.extend([
        box("red_training_mat", (0, 0, 0.045), (34, 17, 0.06), (0.95, 0.05, 0.02, 1), collision=False, spec=(0.18, 0.04, 0.03, 1)),
        box("mat_front_edge", (0, -8.55, 0.09), (34.4, 0.12, 0.05), (1.0, 0.75, 0.18, 1), collision=False),
        box("mat_back_edge", (0, 8.55, 0.09), (34.4, 0.12, 0.05), (1.0, 0.75, 0.18, 1), collision=False),
        box("takeoff_mark_x", (-18, -5.8, 0.11), (1.6, 0.16, 0.025), (0.02, 0.02, 0.02, 1), collision=False),
        box("takeoff_mark_y", (-18, -5.8, 0.12), (0.16, 1.6, 0.025), (0.02, 0.02, 0.02, 1), collision=False),
        cylinder("blue_start_pole", (0, -1.0, 0.55), 0.08, 1.1, (0.02, 0.12, 0.95, 1)),
    ])

    # Deterministic point-cloud-like speckles on the red mat.
    for i in range(240):
        x = -16.5 + ((i * 37) % 330) / 10.0
        y = -8.0 + ((i * 53) % 160) / 10.0
        z = 0.11 + ((i * 17) % 11) * 0.002
        rgba = (1.0, 0.24 + ((i * 7) % 18) / 100.0, 0.12, 1) if i % 5 else (1.0, 0.92, 0.84, 1)
        parts.append(sphere(f"mat_speckle_{i:03d}", (x, y, z), 0.025, rgba, collision=False))

    rainbow = [
        (0.95, 0.02, 0.18, 1),
        (1.0, 0.62, 0.02, 1),
        (0.20, 1.0, 0.10, 1),
        (0.00, 0.95, 0.95, 1),
        (0.20, 0.28, 1.0, 1),
        (0.80, 0.05, 1.0, 1),
    ]
    parts.extend(gate_tower("left_inversion_gate", -12, 0, 5.4, 1.45, rainbow))
    parts.extend(gate_tower("right_powerloop_gate", 12, 0, 6.0, 1.65, list(reversed(rainbow))))
    parts.extend([
        box("center_gate_base", (0, 0, 0.78), (2.6, 1.6, 1.45), (0.18, 0.95, 0.25, 1)),
        cylinder("center_gate_left_post", (0, -0.72, 3.0), 0.045, 5.2, (0.0, 0.92, 0.92, 1)),
        cylinder("center_gate_right_post", (0, 0.72, 3.0), 0.045, 5.2, (0.0, 0.92, 0.92, 1)),
    ])
    parts.extend(vertical_ring("center_lower_ring", 0, 0, 3.9, 0.78, 0.065, rainbow[1:] + rainbow[:1], segments=30))
    parts.extend(vertical_ring("center_upper_ring", 0, 0, 5.75, 0.82, 0.065, rainbow[3:] + rainbow[:3], segments=30))

    for i, x in enumerate([-18, -12, -6, 0, 6, 12, 18]):
        parts.append(box(f"course_centerline_{i}", (x, 0, 0.13), (2.0, 0.08, 0.025), (1.0, 1.0, 1.0, 1), collision=False))

    parts.extend([
        point_light("red_mat_wash", (0, 0, 7.0), (1.0, 0.26, 0.12, 1), range_m=28),
        point_light("cyan_gate_wash", (-8, -5, 9.0), (0.12, 0.8, 1.0, 1), range_m=20),
        point_light("purple_gate_wash", (10, 4, 9.5), (0.85, 0.16, 1.0, 1), range_m=20),
    ])

    return f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="aerobatic_arena_world">
    <physics type="ode">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>500</real_time_update_rate>
      <ode><solver><type>quick</type><iters>80</iters><sor>1.25</sor></solver><constraints><cfm>0.0</cfm><erp>0.2</erp></constraints></ode>
    </physics>
    <scene>
      <ambient>0.72 0.72 0.74 1</ambient>
      <background>0.90 0.92 0.94 1</background>
      <shadows>true</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 50 0 0 0</pose>
      <diffuse>0.95 0.92 0.84 1</diffuse>
      <specular>0.2 0.2 0.18 1</specular>
      <direction>-0.35 0.25 -0.9</direction>
    </light>
{''.join(parts)}
    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>0 -30 18 0 0.42 1.57</pose>
        <view_controller>orbit</view_controller>
      </camera>
    </gui>
  </world>
</sdf>
"""


def main() -> None:
    text = build_world()
    for output in OUTPUTS:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(text, encoding="utf-8")
        print(output)


if __name__ == "__main__":
    main()
