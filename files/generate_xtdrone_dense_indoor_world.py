#!/usr/bin/env python3
"""Generate the dense XTDrone-style indoor world for ginger.

The generated world is self-contained: it only uses SDF primitive geometry so
Gazebo can load it without fetching external model assets.
"""

from __future__ import annotations

from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
OUTPUTS = [
    ROOT / "uav_sim_platform" / "worlds" / "xtdrone_dense_indoor.world",
    ROOT / "worlds" / "xtdrone_dense_indoor.world",
]


def f(value: float) -> str:
    text = f"{value:.3f}".rstrip("0").rstrip(".")
    if text == "-0":
        return "0"
    return text


def pose(x: float, y: float, z: float, r: float = 0, p: float = 0, yaw: float = 0) -> str:
    return " ".join(f(v) for v in (x, y, z, r, p, yaw))


def vec3(values: tuple[float, float, float]) -> str:
    return " ".join(f(v) for v in values)


def color(values: tuple[float, float, float, float]) -> str:
    return " ".join(f(v) for v in values)


def material(rgba: tuple[float, float, float, float], spec: tuple[float, float, float, float] | None = None) -> str:
    spec = spec or (0.05, 0.05, 0.05, 1)
    return (
        "<material>"
        f"<ambient>{color(rgba)}</ambient>"
        f"<diffuse>{color(rgba)}</diffuse>"
        f"<specular>{color(spec)}</specular>"
        "</material>"
    )


def box(
    name: str,
    xyz: tuple[float, float, float],
    size: tuple[float, float, float],
    rgba: tuple[float, float, float, float],
    *,
    rpy: tuple[float, float, float] = (0, 0, 0),
    collision: bool = True,
    spec: tuple[float, float, float, float] | None = None,
) -> str:
    collision_xml = (
        f"<collision name=\"collision\"><geometry><box><size>{vec3(size)}</size></box></geometry></collision>"
        if collision
        else ""
    )
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{pose(*xyz, *rpy)}</pose>
      <link name="link">
        {collision_xml}
        <visual name="visual"><geometry><box><size>{vec3(size)}</size></box></geometry>{material(rgba, spec)}</visual>
      </link>
    </model>"""


def cylinder(
    name: str,
    xyz: tuple[float, float, float],
    radius: float,
    length: float,
    rgba: tuple[float, float, float, float],
    *,
    rpy: tuple[float, float, float] = (0, 0, 0),
    collision: bool = True,
    spec: tuple[float, float, float, float] | None = None,
) -> str:
    collision_xml = (
        f"<collision name=\"collision\"><geometry><cylinder><radius>{f(radius)}</radius><length>{f(length)}</length></cylinder></geometry></collision>"
        if collision
        else ""
    )
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{pose(*xyz, *rpy)}</pose>
      <link name="link">
        {collision_xml}
        <visual name="visual"><geometry><cylinder><radius>{f(radius)}</radius><length>{f(length)}</length></cylinder></geometry>{material(rgba, spec)}</visual>
      </link>
    </model>"""


def sphere(
    name: str,
    xyz: tuple[float, float, float],
    radius: float,
    rgba: tuple[float, float, float, float],
    *,
    collision: bool = False,
    spec: tuple[float, float, float, float] | None = None,
) -> str:
    collision_xml = (
        f"<collision name=\"collision\"><geometry><sphere><radius>{f(radius)}</radius></sphere></geometry></collision>"
        if collision
        else ""
    )
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{pose(*xyz)}</pose>
      <link name="link">
        {collision_xml}
        <visual name="visual"><geometry><sphere><radius>{f(radius)}</radius></sphere></geometry>{material(rgba, spec)}</visual>
      </link>
    </model>"""


def point_light(
    name: str,
    xyz: tuple[float, float, float],
    rgba: tuple[float, float, float, float],
    *,
    range_m: float = 18,
    shadows: bool = False,
) -> str:
    return f"""
    <light type="point" name="{name}">
      <cast_shadows>{str(shadows).lower()}</cast_shadows>
      <pose>{pose(*xyz)}</pose>
      <diffuse>{color(rgba)}</diffuse>
      <specular>{color(tuple(min(1, v * 0.45) for v in rgba[:3]) + (1,))}</specular>
      <attenuation>
        <range>{f(range_m)}</range>
        <constant>0.55</constant>
        <linear>0.025</linear>
        <quadratic>0.002</quadratic>
      </attenuation>
    </light>"""


def plane(name: str, size: tuple[float, float], rgba: tuple[float, float, float, float]) -> str:
    return f"""
    <model name="{name}">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{f(size[0])} {f(size[1])}</size></plane></geometry>
          <surface><friction><ode><mu>80</mu><mu2>60</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{f(size[0])} {f(size[1])}</size></plane></geometry>
          {material(rgba, (0.03, 0.03, 0.03, 1))}
        </visual>
      </link>
    </model>"""


def vehicle(name: str, x: float, y: float, yaw: float, rgba: tuple[float, float, float, float]) -> list[str]:
    parts = [
        box(f"{name}_body", (x, y, 0.38), (2.15, 1.05, 0.55), rgba, rpy=(0, 0, yaw)),
        box(f"{name}_cab", (x - 0.2, y, 0.82), (1.05, 0.86, 0.42), tuple(min(1, c + 0.08) for c in rgba[:3]) + (1,), rpy=(0, 0, yaw)),
        box(f"{name}_windshield", (x - 0.76, y, 1.05), (0.08, 0.78, 0.25), (0.08, 0.18, 0.28, 1), rpy=(0, 0, yaw), collision=False, spec=(0.7, 0.8, 0.9, 1)),
        box(f"{name}_front_light_l", (x + 1.1, y - 0.34, 0.45), (0.05, 0.16, 0.12), (1.0, 0.92, 0.55, 1), rpy=(0, 0, yaw), collision=False),
        box(f"{name}_front_light_r", (x + 1.1, y + 0.34, 0.45), (0.05, 0.16, 0.12), (1.0, 0.92, 0.55, 1), rpy=(0, 0, yaw), collision=False),
    ]
    for i, (dx, dy) in enumerate(((0.72, 0.57), (-0.72, 0.57), (0.72, -0.57), (-0.72, -0.57))):
        parts.append(
            cylinder(
                f"{name}_wheel_{i}",
                (x + dx, y + dy, 0.25),
                0.18,
                0.18,
                (0.025, 0.025, 0.025, 1),
                rpy=(1.5708, 0, yaw),
            )
        )
    return parts


def gate(name: str, x: float, y: float, yaw: float, rgba: tuple[float, float, float, float], width: float = 3.0) -> list[str]:
    return [
        cylinder(f"{name}_left_post", (x, y - width / 2, 2.1), 0.08, 3.4, rgba, rpy=(0, 0, yaw)),
        cylinder(f"{name}_right_post", (x, y + width / 2, 2.1), 0.08, 3.4, rgba, rpy=(0, 0, yaw)),
        cylinder(f"{name}_top_bar", (x, y, 3.8), 0.08, width, rgba, rpy=(1.5708, 0, yaw)),
        cylinder(f"{name}_bottom_marker", (x, y, 0.35), 0.04, width, rgba, rpy=(1.5708, 0, yaw), collision=False),
        point_light(f"{name}_glow", (x, y, 3.65), rgba, range_m=7),
    ]


def rack(name: str, x: float, y: float, yaw: float) -> list[str]:
    parts: list[str] = []
    steel = (0.18, 0.20, 0.23, 1)
    shelf = (0.10, 0.12, 0.14, 1)
    palettes = [
        (0.76, 0.42, 0.20, 1),
        (0.22, 0.44, 0.70, 1),
        (0.78, 0.62, 0.28, 1),
        (0.28, 0.55, 0.42, 1),
    ]
    for i, (dx, dy) in enumerate(((-1.2, -0.55), (1.2, -0.55), (-1.2, 0.55), (1.2, 0.55))):
        parts.append(box(f"{name}_upright_{i}", (x + dx, y + dy, 2.2), (0.12, 0.12, 4.4), steel, rpy=(0, 0, yaw)))
    for level, z in enumerate((0.9, 2.15, 3.4)):
        parts.append(box(f"{name}_shelf_{level}", (x, y, z), (2.8, 1.35, 0.10), shelf, rpy=(0, 0, yaw)))
        for col, dx in enumerate((-0.7, 0.65)):
            rgba = palettes[(level + col) % len(palettes)]
            parts.append(box(f"{name}_crate_{level}_{col}", (x + dx, y, z + 0.43), (1.0, 1.0, 0.72), rgba, rpy=(0, 0, yaw)))
    return parts


def desk_cluster(name: str, x: float, y: float, yaw: float) -> list[str]:
    wood = (0.54, 0.35, 0.22, 1)
    panel = (0.20, 0.31, 0.38, 1)
    screen = (0.03, 0.08, 0.10, 1)
    chair = (0.12, 0.16, 0.20, 1)
    parts = [
        box(f"{name}_desk_a", (x - 0.75, y, 0.42), (1.15, 0.65, 0.72), wood, rpy=(0, 0, yaw)),
        box(f"{name}_desk_b", (x + 0.75, y, 0.42), (1.15, 0.65, 0.72), wood, rpy=(0, 0, yaw)),
        box(f"{name}_divider", (x, y, 0.96), (0.10, 1.65, 1.12), panel, rpy=(0, 0, yaw)),
        box(f"{name}_monitor_a", (x - 0.75, y - 0.30, 0.92), (0.62, 0.06, 0.36), screen, rpy=(0, 0, yaw), spec=(0.4, 0.8, 0.9, 1)),
        box(f"{name}_monitor_b", (x + 0.75, y + 0.30, 0.92), (0.62, 0.06, 0.36), screen, rpy=(0, 0, yaw), spec=(0.4, 0.8, 0.9, 1)),
        cylinder(f"{name}_chair_a", (x - 0.75, y + 0.75, 0.42), 0.32, 0.28, chair, rpy=(0, 0, yaw)),
        cylinder(f"{name}_chair_b", (x + 0.75, y - 0.75, 0.42), 0.32, 0.28, chair, rpy=(0, 0, yaw)),
    ]
    return parts


def planter(name: str, x: float, y: float) -> list[str]:
    return [
        box(f"{name}_base", (x, y, 0.28), (0.85, 0.85, 0.42), (0.42, 0.32, 0.24, 1)),
        cylinder(f"{name}_stem", (x, y, 1.05), 0.05, 1.2, (0.13, 0.28, 0.12, 1), collision=False),
        sphere(f"{name}_leaf_a", (x - 0.12, y + 0.08, 1.58), 0.36, (0.08, 0.42, 0.20, 1), collision=False),
        sphere(f"{name}_leaf_b", (x + 0.18, y - 0.12, 1.43), 0.31, (0.10, 0.50, 0.26, 1), collision=False),
    ]


def person_marker(name: str, x: float, y: float, yaw: float, rgba: tuple[float, float, float, float]) -> list[str]:
    return [
        cylinder(f"{name}_body", (x, y, 0.95), 0.18, 1.25, rgba, rpy=(0, 0, yaw)),
        sphere(f"{name}_head", (x, y, 1.68), 0.20, (0.86, 0.66, 0.50, 1), collision=True),
        cylinder(f"{name}_base_shadow", (x, y, 0.04), 0.28, 0.03, (0.02, 0.02, 0.02, 1), collision=False),
    ]


def build_world() -> str:
    parts: list[str] = []

    parts.append(plane("brushed_concrete_floor", (78, 54), (0.30, 0.32, 0.33, 1)))

    # Hall shell with a roof grid and an open central light well.
    wall = (0.58, 0.60, 0.62, 1)
    trim = (0.09, 0.10, 0.12, 1)
    parts += [
        box("north_outer_wall", (0, 25.2, 3.8), (76, 0.35, 7.6), wall),
        box("south_outer_wall", (0, -25.2, 3.8), (76, 0.35, 7.6), wall),
        box("east_outer_wall", (38.2, 0, 3.8), (0.35, 50, 7.6), wall),
        box("west_outer_wall", (-38.2, 0, 3.8), (0.35, 50, 7.6), wall),
        box("roof_north_slab", (0, 18.8, 7.85), (76, 12.6, 0.28), (0.42, 0.44, 0.47, 1)),
        box("roof_south_slab", (0, -18.8, 7.85), (76, 12.6, 0.28), (0.42, 0.44, 0.47, 1)),
        box("roof_west_slab", (-31, 0, 7.85), (14, 25, 0.28), (0.42, 0.44, 0.47, 1)),
        box("roof_east_slab", (31, 0, 7.85), (14, 25, 0.28), (0.42, 0.44, 0.47, 1)),
    ]
    for x in range(-32, 33, 8):
        parts.append(box(f"roof_truss_x_{x}", (x, 0, 7.45), (0.22, 49.5, 0.22), trim, collision=False))
    for y in range(-20, 21, 5):
        parts.append(box(f"roof_truss_y_{y}", (0, y, 7.48), (75, 0.18, 0.18), trim, collision=False))

    # Main indoor street and sidewalks.
    parts += [
        box("main_indoor_road", (0, 0, 0.025), (63, 5.2, 0.04), (0.045, 0.048, 0.052, 1), collision=False),
        box("north_sidewalk", (0, 3.45, 0.04), (63, 1.7, 0.05), (0.70, 0.70, 0.68, 1), collision=False),
        box("south_sidewalk", (0, -3.45, 0.04), (63, 1.7, 0.05), (0.70, 0.70, 0.68, 1), collision=False),
        box("start_pad", (-25, -16, 0.08), (3.4, 3.4, 0.08), (0.10, 0.13, 0.16, 1), collision=False),
        box("start_pad_h_1", (-25, -16, 0.145), (1.6, 0.18, 0.03), (0.92, 0.95, 0.92, 1), collision=False),
        box("start_pad_h_2", (-25, -16, 0.15), (0.18, 1.6, 0.03), (0.92, 0.95, 0.92, 1), collision=False),
    ]
    for i, x in enumerate(range(-28, 29, 7)):
        parts.append(box(f"road_center_dash_{i}", (x, 0, 0.08), (3.0, 0.16, 0.025), (1.0, 0.82, 0.18, 1), collision=False))
    for i, x in enumerate((-19, 18)):
        for j, y in enumerate((-1.9, -1.25, -0.6, 0.6, 1.25, 1.9)):
            parts.append(box(f"crosswalk_{i}_{j}", (x, y, 0.09), (1.0, 0.32, 0.025), (0.94, 0.94, 0.90, 1), collision=False))

    # Multi-UAV pads inspired by XTDrone formation workflows.
    pad_offsets = [(-27.4, -18.4), (-22.6, -18.4), (-27.4, -13.6), (-22.6, -13.6), (-25.0, -16.0)]
    for idx, (x, y) in enumerate(pad_offsets):
        parts.append(cylinder(f"xt_pad_{idx}", (x, y, 0.13), 0.92, 0.08, (0.08, 0.10, 0.13, 1), collision=False))
        parts.append(box(f"xt_pad_{idx}_mark_x", (x, y, 0.19), (1.10, 0.12, 0.025), (0.18, 0.78, 1.0, 1), collision=False))
        parts.append(box(f"xt_pad_{idx}_mark_y", (x, y, 0.195), (0.12, 1.10, 0.025), (0.18, 0.78, 1.0, 1), collision=False))

    # Low partition maze and office block.
    office_wall = (0.72, 0.74, 0.73, 1)
    for i, (x, y, sx, sy) in enumerate(
        [
            (-17, -10, 0.18, 9.5),
            (-10, -13.5, 14.0, 0.18),
            (-4, -9.0, 0.18, 8.5),
            (-13, -5.4, 8.0, 0.18),
            (-22.5, -12.5, 0.18, 8.0),
            (-20.0, -6.2, 5.2, 0.18),
        ]
    ):
        parts.append(box(f"office_partition_{i}", (x, y, 1.15), (sx, sy, 2.3), office_wall))
    for i, (x, y) in enumerate([(-20, -18), (-16, -17.2), (-12, -18.1), (-8, -17.0), (-20, -9.5), (-13, -9.3), (-7.2, -7.5)]):
        parts += desk_cluster(f"desk_cluster_{i}", x, y, 0)
    for i, (x, y) in enumerate([(-23.5, -8.0), (-9.2, -5.9), (-5.7, -14.8), (-18.8, -5.8)]):
        parts += planter(f"office_planter_{i}", x, y)

    # Warehouse racks and pallet alleys.
    for row, y in enumerate((10.0, 14.2, 18.4)):
        for col, x in enumerate((-28, -23, -18, -13, -8)):
            parts += rack(f"warehouse_r{row}_c{col}", x, y, 0)
    for i, x in enumerate((-30.5, -25.3, -20.4, -15.5, -10.2, -5.3)):
        parts.append(box(f"warehouse_floor_arrow_{i}", (x, 6.7, 0.08), (1.8, 0.28, 0.025), (1.0, 0.85, 0.16, 1), collision=False))
    parts += [
        box("forklift_base", (-5.5, 15.3, 0.45), (1.45, 0.92, 0.72), (0.95, 0.68, 0.12, 1)),
        box("forklift_mast", (-4.65, 15.3, 1.45), (0.16, 1.18, 2.4), (0.08, 0.09, 0.10, 1)),
        box("forklift_fork_l", (-4.00, 14.95, 0.34), (1.15, 0.10, 0.08), (0.08, 0.09, 0.10, 1)),
        box("forklift_fork_r", (-4.00, 15.65, 0.34), (1.15, 0.10, 0.08), (0.08, 0.09, 0.10, 1)),
    ]

    # Indoor city canyon: buildings, vehicles, street furniture.
    building_specs = [
        ("gallery_block_west", -28.0, 5.6, 4.2, 5.0, 4.2, (0.32, 0.36, 0.40, 1)),
        ("glass_lab", -19.0, 6.2, 5.5, 4.5, 5.7, (0.23, 0.35, 0.42, 1)),
        ("apartment_mockup", -8.0, 5.9, 5.6, 4.8, 6.2, (0.50, 0.46, 0.38, 1)),
        ("retail_front", 8.0, 5.8, 6.6, 4.3, 4.0, (0.52, 0.34, 0.28, 1)),
        ("server_room", 20.0, 5.8, 6.8, 4.8, 4.8, (0.30, 0.33, 0.36, 1)),
        ("south_lobby", 3.5, -7.3, 7.5, 4.0, 4.0, (0.38, 0.44, 0.50, 1)),
        ("south_tower_mock", 15.5, -7.4, 5.2, 4.4, 6.5, (0.43, 0.39, 0.32, 1)),
    ]
    for name, x, y, sx, sy, sz, rgba in building_specs:
        parts.append(box(f"{name}_body", (x, y, sz / 2), (sx, sy, sz), rgba))
        parts.append(box(f"{name}_roof_trim", (x, y, sz + 0.08), (sx + 0.45, sy + 0.45, 0.16), trim, collision=False))
        for k, z in enumerate([1.3, 2.6, 3.9, 5.2]):
            if z < sz - 0.2:
                parts.append(box(f"{name}_window_strip_{k}", (x, y - sy / 2 - 0.025, z), (sx * 0.72, 0.05, 0.38), (0.08, 0.24, 0.34, 1), collision=False, spec=(0.7, 0.85, 0.9, 1)))
    for i, args in enumerate(
        [
            (-14.0, -1.95, 0.08, (0.65, 0.12, 0.10, 1)),
            (-1.0, 1.95, 3.14, (0.10, 0.32, 0.62, 1)),
            (12.0, -1.8, 0.02, (0.18, 0.55, 0.28, 1)),
            (24.0, 1.8, 3.14, (0.78, 0.72, 0.16, 1)),
        ]
    ):
        parts += vehicle(f"street_vehicle_{i}", args[0], args[1], args[2], args[3])
    for i, x in enumerate(range(-28, 31, 8)):
        y = 4.85 if i % 2 == 0 else -4.85
        parts.append(cylinder(f"street_lamp_pole_{i}", (x, y, 2.0), 0.06, 4.0, (0.05, 0.06, 0.07, 1)))
        parts.append(cylinder(f"street_lamp_arm_{i}", (x, y - (0.55 if y > 0 else -0.55), 3.85), 0.035, 1.1, (0.05, 0.06, 0.07, 1), rpy=(1.5708, 0, 0), collision=False))
        parts.append(sphere(f"street_lamp_bulb_{i}", (x, y - (1.05 if y > 0 else -1.05), 3.83), 0.16, (1.0, 0.86, 0.48, 1), collision=False))
        parts.append(point_light(f"street_lamp_light_{i}", (x, y - (1.05 if y > 0 else -1.05), 3.7), (1.0, 0.80, 0.45, 1), range_m=11))

    # Gas-station-like UAV service hub from the visual reference, adapted for indoor testing.
    parts += [
        box("uav_hub_canopy_top", (29.2, -9.8, 3.25), (7.2, 4.2, 0.28), (0.86, 0.04, 0.03, 1)),
        box("uav_hub_canopy_white", (29.2, -9.8, 3.05), (7.0, 4.0, 0.12), (0.95, 0.94, 0.90, 1), collision=False),
        box("uav_hub_column_a", (26.2, -11.2, 1.55), (0.28, 0.28, 3.0), (0.92, 0.92, 0.88, 1)),
        box("uav_hub_column_b", (32.2, -11.2, 1.55), (0.28, 0.28, 3.0), (0.92, 0.92, 0.88, 1)),
        box("uav_hub_column_c", (26.2, -8.3, 1.55), (0.28, 0.28, 3.0), (0.92, 0.92, 0.88, 1)),
        box("uav_hub_column_d", (32.2, -8.3, 1.55), (0.28, 0.28, 3.0), (0.92, 0.92, 0.88, 1)),
        box("uav_hub_pump_a", (28.1, -9.6, 0.72), (0.62, 0.46, 1.25), (0.82, 0.08, 0.05, 1)),
        box("uav_hub_pump_b", (30.2, -9.6, 0.72), (0.62, 0.46, 1.25), (0.82, 0.08, 0.05, 1)),
        box("uav_hub_price_pole", (35.0, -9.8, 2.1), (0.25, 0.25, 4.2), (0.82, 0.82, 0.78, 1)),
        box("uav_hub_price_board", (35.0, -9.8, 4.6), (2.1, 0.22, 2.5), (0.76, 0.04, 0.03, 1)),
    ]
    for i, z in enumerate((4.1, 4.7, 5.3)):
        parts.append(box(f"uav_hub_price_digit_bar_{i}", (35.0, -9.93, z), (1.55, 0.04, 0.16), (1.0, 0.75, 0.22, 1), collision=False))
    parts.append(point_light("uav_hub_red_glow", (29.0, -9.7, 3.6), (1.0, 0.18, 0.12, 1), range_m=12))

    # Colorful planning gates, dense vertical obstacles and overhead bars.
    gate_colors = [
        (0.0, 0.75, 1.0, 1),
        (1.0, 0.23, 0.60, 1),
        (0.40, 1.0, 0.32, 1),
        (1.0, 0.72, 0.16, 1),
        (0.72, 0.38, 1.0, 1),
    ]
    for i, x in enumerate((-20, -10, 0, 10, 20)):
        parts += gate(f"flight_gate_{i}", x, 0.0, 0, gate_colors[i], width=3.2)
    for i, (x, y, z, sx, sy) in enumerate(
        [
            (-4, 9.0, 3.5, 7.0, 0.18),
            (4, 11.7, 4.6, 7.0, 0.18),
            (12, 14.6, 3.9, 7.0, 0.18),
            (20, 17.2, 5.2, 7.0, 0.18),
            (24, -15.0, 4.4, 8.5, 0.18),
            (17, -18.0, 3.6, 8.0, 0.18),
        ]
    ):
        parts.append(box(f"hanging_bar_{i}", (x, y, z), (sx, sy, 0.16), (0.90, 0.15, 0.12, 1)))
    for i, x in enumerate(range(2, 33, 5)):
        for j, y in enumerate((9.0, 13.0, 17.0, 21.0)):
            rgba = (0.12 + 0.03 * j, 0.36, 0.78 - 0.05 * j, 1)
            parts.append(cylinder(f"dense_column_{i}_{j}", (x, y, 2.15), 0.28, 4.3, rgba))

    # Cable tunnel: slim collidable lines at different heights.
    cable_color = (0.02, 0.02, 0.024, 1)
    for i, y in enumerate((-14.0, -12.4, -10.8, 8.1, 9.7, 11.3)):
        parts.append(cylinder(f"overhead_cable_{i}", (6, y, 5.25 + 0.18 * (i % 3)), 0.035, 34.0, cable_color, rpy=(0, 1.5708, 0)))
    for i, x in enumerate((-27, -18, -9, 0, 9, 18, 27)):
        parts.append(cylinder(f"vertical_cable_drop_{i}", (x, 9.7, 3.95), 0.025, 2.45, cable_color))

    # Dynamic-looking signs and people markers for object-detection style testing.
    sign_colors = [(1.0, 0.10, 0.12, 1), (0.12, 0.35, 1.0, 1), (0.10, 0.85, 0.36, 1)]
    for i, (x, y, rgba) in enumerate([(-16, 4.9, sign_colors[0]), (-3, -4.9, sign_colors[1]), (13, 4.9, sign_colors[2]), (25, -4.9, sign_colors[0])]):
        parts.append(box(f"bright_wayfinding_sign_{i}", (x, y, 2.65), (2.0, 0.10, 0.58), rgba, collision=False, spec=(0.5, 0.5, 0.5, 1)))
        parts.append(point_light(f"sign_glow_{i}", (x, y, 2.65), rgba, range_m=5))
    for i, args in enumerate([(-6, -3.7, 0, (0.18, 0.35, 0.78, 1)), (6, 3.8, 0.2, (0.82, 0.30, 0.18, 1)), (17, -3.6, -0.2, (0.22, 0.62, 0.32, 1)), (29, 3.8, 0, (0.60, 0.32, 0.72, 1))]):
        parts += person_marker(f"person_marker_{i}", *args)

    # Guard rails and wall-mounted feature panels give lidar/camera richer texture.
    for i, y in enumerate((-22.8, 22.8)):
        for j, x in enumerate(range(-32, 33, 8)):
            parts.append(box(f"wall_panel_{i}_{j}", (x, y, 2.6), (3.2, 0.08, 1.4), (0.12 + 0.02 * (j % 3), 0.22, 0.30 + 0.08 * (j % 2), 1), collision=False, spec=(0.4, 0.5, 0.55, 1)))
    for i, y in enumerate((-5.0, 5.0)):
        parts.append(cylinder(f"long_guardrail_{i}_top", (0, y, 0.95), 0.055, 61.0, (0.11, 0.12, 0.13, 1), rpy=(0, 1.5708, 0)))
        parts.append(cylinder(f"long_guardrail_{i}_mid", (0, y, 0.55), 0.04, 61.0, (0.11, 0.12, 0.13, 1), rpy=(0, 1.5708, 0), collision=False))
        for j, x in enumerate(range(-30, 31, 6)):
            parts.append(cylinder(f"long_guardrail_{i}_post_{j}", (x, y, 0.55), 0.04, 0.95, (0.11, 0.12, 0.13, 1)))

    # Extra skylight and ambient accents.
    parts += [
        point_light("cool_skylight_center", (0, 0, 7.0), (0.55, 0.78, 1.0, 1), range_m=35, shadows=True),
        point_light("warm_office_pool", (-15, -13, 5.2), (1.0, 0.76, 0.46, 1), range_m=18),
        point_light("warehouse_blue_pool", (-18, 15, 5.4), (0.35, 0.58, 1.0, 1), range_m=20),
        point_light("course_magenta_pool", (18, 12, 5.5), (1.0, 0.22, 0.62, 1), range_m=18),
    ]

    return f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="xtdrone_dense_indoor_world">

    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
      <ode>
        <solver><type>quick</type><iters>60</iters><sor>1.25</sor></solver>
        <constraints><cfm>0.0</cfm><erp>0.2</erp></constraints>
      </ode>
    </physics>

    <scene>
      <ambient>0.34 0.36 0.39 1</ambient>
      <background>0.055 0.060 0.070 1</background>
      <shadows>true</shadows>
    </scene>

    <light type="directional" name="soft_roof_sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 40 0 0 0</pose>
      <diffuse>0.72 0.74 0.76 1</diffuse>
      <specular>0.12 0.12 0.14 1</specular>
      <direction>-0.25 0.18 -0.95</direction>
    </light>
{''.join(parts)}
  </world>
</sdf>
"""


def main() -> None:
    world = build_world()
    for output in OUTPUTS:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(world, encoding="utf-8")
        print(output)


if __name__ == "__main__":
    main()
