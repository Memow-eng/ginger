#!/usr/bin/env python3
"""Generate the visual Collada mesh for the GX35 vision cinewhoop model.

The mesh is intentionally procedural so the frame dimensions and payload layout
can be adjusted without hand-editing a large DAE file.
"""

from __future__ import annotations

import math
from pathlib import Path
from xml.sax.saxutils import escape


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "meshes" / "gx35_vision_cinewhoop.dae"


def f(value: float) -> str:
    return f"{value:.6g}"


def vec_add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def vec_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vec_mul(a, s: float):
    return (a[0] * s, a[1] * s, a[2] * s)


def dot(a, b) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def length(v) -> float:
    return math.sqrt(dot(v, v))


def normalize(v):
    n = length(v)
    if n < 1e-9:
        return (0.0, 0.0, 0.0)
    return (v[0] / n, v[1] / n, v[2] / n)


def rotate_xyz(point, roll: float, pitch: float, yaw: float):
    x, y, z = point
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    y, z = y * cr - z * sr, y * sr + z * cr
    x, z = x * cp + z * sp, -x * sp + z * cp
    x, y = x * cy - y * sy, x * sy + y * cy
    return (x, y, z)


class Scene:
    def __init__(self):
        self.materials = {}
        self.geometries = []

    def material(self, name, rgba, specular=(0.2, 0.2, 0.2, 1.0), shininess=30.0):
        self.materials[name] = {
            "rgba": rgba,
            "specular": specular,
            "shininess": shininess,
        }

    def add(self, name, material, vertices, triangles):
        self.geometries.append(
            {
                "name": name,
                "material": material,
                "vertices": vertices,
                "triangles": triangles,
            }
        )


def add_box(scene, name, center, size, material, roll=0.0, pitch=0.0, yaw=0.0):
    sx, sy, sz = (size[0] / 2.0, size[1] / 2.0, size[2] / 2.0)
    local = [
        (-sx, -sy, -sz),
        (sx, -sy, -sz),
        (sx, sy, -sz),
        (-sx, sy, -sz),
        (-sx, -sy, sz),
        (sx, -sy, sz),
        (sx, sy, sz),
        (-sx, sy, sz),
    ]
    vertices = [vec_add(center, rotate_xyz(p, roll, pitch, yaw)) for p in local]
    quads = [
        (0, 1, 2, 3),
        (4, 7, 6, 5),
        (0, 4, 5, 1),
        (1, 5, 6, 2),
        (2, 6, 7, 3),
        (3, 7, 4, 0),
    ]
    triangles = []
    for a, b, c, d in quads:
        triangles.extend([(a, b, c), (a, c, d)])
    scene.add(name, material, vertices, triangles)


def add_chamfered_box(scene, name, center, size, bevel, material, roll=0.0, pitch=0.0, yaw=0.0):
    sx, sy, sz = (size[0] / 2.0, size[1] / 2.0, size[2] / 2.0)
    b = min(bevel, sx * 0.7, sy * 0.7)
    xy = [
        (-sx + b, -sy),
        (sx - b, -sy),
        (sx, -sy + b),
        (sx, sy - b),
        (sx - b, sy),
        (-sx + b, sy),
        (-sx, sy - b),
        (-sx, -sy + b),
    ]
    local = [(x, y, -sz) for x, y in xy] + [(x, y, sz) for x, y in xy]
    vertices = [vec_add(center, rotate_xyz(p, roll, pitch, yaw)) for p in local]
    n = len(xy)
    triangles = []
    for i in range(1, n - 1):
        triangles.append((0, i + 1, i))
        triangles.append((n, n + i, n + i + 1))
    for i in range(n):
        j = (i + 1) % n
        triangles.extend([(i, j, n + j), (i, n + j, n + i)])
    scene.add(name, material, vertices, triangles)


def add_prism_polygon(scene, name, center, points, height, material, roll=0.0, pitch=0.0, yaw=0.0):
    sz = height / 2.0
    local = [(x, y, -sz) for x, y in points] + [(x, y, sz) for x, y in points]
    vertices = [vec_add(center, rotate_xyz(p, roll, pitch, yaw)) for p in local]
    n = len(points)
    triangles = []
    for i in range(1, n - 1):
        triangles.append((0, i + 1, i))
        triangles.append((n, n + i, n + i + 1))
    for i in range(n):
        j = (i + 1) % n
        triangles.extend([(i, j, n + j), (i, n + j, n + i)])
    scene.add(name, material, vertices, triangles)


def add_cylinder_between(scene, name, p0, p1, radius, material, segments=24, caps=True):
    axis = vec_sub(p1, p0)
    axis_n = normalize(axis)
    ref = (0.0, 0.0, 1.0) if abs(axis_n[2]) < 0.9 else (0.0, 1.0, 0.0)
    u = normalize(cross(axis_n, ref))
    v = normalize(cross(axis_n, u))

    vertices = []
    for p in (p0, p1):
        for i in range(segments):
            a = 2.0 * math.pi * i / segments
            offset = vec_add(vec_mul(u, math.cos(a) * radius), vec_mul(v, math.sin(a) * radius))
            vertices.append(vec_add(p, offset))

    triangles = []
    for i in range(segments):
        j = (i + 1) % segments
        triangles.extend([(i, j, segments + j), (i, segments + j, segments + i)])

    if caps:
        c0 = len(vertices)
        vertices.append(p0)
        c1 = len(vertices)
        vertices.append(p1)
        for i in range(segments):
            j = (i + 1) % segments
            triangles.append((c0, j, i))
            triangles.append((c1, segments + i, segments + j))

    scene.add(name, material, vertices, triangles)


def add_z_cylinder(scene, name, center, radius, height, material, segments=32):
    p0 = (center[0], center[1], center[2] - height / 2.0)
    p1 = (center[0], center[1], center[2] + height / 2.0)
    add_cylinder_between(scene, name, p0, p1, radius, material, segments)


def add_x_cylinder(scene, name, center, radius, length_x, material, segments=32):
    p0 = (center[0] - length_x / 2.0, center[1], center[2])
    p1 = (center[0] + length_x / 2.0, center[1], center[2])
    add_cylinder_between(scene, name, p0, p1, radius, material, segments)


def add_ring(scene, name, center, inner_radius, outer_radius, height, material, segments=72):
    z0 = center[2] - height / 2.0
    z1 = center[2] + height / 2.0
    vertices = []
    for z in (z0, z1):
        for radius in (outer_radius, inner_radius):
            for i in range(segments):
                a = 2.0 * math.pi * i / segments
                vertices.append((center[0] + math.cos(a) * radius, center[1] + math.sin(a) * radius, z))

    outer_bottom = 0
    inner_bottom = segments
    outer_top = segments * 2
    inner_top = segments * 3
    triangles = []

    def quad(a, b, c, d):
        triangles.extend([(a, b, c), (a, c, d)])

    for i in range(segments):
        j = (i + 1) % segments
        quad(outer_bottom + i, outer_bottom + j, outer_top + j, outer_top + i)
        quad(inner_bottom + j, inner_bottom + i, inner_top + i, inner_top + j)
        quad(outer_top + i, outer_top + j, inner_top + j, inner_top + i)
        quad(outer_bottom + j, outer_bottom + i, inner_bottom + i, inner_bottom + j)

    scene.add(name, material, vertices, triangles)


def add_propeller(scene, name, center, radius, material, blades=3, clockwise=True, phase=0.0):
    root = radius * 0.24
    sections = 7
    vertices = []
    triangles = []

    for blade in range(blades):
        base = phase + 2.0 * math.pi * blade / blades
        start_index = len(vertices)
        for k in range(sections):
            t = k / (sections - 1)
            r = root + (radius - root) * t
            sweep = (0.24 * t * t) * (-1.0 if clockwise else 1.0)
            angle = base + sweep
            radial = (math.cos(angle), math.sin(angle), 0.0)
            tangent = (-math.sin(angle), math.cos(angle), 0.0)
            width = 0.007 + 0.018 * math.sin(math.pi * t) * (1.0 - 0.25 * t)
            camber = 0.0035 * math.sin(math.pi * t)
            twist = (t - 0.5) * (0.002 if clockwise else -0.002)
            mid = (center[0] + radial[0] * r, center[1] + radial[1] * r, center[2] + camber)
            left = vec_add(mid, vec_mul(tangent, width * 0.5))
            right = vec_add(mid, vec_mul(tangent, -width * 0.5))
            vertices.append((left[0], left[1], left[2] + twist))
            vertices.append((right[0], right[1], right[2] - twist))

        for k in range(sections - 1):
            a = start_index + k * 2
            b = a + 1
            c = a + 2
            d = a + 3
            triangles.extend([(a, b, d), (a, d, c)])

    scene.add(name, material, vertices, triangles)


def add_battery_details(scene):
    dz = 0.018
    # Main pack and caps.
    add_chamfered_box(scene, "battery_silver_wrap", (0.0, 0.0, 0.092 + dz), (0.118, 0.044, 0.034), 0.006, "battery_silver")
    add_chamfered_box(scene, "battery_front_cap", (0.061, 0.0, 0.092 + dz), (0.008, 0.046, 0.036), 0.004, "rubber_black")
    add_chamfered_box(scene, "battery_rear_cap", (-0.061, 0.0, 0.092 + dz), (0.008, 0.046, 0.036), 0.004, "rubber_black")
    add_box(scene, "battery_top_label_green", (0.006, 0.0, 0.1095 + dz), (0.084, 0.035, 0.0015), "label_green")
    add_box(scene, "battery_top_label_white", (-0.043, 0.0, 0.1104 + dz), (0.020, 0.032, 0.0017), "label_white")
    add_box(scene, "battery_side_label", (0.006, -0.0226, 0.094 + dz), (0.078, 0.0018, 0.017), "label_green")
    add_box(scene, "battery_side_black_badge", (-0.039, -0.0237, 0.092 + dz), (0.030, 0.0018, 0.014), "label_black")
    for idx, y in enumerate([-0.014, 0.0, 0.014]):
        add_box(scene, f"battery_cell_ridge_{idx}", (0.0, y, 0.092 + dz), (0.110, 0.002, 0.037), "battery_ridge")

    # Velcro straps over the top-mounted pack.
    add_box(scene, "battery_front_velcro", (0.032, 0.0, 0.113 + dz), (0.014, 0.064, 0.006), "velcro_black")
    add_box(scene, "battery_rear_velcro", (-0.036, 0.0, 0.113 + dz), (0.014, 0.064, 0.006), "velcro_black")
    add_box(scene, "strap_front_drop", (0.032, 0.0, 0.078 + dz), (0.012, 0.052, 0.012), "velcro_black")

    # Suggest a small QR label on the front end.
    add_box(scene, "battery_qr_white", (0.0652, 0.010, 0.092 + dz), (0.0015, 0.014, 0.014), "label_white")
    for i, (dy, zoff) in enumerate([(-0.004, -0.004), (0.003, -0.004), (-0.004, 0.003), (0.005, 0.004)]):
        add_box(scene, f"battery_qr_mark_{i}", (0.0662, 0.010 + dy, 0.110 + zoff), (0.0017, 0.003, 0.003), "label_black")


def add_onboard_computer(scene):
    # Middle flight computer / companion computer stack under the top battery.
    add_chamfered_box(scene, "onboard_computer_case", (0.002, 0.0, 0.076), (0.094, 0.056, 0.020), 0.005, "computer_black")
    add_chamfered_box(scene, "onboard_computer_bottom_pcb", (0.002, 0.0, 0.064), (0.098, 0.058, 0.003), 0.003, "computer_pcb")
    add_chamfered_box(scene, "onboard_computer_top_plate", (0.002, 0.0, 0.0875), (0.090, 0.052, 0.003), 0.004, "dark_grey")

    # Heat-sink fins. Thin repeated ribs are what sells this as an onboard computer.
    for idx, y in enumerate([-0.020, -0.013, -0.006, 0.001, 0.008, 0.015, 0.022]):
        add_box(scene, f"computer_heatsink_fin_{idx}", (0.002, y, 0.092), (0.082, 0.0025, 0.012), "heatsink_black")
    for idx, x in enumerate([-0.030, -0.018, -0.006, 0.006, 0.018, 0.030]):
        add_box(scene, f"computer_side_vent_{idx}", (x, 0.0292, 0.078), (0.008, 0.0018, 0.008), "slot_black")

    # Front and side ports: USB, Ethernet, TF slot, status LEDs.
    add_box(scene, "computer_usb_blue", (0.0505, -0.014, 0.076), (0.002, 0.014, 0.008), "port_blue")
    add_box(scene, "computer_usb_black", (0.0505, 0.004, 0.076), (0.002, 0.014, 0.008), "slot_black")
    add_box(scene, "computer_ethernet_shell", (0.0508, 0.021, 0.076), (0.002, 0.017, 0.012), "port_metal")
    add_box(scene, "computer_ethernet_dark", (0.0520, 0.021, 0.076), (0.0015, 0.013, 0.008), "slot_black")
    add_box(scene, "computer_tf_slot", (-0.026, -0.029, 0.075), (0.020, 0.0018, 0.003), "slot_black")
    add_box(scene, "computer_side_usb", (0.018, -0.029, 0.076), (0.019, 0.002, 0.006), "port_metal")
    add_box(scene, "computer_status_led_green", (-0.043, -0.0292, 0.082), (0.004, 0.0016, 0.004), "led_green")
    add_box(scene, "computer_status_led_orange", (-0.036, -0.0292, 0.082), (0.004, 0.0016, 0.004), "led_orange")

    for idx, (x, y) in enumerate([(0.039, 0.023), (0.039, -0.023), (-0.039, 0.023), (-0.039, -0.023)]):
        add_z_cylinder(scene, f"computer_mount_screw_{idx}", (x, y, 0.090), 0.0022, 0.003, "screw_metal", 16)


def add_camera(scene):
    # Front pure-vision camera with a visible lens stack.
    add_chamfered_box(scene, "camera_cage", (0.119, 0.0, 0.041), (0.026, 0.042, 0.030), 0.004, "camera_black")
    add_chamfered_box(scene, "camera_face_plate", (0.134, 0.0, 0.041), (0.004, 0.038, 0.026), 0.003, "dark_grey")
    add_x_cylinder(scene, "camera_outer_lens_ring", (0.139, 0.0, 0.041), 0.0125, 0.006, "rubber_black", 36)
    add_x_cylinder(scene, "camera_inner_glass", (0.143, 0.0, 0.041), 0.0085, 0.003, "lens_blue", 36)
    add_x_cylinder(scene, "camera_aperture", (0.145, 0.0, 0.041), 0.0045, 0.0015, "lens_dark", 32)
    add_box(scene, "camera_glass_highlight", (0.147, 0.003, 0.046), (0.0012, 0.004, 0.002), "lens_highlight")

    # Side plates around the FPV camera.
    add_chamfered_box(scene, "camera_left_bracket", (0.115, 0.027, 0.041), (0.035, 0.004, 0.034), 0.002, "carbon_black")
    add_chamfered_box(scene, "camera_right_bracket", (0.115, -0.027, 0.041), (0.035, 0.004, 0.034), 0.002, "carbon_black")
    add_z_cylinder(scene, "camera_left_screw", (0.128, 0.029, 0.050), 0.0022, 0.003, "screw_metal", 16)
    add_z_cylinder(scene, "camera_right_screw", (0.128, -0.029, 0.050), 0.0022, 0.003, "screw_metal", 16)


def add_frame(scene):
    motor_centers = [
        (0.087, 0.087, 0.0),
        (0.087, -0.087, 0.0),
        (-0.087, 0.087, 0.0),
        (-0.087, -0.087, 0.0),
    ]

    # Translucent duct guards and bridge ribs.
    for idx, (x, y, z) in enumerate(motor_centers):
        add_ring(scene, f"smoke_duct_{idx}", (x, y, z), 0.063, 0.076, 0.024, "duct_smoke", 84)
        add_ring(scene, f"duct_top_lip_{idx}", (x, y, z + 0.015), 0.066, 0.074, 0.006, "duct_edge_smoke", 84)
        for rib_idx, angle in enumerate([0.0, math.pi / 2.0, math.pi, 3.0 * math.pi / 2.0]):
            rib_center = (x + math.cos(angle) * 0.035, y + math.sin(angle) * 0.035, 0.003)
            add_box(scene, f"duct_spoke_{idx}_{rib_idx}", rib_center, (0.055, 0.006, 0.012), "duct_edge_smoke", yaw=angle)
            screw_center = (x + math.cos(angle + 0.45) * 0.070, y + math.sin(angle + 0.45) * 0.070, 0.018)
            add_z_cylinder(scene, f"duct_lip_screw_{idx}_{rib_idx}", screw_center, 0.0020, 0.003, "screw_metal", 12)
        add_z_cylinder(scene, f"motor_{idx}_black_bell", (x, y, 0.014), 0.015, 0.014, "motor_black", 32)
        add_z_cylinder(scene, f"motor_{idx}_copper_stator", (x, y, 0.005), 0.017, 0.006, "copper", 32)
        add_z_cylinder(scene, f"motor_{idx}_silver_hub", (x, y, 0.024), 0.006, 0.006, "screw_metal", 24)
        add_propeller(scene, f"propeller_{idx}", (x, y, 0.030), 0.052, "prop_smoke", phase=idx * 0.45, clockwise=idx % 2 == 0)

    # Duct-to-duct molded bridges.
    add_box(scene, "front_duct_bridge", (0.087, 0.0, 0.003), (0.027, 0.058, 0.016), "duct_smoke")
    add_box(scene, "rear_duct_bridge", (-0.087, 0.0, 0.003), (0.027, 0.058, 0.016), "duct_smoke")
    add_box(scene, "left_duct_bridge", (0.0, 0.087, 0.003), (0.058, 0.027, 0.016), "duct_smoke")
    add_box(scene, "right_duct_bridge", (0.0, -0.087, 0.003), (0.058, 0.027, 0.016), "duct_smoke")

    # Carbon frame plates and arms. Polygon plates avoid the toy-like rectangle look.
    lower_plate = [
        (0.082, -0.026),
        (0.064, -0.045),
        (-0.060, -0.045),
        (-0.085, -0.024),
        (-0.085, 0.024),
        (-0.060, 0.045),
        (0.064, 0.045),
        (0.082, 0.026),
    ]
    upper_plate = [
        (0.076, -0.031),
        (0.054, -0.046),
        (-0.054, -0.046),
        (-0.076, -0.031),
        (-0.076, 0.031),
        (-0.054, 0.046),
        (0.054, 0.046),
        (0.076, 0.031),
    ]
    add_prism_polygon(scene, "lower_carbon_plate", (0.0, 0.0, 0.020), lower_plate, 0.006, "carbon_black")
    add_prism_polygon(scene, "upper_carbon_plate", (0.0, 0.0, 0.061), upper_plate, 0.006, "carbon_black")
    add_prism_polygon(scene, "front_nose_plate", (0.088, 0.0, 0.061),
                      [(0.034, -0.025), (0.020, -0.034), (-0.031, -0.022), (-0.031, 0.022), (0.020, 0.034), (0.034, 0.025)],
                      0.006, "carbon_black")
    add_prism_polygon(scene, "rear_tail_plate", (-0.088, 0.0, 0.061),
                      [(0.028, -0.022), (-0.021, -0.031), (-0.034, -0.018), (-0.034, 0.018), (-0.021, 0.031), (0.028, 0.022)],
                      0.006, "carbon_black")
    add_prism_polygon(scene, "upper_plate_weave_inset", (0.0, 0.0, 0.065),
                      [(x * 0.82, y * 0.78) for x, y in upper_plate], 0.0015, "carbon_weave")

    for idx, (x, y, _z) in enumerate(motor_centers):
        yaw = math.atan2(y, x)
        arm_len = math.sqrt(x * x + y * y) * 1.45
        arm_center = (x * 0.45, y * 0.45, 0.032)
        add_box(scene, f"diagonal_arm_{idx}", arm_center, (arm_len, 0.018, 0.006), "carbon_black", yaw=yaw)
        add_box(scene, f"arm_top_skin_{idx}", (arm_center[0], arm_center[1], 0.037), (arm_len * 0.82, 0.008, 0.002), "carbon_weave", yaw=yaw)
        add_z_cylinder(scene, f"motor_mount_screw_a_{idx}", (x + 0.010, y, 0.029), 0.0024, 0.004, "screw_metal", 12)
        add_z_cylinder(scene, f"motor_mount_screw_b_{idx}", (x - 0.010, y, 0.029), 0.0024, 0.004, "screw_metal", 12)

    # Gold standoffs, close to the look in the reference drone.
    for idx, (x, y) in enumerate([(0.062, 0.040), (0.062, -0.040), (-0.062, 0.040), (-0.062, -0.040)]):
        add_cylinder_between(scene, f"gold_standoff_{idx}", (x, y, 0.023), (x, y, 0.074), 0.004, "standoff_gold", 20)
        add_z_cylinder(scene, f"standoff_screw_{idx}", (x, y, 0.077), 0.003, 0.003, "screw_metal", 16)

    # Plate slots / cutout hints.
    for idx, x in enumerate([-0.040, 0.0, 0.040]):
        add_box(scene, f"upper_plate_slot_{idx}", (x, 0.030, 0.0645), (0.026, 0.006, 0.0018), "slot_black", yaw=0.20)
        add_box(scene, f"upper_plate_slot_mirror_{idx}", (x, -0.030, 0.0645), (0.026, 0.006, 0.0018), "slot_black", yaw=-0.20)


def add_wiring(scene):
    # Top battery leads and a yellow XT60-like connector.
    add_cylinder_between(scene, "red_battery_wire", (-0.057, 0.012, 0.120), (-0.112, 0.042, 0.090), 0.003, "wire_red", 16)
    add_cylinder_between(scene, "black_battery_wire", (-0.057, -0.006, 0.119), (-0.113, 0.025, 0.086), 0.003, "wire_black", 16)
    add_box(scene, "xt60_connector", (-0.123, 0.050, 0.089), (0.022, 0.017, 0.014), "connector_yellow", yaw=0.45)

    # Front camera cable loop.
    add_cylinder_between(scene, "front_camera_cable_a", (0.106, -0.026, 0.042), (0.032, -0.060, 0.035), 0.0024, "wire_black", 12)
    add_cylinder_between(scene, "front_camera_cable_b", (0.032, -0.060, 0.035), (-0.030, -0.054, 0.027), 0.0024, "wire_black", 12)
    add_cylinder_between(scene, "camera_to_computer_ribbon", (0.105, -0.020, 0.047), (0.050, -0.022, 0.076), 0.0016, "wire_blue", 10)

    # ESC signal wires under the top plate.
    colors = ["wire_red", "wire_black", "wire_blue"]
    for idx, mat in enumerate(colors):
        yoff = -0.012 + idx * 0.010
        add_cylinder_between(scene, f"esc_wire_{idx}", (0.064, yoff, 0.030), (0.132, yoff - 0.020, 0.025), 0.0015, mat, 10)

    # Companion computer harness exits toward the rear power stack.
    add_cylinder_between(scene, "computer_power_wire_red", (-0.046, 0.018, 0.078), (-0.082, 0.040, 0.073), 0.0017, "wire_red", 10)
    add_cylinder_between(scene, "computer_power_wire_black", (-0.046, 0.010, 0.075), (-0.085, 0.030, 0.071), 0.0017, "wire_black", 10)


def build_scene():
    scene = Scene()
    scene.material("carbon_black", (0.015, 0.017, 0.019, 1.0), (0.22, 0.22, 0.24, 1.0), 55)
    scene.material("carbon_weave", (0.055, 0.060, 0.065, 1.0), (0.28, 0.28, 0.30, 1.0), 45)
    scene.material("slot_black", (0.002, 0.002, 0.002, 1.0), (0.03, 0.03, 0.03, 1.0), 10)
    scene.material("computer_black", (0.026, 0.028, 0.032, 1.0), (0.18, 0.19, 0.20, 1.0), 38)
    scene.material("computer_pcb", (0.08, 0.32, 0.15, 1.0), (0.18, 0.28, 0.14, 1.0), 24)
    scene.material("heatsink_black", (0.012, 0.012, 0.014, 1.0), (0.10, 0.10, 0.11, 1.0), 50)
    scene.material("port_blue", (0.08, 0.34, 0.78, 1.0), (0.15, 0.24, 0.38, 1.0), 30)
    scene.material("port_metal", (0.42, 0.44, 0.46, 1.0), (0.68, 0.70, 0.72, 1.0), 64)
    scene.material("led_green", (0.10, 0.82, 0.18, 1.0), (0.18, 0.30, 0.18, 1.0), 18)
    scene.material("led_orange", (0.92, 0.42, 0.06, 1.0), (0.28, 0.16, 0.05, 1.0), 18)
    scene.material("duct_smoke", (0.45, 0.70, 0.76, 0.36), (0.45, 0.55, 0.60, 0.36), 40)
    scene.material("duct_edge_smoke", (0.62, 0.82, 0.86, 0.48), (0.50, 0.62, 0.68, 0.48), 50)
    scene.material("prop_smoke", (0.55, 0.66, 0.70, 0.42), (0.38, 0.43, 0.46, 0.42), 32)
    scene.material("motor_black", (0.018, 0.018, 0.020, 1.0), (0.24, 0.24, 0.25, 1.0), 48)
    scene.material("copper", (0.75, 0.38, 0.12, 1.0), (0.55, 0.32, 0.15, 1.0), 42)
    scene.material("standoff_gold", (0.88, 0.62, 0.22, 1.0), (0.66, 0.49, 0.24, 1.0), 58)
    scene.material("screw_metal", (0.48, 0.50, 0.52, 1.0), (0.70, 0.72, 0.74, 1.0), 65)
    scene.material("battery_silver", (0.70, 0.72, 0.72, 1.0), (0.55, 0.56, 0.56, 1.0), 58)
    scene.material("battery_ridge", (0.52, 0.54, 0.54, 1.0), (0.35, 0.36, 0.36, 1.0), 34)
    scene.material("label_green", (0.08, 0.58, 0.26, 1.0), (0.12, 0.18, 0.12, 1.0), 18)
    scene.material("label_white", (0.90, 0.92, 0.86, 1.0), (0.20, 0.20, 0.18, 1.0), 12)
    scene.material("label_black", (0.01, 0.01, 0.01, 1.0), (0.10, 0.10, 0.10, 1.0), 20)
    scene.material("velcro_black", (0.006, 0.006, 0.006, 1.0), (0.04, 0.04, 0.04, 1.0), 8)
    scene.material("rubber_black", (0.010, 0.011, 0.012, 1.0), (0.11, 0.11, 0.12, 1.0), 20)
    scene.material("camera_black", (0.018, 0.020, 0.022, 1.0), (0.16, 0.16, 0.17, 1.0), 32)
    scene.material("dark_grey", (0.08, 0.08, 0.085, 1.0), (0.22, 0.22, 0.23, 1.0), 35)
    scene.material("lens_blue", (0.02, 0.08, 0.22, 0.72), (0.56, 0.68, 0.90, 0.72), 90)
    scene.material("lens_dark", (0.002, 0.004, 0.010, 1.0), (0.20, 0.24, 0.32, 1.0), 70)
    scene.material("lens_highlight", (0.75, 0.88, 1.00, 0.85), (0.90, 0.95, 1.00, 0.85), 110)
    scene.material("wire_red", (0.85, 0.03, 0.02, 1.0), (0.22, 0.04, 0.04, 1.0), 26)
    scene.material("wire_black", (0.003, 0.003, 0.004, 1.0), (0.08, 0.08, 0.08, 1.0), 20)
    scene.material("wire_blue", (0.02, 0.18, 0.76, 1.0), (0.05, 0.08, 0.25, 1.0), 26)
    scene.material("connector_yellow", (0.95, 0.68, 0.05, 1.0), (0.25, 0.18, 0.04, 1.0), 22)

    add_frame(scene)
    add_camera(scene)
    add_onboard_computer(scene)
    add_battery_details(scene)
    add_wiring(scene)
    return scene


def write_dae(scene, path: Path):
    lines = [
        '<?xml version="1.0" encoding="utf-8"?>',
        '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">',
        "  <asset>",
        "    <contributor><authoring_tool>Codex procedural GX35 visual mesh generator</authoring_tool></contributor>",
        '    <unit name="meter" meter="1"/>',
        "    <up_axis>Z_UP</up_axis>",
        "  </asset>",
        "  <library_effects>",
    ]

    for name, mat in scene.materials.items():
        rgba = " ".join(f(v) for v in mat["rgba"])
        specular = " ".join(f(v) for v in mat["specular"])
        alpha = mat["rgba"][3]
        lines.extend(
            [
                f'    <effect id="{escape(name)}-effect">',
                "      <profile_COMMON>",
                '        <technique sid="common">',
                "          <phong>",
                f"            <ambient><color>{rgba}</color></ambient>",
                f"            <diffuse><color>{rgba}</color></diffuse>",
                f"            <specular><color>{specular}</color></specular>",
                f'            <shininess><float>{f(mat["shininess"])}</float></shininess>',
            ]
        )
        if alpha < 0.999:
            lines.extend(
                [
                    f'            <transparent opaque="A_ONE"><color>{rgba}</color></transparent>',
                    f"            <transparency><float>{f(alpha)}</float></transparency>",
                ]
            )
        lines.extend(
            [
                "          </phong>",
                "        </technique>",
                "      </profile_COMMON>",
                "    </effect>",
            ]
        )

    lines.extend(["  </library_effects>", "  <library_materials>"])
    for name in scene.materials:
        lines.append(f'    <material id="{escape(name)}" name="{escape(name)}"><instance_effect url="#{escape(name)}-effect"/></material>')
    lines.extend(["  </library_materials>", "  <library_geometries>"])

    for geom in scene.geometries:
        name = geom["name"]
        verts = geom["vertices"]
        tris = geom["triangles"]
        mat = geom["material"]
        pos = " ".join(" ".join(f(c) for c in v) for v in verts)
        tri_indices = " ".join(str(i) for tri in tris for i in tri)
        lines.extend(
            [
                f'    <geometry id="{escape(name)}-geom" name="{escape(name)}">',
                "      <mesh>",
                f'        <source id="{escape(name)}-positions">',
                f'          <float_array id="{escape(name)}-positions-array" count="{len(verts) * 3}">{pos}</float_array>',
                "          <technique_common>",
                f'            <accessor source="#{escape(name)}-positions-array" count="{len(verts)}" stride="3">',
                '              <param name="X" type="float"/>',
                '              <param name="Y" type="float"/>',
                '              <param name="Z" type="float"/>',
                "            </accessor>",
                "          </technique_common>",
                "        </source>",
                f'        <vertices id="{escape(name)}-vertices"><input semantic="POSITION" source="#{escape(name)}-positions"/></vertices>',
                f'        <triangles material="{escape(mat)}" count="{len(tris)}">',
                f'          <input semantic="VERTEX" source="#{escape(name)}-vertices" offset="0"/>',
                f"          <p>{tri_indices}</p>",
                "        </triangles>",
                "      </mesh>",
                "    </geometry>",
            ]
        )

    lines.extend(
        [
            "  </library_geometries>",
            "  <library_visual_scenes>",
            '    <visual_scene id="Scene" name="Scene">',
            '      <node id="gx35_vision_cinewhoop" name="gx35_vision_cinewhoop">',
        ]
    )
    for geom in scene.geometries:
        name = geom["name"]
        mat = geom["material"]
        lines.extend(
            [
                f'        <node id="{escape(name)}" name="{escape(name)}">',
                f'          <instance_geometry url="#{escape(name)}-geom">',
                "            <bind_material>",
                "              <technique_common>",
                f'                <instance_material symbol="{escape(mat)}" target="#{escape(mat)}"/>',
                "              </technique_common>",
                "            </bind_material>",
                "          </instance_geometry>",
                "        </node>",
            ]
        )
    lines.extend(
        [
            "      </node>",
            "    </visual_scene>",
            "  </library_visual_scenes>",
            '  <scene><instance_visual_scene url="#Scene"/></scene>',
            "</COLLADA>",
        ]
    )

    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    write_dae(build_scene(), OUT)
    print(f"Wrote {OUT}")


if __name__ == "__main__":
    main()
