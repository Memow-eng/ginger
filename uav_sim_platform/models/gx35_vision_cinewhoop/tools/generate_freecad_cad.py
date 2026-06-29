#!/usr/bin/env python3
"""Build a parametric GX35 cinewhoop CAD model in FreeCAD.

Run with FreeCADCmd, not normal Python:

    FreeCADCmd uav_sim_platform/models/gx35_vision_cinewhoop/tools/generate_freecad_cad.py

Outputs are written to ../cad/:
    gx35_vision_cinewhoop.FCStd
    gx35_vision_cinewhoop.step
    gx35_vision_cinewhoop.stl
    gx35_vision_cinewhoop.obj
"""

from __future__ import annotations

import math
from pathlib import Path

import FreeCAD as App
import Part


ROOT = Path(__file__).resolve().parents[1]
CAD_DIR = ROOT / "cad"
CAD_DIR.mkdir(parents=True, exist_ok=True)


def mm(v: float) -> float:
    return v


def color(obj, rgb):
    try:
        obj.ViewObject.ShapeColor = rgb
    except Exception:
        pass


def add_part(doc, name, shape, rgb=(0.2, 0.2, 0.2)):
    obj = doc.addObject("Part::Feature", name)
    obj.Shape = shape
    color(obj, rgb)
    return obj


def fillet(shape, radius: float):
    try:
        return shape.makeFillet(radius, shape.Edges)
    except Exception:
        return shape


def box_shape(center, size, radius=0.0):
    x, y, z = center
    sx, sy, sz = size
    shape = Part.makeBox(sx, sy, sz, App.Vector(x - sx / 2, y - sy / 2, z - sz / 2))
    if radius > 0:
        shape = fillet(shape, radius)
    return shape


def cylinder_shape(center, radius, height, axis=App.Vector(0, 0, 1)):
    x, y, z = center
    base = App.Vector(x, y, z) - axis.normalize().multiply(height / 2.0)
    return Part.makeCylinder(radius, height, base, axis)


def ring_shape(center, outer_radius, inner_radius, height):
    outer = cylinder_shape(center, outer_radius, height)
    inner = cylinder_shape(center, inner_radius, height + 0.2)
    return outer.cut(inner)


def plate_shape(points, z, thickness):
    wire = Part.makePolygon([App.Vector(x, y, z - thickness / 2.0) for x, y in points] + [App.Vector(points[0][0], points[0][1], z - thickness / 2.0)])
    face = Part.Face(wire)
    return face.extrude(App.Vector(0, 0, thickness))


def arm_shape(length, width, thickness, center, yaw):
    shape = box_shape((0, 0, 0), (length, width, thickness), radius=0.6)
    shape.Placement.Base = App.Vector(center)
    shape.Placement.Rotation = App.Rotation(App.Vector(0, 0, 1), math.degrees(yaw))
    return shape


def export_files(doc, objects):
    doc.recompute()
    fcstd = CAD_DIR / "gx35_vision_cinewhoop.FCStd"
    step = CAD_DIR / "gx35_vision_cinewhoop.step"
    stl = CAD_DIR / "gx35_vision_cinewhoop.stl"
    obj = CAD_DIR / "gx35_vision_cinewhoop.obj"

    doc.saveAs(str(fcstd))

    import Import
    Import.export(objects, str(step))

    import Mesh
    Mesh.export(objects, str(stl))
    Mesh.export(objects, str(obj))

    print(f"Wrote {fcstd}")
    print(f"Wrote {step}")
    print(f"Wrote {stl}")
    print(f"Wrote {obj}")


def main():
    doc = App.newDocument("gx35_vision_cinewhoop")
    objs = []

    black = (0.02, 0.02, 0.022)
    carbon = (0.035, 0.038, 0.042)
    smoke = (0.52, 0.72, 0.78)
    metal = (0.58, 0.58, 0.56)
    gold = (0.90, 0.62, 0.22)
    pcb = (0.05, 0.35, 0.15)
    blue = (0.02, 0.08, 0.25)
    green = (0.04, 0.72, 0.28)
    yellow = (0.95, 0.65, 0.05)

    lower_plate = [
        (82, -26), (64, -45), (-60, -45), (-85, -24),
        (-85, 24), (-60, 45), (64, 45), (82, 26),
    ]
    upper_plate = [
        (76, -31), (54, -46), (-54, -46), (-76, -31),
        (-76, 31), (-54, 46), (54, 46), (76, 31),
    ]

    objs.append(add_part(doc, "lower_carbon_plate", plate_shape(lower_plate, 20, 3.0), carbon))
    objs.append(add_part(doc, "upper_carbon_plate", plate_shape(upper_plate, 61, 3.0), carbon))
    objs.append(add_part(doc, "upper_carbon_weave_inset", plate_shape([(x * 0.82, y * 0.78) for x, y in upper_plate], 64, 0.8), (0.07, 0.075, 0.08)))

    motor_centers = [(87, 87, 0), (87, -87, 0), (-87, 87, 0), (-87, -87, 0)]
    for idx, (x, y, z) in enumerate(motor_centers):
        objs.append(add_part(doc, f"duct_guard_{idx}", ring_shape((x, y, z), 76, 63, 24), smoke))
        objs.append(add_part(doc, f"duct_top_lip_{idx}", ring_shape((x, y, z + 15), 74, 66, 6), smoke))
        objs.append(add_part(doc, f"motor_bell_{idx}", fillet(cylinder_shape((x, y, 14), 15, 14), 0.6), black))
        objs.append(add_part(doc, f"motor_stator_copper_{idx}", cylinder_shape((x, y, 5), 17, 6), (0.76, 0.34, 0.11)))
        objs.append(add_part(doc, f"prop_hub_{idx}", cylinder_shape((x, y, 25), 6, 8), metal))

        for rib_idx, angle in enumerate([0, math.pi / 2, math.pi, 3 * math.pi / 2]):
            cx, cy = x + math.cos(angle) * 35, y + math.sin(angle) * 35
            objs.append(add_part(doc, f"duct_spoke_{idx}_{rib_idx}", arm_shape(55, 6, 8, (cx, cy, 3), angle), smoke))
            sx, sy = x + math.cos(angle + 0.45) * 70, y + math.sin(angle + 0.45) * 70
            objs.append(add_part(doc, f"duct_screw_{idx}_{rib_idx}", cylinder_shape((sx, sy, 19), 2.0, 3), metal))

        yaw = math.atan2(y, x)
        length = math.sqrt(x * x + y * y) * 1.45
        objs.append(add_part(doc, f"carbon_arm_{idx}", arm_shape(length, 18, 5, (x * 0.45, y * 0.45, 32), yaw), carbon))

    for idx, (x, y) in enumerate([(62, 40), (62, -40), (-62, 40), (-62, -40)]):
        objs.append(add_part(doc, f"gold_standoff_{idx}", cylinder_shape((x, y, 48), 4, 51), gold))
        objs.append(add_part(doc, f"standoff_top_screw_{idx}", cylinder_shape((x, y, 77), 3, 3), metal))

    # Companion computer stack between top plate and battery.
    objs.append(add_part(doc, "companion_computer_case", box_shape((2, 0, 76), (94, 56, 20), 2.5), black))
    objs.append(add_part(doc, "companion_computer_pcb", box_shape((2, 0, 64), (98, 58, 3), 1.2), pcb))
    objs.append(add_part(doc, "companion_computer_top_cover", box_shape((2, 0, 88), (90, 52, 3), 1.5), (0.08, 0.08, 0.085)))
    for idx, y in enumerate([-20, -13, -6, 1, 8, 15, 22]):
        objs.append(add_part(doc, f"computer_heatsink_fin_{idx}", box_shape((2, y, 92), (82, 2.5, 12), 0.25), black))
    for idx, x in enumerate([-30, -18, -6, 6, 18, 30]):
        objs.append(add_part(doc, f"computer_side_vent_{idx}", box_shape((x, 29.2, 78), (8, 1.8, 8), 0.2), (0, 0, 0)))
    objs.append(add_part(doc, "computer_usb_blue", box_shape((50.5, -14, 76), (2, 14, 8), 0.4), (0.08, 0.34, 0.78)))
    objs.append(add_part(doc, "computer_ethernet_shell", box_shape((50.8, 21, 76), (2, 17, 12), 0.4), metal))

    # Top-mounted battery.
    objs.append(add_part(doc, "top_battery_pack", box_shape((0, 0, 110), (118, 44, 34), 4.0), metal))
    objs.append(add_part(doc, "battery_front_cap", box_shape((61, 0, 110), (8, 46, 36), 2.0), black))
    objs.append(add_part(doc, "battery_rear_cap", box_shape((-61, 0, 110), (8, 46, 36), 2.0), black))
    objs.append(add_part(doc, "battery_green_label", box_shape((6, 0, 128), (84, 35, 1.2), 0.3), green))
    for idx, y in enumerate([-14, 0, 14]):
        objs.append(add_part(doc, f"battery_cell_ridge_{idx}", box_shape((0, y, 110), (110, 1.5, 36), 0.2), (0.45, 0.46, 0.46)))
    objs.append(add_part(doc, "front_velcro_strap", box_shape((32, 0, 131), (14, 64, 6), 1.0), black))
    objs.append(add_part(doc, "rear_velcro_strap", box_shape((-36, 0, 131), (14, 64, 6), 1.0), black))

    # Front pure-vision camera and bracket.
    objs.append(add_part(doc, "front_camera_body", box_shape((119, 0, 41), (26, 42, 30), 2.0), black))
    objs.append(add_part(doc, "front_camera_face", box_shape((134, 0, 41), (4, 38, 26), 1.0), (0.08, 0.08, 0.085)))
    objs.append(add_part(doc, "front_camera_lens_ring", cylinder_shape((139, 0, 41), 12.5, 6, App.Vector(1, 0, 0)), black))
    objs.append(add_part(doc, "front_camera_glass", cylinder_shape((143, 0, 41), 8.5, 3, App.Vector(1, 0, 0)), blue))
    objs.append(add_part(doc, "camera_left_side_plate", box_shape((115, 27, 41), (35, 4, 34), 0.8), carbon))
    objs.append(add_part(doc, "camera_right_side_plate", box_shape((115, -27, 41), (35, 4, 34), 0.8), carbon))

    # Power connector and a few simplified cable runs.
    objs.append(add_part(doc, "xt60_connector", box_shape((-123, 50, 89), (22, 17, 14), 1.5), yellow))
    objs.append(add_part(doc, "red_power_wire", cylinder_shape((-86, 27, 105), 2.2, 70, App.Vector(-0.8, 0.45, -0.42)), (0.85, 0.03, 0.02)))
    objs.append(add_part(doc, "black_power_wire", cylinder_shape((-86, 12, 102), 2.2, 64, App.Vector(-0.82, 0.42, -0.38)), black))

    export_files(doc, objs)


if __name__ == "__main__":
    main()
