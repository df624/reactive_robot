#!/usr/bin/env python3
"""Generate src/reactive_robot/models/number_five/model.sdf."""

import math
import os

WALL_HEIGHT = 1.0

# Simpler previous version: only top, left stroke, and bowl.
STRAIGHT_SEGMENTS = {
    "top": (0.5327, 2.2260, 2.60, 0.525, 0.0),
    "left": (-0.7866, 1.1564, 0.36, 2.64, -0.15),
}

BOWL_CX = 0.30
BOWL_CY = -0.95
BOWL_RADIUS = 1.50
BOWL_THICK = 0.30
BOWL_N = 72
BOWL_ALPHA_START = math.radians(205.0)
BOWL_ALPHA_END = math.radians(505.0)

MATERIAL_XML = """\
        <material>
          <ambient>0.05 0.05 0.05 1</ambient>
          <diffuse>0.05 0.05 0.05 1</diffuse>
          <specular>0.1 0.1 0.1 1</specular>
        </material>"""


def box_xml(name, cx, cy, sx, sy, yaw):
    cz = WALL_HEIGHT / 2.0
    return (
        f'      <collision name="collision_{name}">\n'
        f'        <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 {yaw:.4f}</pose>\n'
        f'        <geometry>\n'
        f'          <box><size>{sx:.4f} {sy:.4f} {WALL_HEIGHT:.4f}</size></box>\n'
        f'        </geometry>\n'
        f'      </collision>\n'
        f'      <visual name="visual_{name}">\n'
        f'        <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 {yaw:.4f}</pose>\n'
        f'        <geometry>\n'
        f'          <box><size>{sx:.4f} {sy:.4f} {WALL_HEIGHT:.4f}</size></box>\n'
        f'        </geometry>\n'
        f'{MATERIAL_XML}\n'
        f'      </visual>'
    )


def bowl_xml():
    total_arc = BOWL_ALPHA_END - BOWL_ALPHA_START
    angle_step = total_arc / BOWL_N
    tangential = BOWL_RADIUS * abs(angle_step) * 1.05
    radial = BOWL_THICK

    segments = []
    for i in range(BOWL_N):
        alpha = BOWL_ALPHA_START + angle_step * (i + 0.5)
        cx = BOWL_CX + BOWL_RADIUS * math.cos(alpha)
        cy = BOWL_CY + BOWL_RADIUS * math.sin(alpha)
        yaw = alpha + math.pi / 2.0
        segments.append(box_xml(f"bowl_{i}", cx, cy, tangential, radial, yaw))
    return segments


def generate_sdf():
    parts = []
    for name, values in STRAIGHT_SEGMENTS.items():
        parts.append(box_xml(name, *values))
    parts.extend(bowl_xml())

    inner = "\n\n".join(parts)
    return (
        '<?xml version="1.0"?>\n'
        '<sdf version="1.8">\n'
        '  <model name="number_five">\n'
        '    <static>true</static>\n'
        '    <link name="body">\n\n'
        + inner +
        '\n\n    </link>\n'
        '  </model>\n'
        '</sdf>\n'
    )


if __name__ == "__main__":
    script_dir = os.path.dirname(os.path.abspath(__file__))
    out_path = os.path.normpath(
        os.path.join(script_dir, "..", "models", "number_five", "model.sdf")
    )

    with open(out_path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(generate_sdf())

    inner_r = BOWL_RADIUS - BOWL_THICK / 2.0
    print(f"Written : {out_path}")
    print("--- Bowl info ---")
    print(f"  Centre                 : x = {BOWL_CX:.4f} m, y = {BOWL_CY:.4f} m")
    print(f"  Wall centre-line radius: {BOWL_RADIUS:.4f} m")
    print(f"  Inner navigable radius : {inner_r:.4f} m")
