#!/usr/bin/env python3
"""Parametric CAD binary STL generator for custom AMM chassis & mountings."""
import math
import os
import struct
import numpy as np


def write_binary_stl(filepath, triangles):
    with open(filepath, "wb") as f:
        header = b"Custom AMM CAD Mesh - STET302 IoT & Robotics".ljust(80, b"\x00")
        f.write(header[:80])
        f.write(struct.pack("<I", len(triangles)))
        for v0, v1, v2 in triangles:
            n = np.cross(v1 - v0, v2 - v0)
            norm = np.linalg.norm(n)
            n = n / norm if norm > 1e-12 else np.array([0.0, 0.0, 1.0])
            f.write(struct.pack("<3f", float(n[0]), float(n[1]), float(n[2])))
            f.write(struct.pack("<3f", float(v0[0]), float(v0[1]), float(v0[2])))
            f.write(struct.pack("<3f", float(v1[0]), float(v1[1]), float(v1[2])))
            f.write(struct.pack("<3f", float(v2[0]), float(v2[1]), float(v2[2])))
            f.write(struct.pack("<H", 0))


def add_extruded_polygon(tris, pts_xy, z_min, z_max):
    n = len(pts_xy)
    cx = sum(p[0] for p in pts_xy) / n
    cy = sum(p[1] for p in pts_xy) / n
    c_bot = np.array([cx, cy, z_min])
    c_top = np.array([cx, cy, z_max])
    for i in range(n):
        x0, y0 = pts_xy[i]
        x1, y1 = pts_xy[(i + 1) % n]
        a = np.array([x0, y0, z_min])
        b = np.array([x1, y1, z_min])
        c = np.array([x1, y1, z_max])
        d = np.array([x0, y0, z_max])
        tris.append((a, b, c))
        tris.append((a, c, d))
        tris.append((c_bot, b, a))
        tris.append((c_top, d, c))


def chamfer_rect(hx, hy, ch):
    return [
        (hx - ch, -hy), (hx, -hy + ch),
        (hx, hy - ch), (hx - ch, hy),
        (-hx + ch, hy), (-hx, hy - ch),
        (-hx, -hy + ch), (-hx + ch, -hy),
    ]


def add_box(tris, cx, cy, cz, sx, sy, sz):
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0
    pts = [(cx - hx, cy - hy), (cx + hx, cy - hy),
           (cx + hx, cy + hy), (cx - hx, cy + hy)]
    add_extruded_polygon(tris, pts, cz - hz, cz + hz)


def add_frustum(tris, cx, cy, z_min, z_max, r_bot, r_top, segs=36):
    c_bot = np.array([cx, cy, z_min])
    c_top = np.array([cx, cy, z_max])
    for i in range(segs):
        a0 = 2.0 * math.pi * i / segs
        a1 = 2.0 * math.pi * (i + 1) / segs
        b0 = np.array([cx + r_bot * math.cos(a0), cy + r_bot * math.sin(a0), z_min])
        b1 = np.array([cx + r_bot * math.cos(a1), cy + r_bot * math.sin(a1), z_min])
        t0 = np.array([cx + r_top * math.cos(a0), cy + r_top * math.sin(a0), z_max])
        t1 = np.array([cx + r_top * math.cos(a1), cy + r_top * math.sin(a1), z_max])
        tris.append((b0, b1, t1))
        tris.append((b0, t1, t0))
        tris.append((c_bot, b1, b0))
        tris.append((c_top, t0, t1))


def build_chassis(out_dir):
    tris = []
    add_extruded_polygon(tris, chamfer_rect(0.31, 0.19, 0.045), -0.04, 0.15)
    add_extruded_polygon(tris, chamfer_rect(0.28, 0.165, 0.035), 0.15, 0.18)
    add_box(tris, 0.315, 0.0, 0.015, 0.02, 0.28, 0.05)
    add_box(tris, -0.315, 0.0, 0.015, 0.02, 0.28, 0.05)
    add_box(tris, 0.0, 0.192, 0.02, 0.20, 0.014, 0.07)
    add_box(tris, 0.0, -0.192, 0.02, 0.20, 0.014, 0.07)
    write_binary_stl(os.path.join(out_dir, "custom_chassis.stl"), tris)


def build_arm_mount_base(out_dir):
    tris = []
    add_frustum(tris, 0.0, 0.0, 0.0, 0.015, 0.115, 0.115, segs=8)
    add_frustum(tris, 0.0, 0.0, 0.015, 0.030, 0.085, 0.082, segs=36)
    write_binary_stl(os.path.join(out_dir, "arm_mount_base.stl"), tris)


def build_arm_pedestal(out_dir):
    tris = []
    add_frustum(tris, 0.0, 0.0, 0.0, 0.08, 0.078, 0.070, segs=36)
    add_frustum(tris, 0.0, 0.0, 0.08, 0.30, 0.052, 0.044, segs=32)
    add_box(tris, 0.0, 0.0, 0.305, 0.075, 0.105, 0.03)
    add_box(tris, 0.0, 0.042, 0.345, 0.072, 0.020, 0.075)
    add_box(tris, 0.0, -0.042, 0.345, 0.072, 0.020, 0.075)
    write_binary_stl(os.path.join(out_dir, "arm_pedestal.stl"), tris)


def build_lidar_mount(out_dir):
    tris = []
    add_frustum(tris, 0.0, 0.0, 0.0, 0.008, 0.050, 0.048, segs=24)
    add_frustum(tris, 0.0, 0.0, 0.008, 0.045, 0.028, 0.024, segs=24)
    add_frustum(tris, 0.0, 0.0, 0.045, 0.050, 0.044, 0.044, segs=24)
    write_binary_stl(os.path.join(out_dir, "lidar_mount.stl"), tris)


if __name__ == "__main__":
    script_dir = os.path.dirname(os.path.abspath(__file__))
    mesh_dir = os.path.normpath(os.path.join(script_dir, "..", "meshes"))
    os.makedirs(mesh_dir, exist_ok=True)
    build_chassis(mesh_dir)
    build_arm_mount_base(mesh_dir)
    build_arm_pedestal(mesh_dir)
    build_lidar_mount(mesh_dir)
    print("Generated custom CAD meshes in:", mesh_dir)
    for fname in sorted(os.listdir(mesh_dir)):
        fpath = os.path.join(mesh_dir, fname)
        print(f"  - {fname} ({os.path.getsize(fpath)} bytes)")
