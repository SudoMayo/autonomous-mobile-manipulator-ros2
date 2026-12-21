#!/usr/bin/env python3
"""Generate exact 2D occupancy grid (.pgm + .yaml) matching indoor_lab.sdf."""
import os
import numpy as np

RES = 0.05
ORIGIN_X, ORIGIN_Y = -3.0, -5.0
W, H = 240, 200  # X in [-3.0, 9.0], Y in [-5.0, 5.0]

# Default unknown (205)
grid = np.full((H, W), 205, dtype=np.uint8)

# Obstacle boxes: (cx, cy, sx, sy) from indoor_lab.sdf
OBSTACLES = [
    (3.0,  4.0, 10.15, 0.15),  # north_wall
    (3.0, -4.0, 10.15, 0.15),  # south_wall
    (-2.0, 0.0,  0.15, 8.15),  # west_wall
    (8.0,  0.0,  0.15, 8.15),  # east_wall
    (1.5,  0.0,  0.35, 1.50),  # center_divider
    (5.4,  0.3,  0.70, 1.20),  # east_crate
    (3.40,  1.80, 0.60, 0.80), # pickup_table
    (3.40, -1.80, 0.60, 0.80), # dropoff_table
]

for row in range(H):
    y = ORIGIN_Y + (H - 1 - row + 0.5) * RES
    for col in range(W):
        x = ORIGIN_X + (col + 0.5) * RES
        if -1.925 <= x <= 7.925 and -3.925 <= y <= 3.925:
            grid[row, col] = 254  # free space
        for cx, cy, sx, sy in OBSTACLES:
            if abs(x - cx) <= sx / 2.0 + 0.02 and abs(y - cy) <= sy / 2.0 + 0.02:
                grid[row, col] = 0  # occupied
                break

maps_dir = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "maps"))
os.makedirs(maps_dir, exist_ok=True)
pgm_path = os.path.join(maps_dir, "indoor_lab_map.pgm")
yaml_path = os.path.join(maps_dir, "indoor_lab_map.yaml")

with open(pgm_path, "wb") as f:
    f.write(f"P5\n{W} {H}\n255\n".encode("ascii"))
    f.write(grid.tobytes())

with open(yaml_path, "w") as f:
    f.write(
        "image: indoor_lab_map.pgm\n"
        "mode: trinary\n"
        f"resolution: {RES}\n"
        f"origin: [{ORIGIN_X}, {ORIGIN_Y}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.25\n"
    )

print("Saved map:", pgm_path, "and", yaml_path)
