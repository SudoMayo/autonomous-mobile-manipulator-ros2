#!/usr/bin/env python3
"""Detach Gazebo DetachableJoint startup weld and place target_cube on Pick-Up table."""
import subprocess
import time


def main():
    time.sleep(3.5)
    for _ in range(3):
        subprocess.run(
            ["gz", "topic", "-t", "/gripper/detach", "-m", "gz.msgs.Empty", "-p", ""],
            check=False,
        )
        time.sleep(0.25)
    subprocess.run(
        [
            "gz", "service", "-s", "/world/indoor_lab/set_pose",
            "--reqtype", "gz.msgs.Pose",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000",
            "--req",
            'name: "target_cube", position: {x: 3.18, y: 1.80, z: 0.430}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}',
        ],
        check=False,
    )
    print("[startup_detach] Detached startup joint and seated target_cube on pickup_table.")


if __name__ == "__main__":
    main()
