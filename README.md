# Autonomous Mobile Manipulator (ROS 2 Jazzy + Gazebo Harmonic)

An autonomous mobile manipulator simulated in **Gazebo Harmonic** and **ROS 2 Jazzy**. The robot navigates a cluttered indoor lab arena, detects a red target cube with a chassis-mounted RGB-D camera, picks it up with a 4-DOF revolute arm and 2-finger parallel gripper, transports it to a drop-off table, aligns with 2D LiDAR to place it onto a green target mat, and returns home.

## Demo Video and Project Report

https://github.com/user-attachments/assets/2dc71f89-0994-41b3-a905-c52eafc25c26

- **Final Project Report (PDF):** [docs/AMM_Project_Report.pdf](docs/AMM_Project_Report.pdf)
- **Downloadable Video File:** [media/demo.mp4](media/demo.mp4)

## Project Objectives

1. **Autonomous Navigation:** Move through an indoor obstacle arena (`room_walls`, `center_divider`, `east_crate`) using Nav2, AMCL, and EKF sensor fusion.
2. **Object Detection and Approach:** Locate `target_cube` on `pickup_table` via RGB-D HSV segmentation and depth back-projection, then visually servo the base into grasping range.
3. **Autonomous Grasping:** Compute analytical top-down inverse kinematics for the 4-DOF arm and execute collision-checked pick trajectories through MoveIt 2.
4. **Object Transport:** Tuck the arm into a compact `carry_arm` posture and navigate safely to the drop-off station.
5. **Placement and Return Home:** Align to the physical front edge of `dropoff_table` with 2D LiDAR, release the cube gently onto `dropoff_mat`, retract vertically, and return to `(0.00, 0.00)`.

## Team and Module Ownership

| Member | Roll Number | GitHub | Role | Assigned Paths |
|---|---|---|---|---|
| Anshul Yadav | `2024SEPVUGP0040` | [@SudoMayo](https://github.com/SudoMayo) | Project Lead, Manipulation and Autonomous Mission | `src/amm_moveit_config/`, `src/amm_mission/`, `media/`, `README.md` |
| Asmi Batto | `2024SEPVUGP0015` | [@asmib170](https://github.com/asmib170) | Robot Modeling and Mechanical Design | `src/amm_description/` |
| Shreya Kirdat | `2024SEPVUGP0095` | [@Shreya91362](https://github.com/Shreya91362) | Simulation and Control Bringup | `src/amm_bringup/` |
| Laxmi Parab | `2024SEPVUGP0028` | [@laxmiparab19-hub](https://github.com/laxmiparab19-hub) | Navigation and Localization | `src/amm_navigation/` |
| Mileesha Vannan | `2024SEPVUGP0019` | [@mileesha-vannan](https://github.com/mileesha-vannan) | Perception and System Verification | `src/amm_perception/`, `docs/` |

## Robot and Simulation Specifications

| Component | Details |
|---|---|
| Middleware and Simulator | ROS 2 Jazzy, Gazebo Harmonic (`gz sim`), `ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control` |
| Mobile Base | 4-wheel differential drive (`diff_drive_controller`), `base_footprint -> base_link` |
| Custom Mechanical Parts | Custom-generated STL meshes (`custom_chassis.stl`, `arm_pedestal.stl`, `arm_mount_base.stl`, `lidar_mount.stl`) via `generate_custom_meshes.py` |
| Robotic Arm | 4 revolute joints (`arm_base_joint`, `arm_shoulder_joint`, `arm_elbow_joint`, `arm_wrist_joint`) on a vertical pedestal |
| End Effector | 2-finger parallel gripper (`left_finger_joint`, `right_finger_joint`, `gripper_tcp`) |
| Sensors | Top-mounted 2D LiDAR (`/scan`), chassis RGB-D camera, onboard IMU |
| Navigation Stack | Nav2 (AMCL, NavfnPlanner, global and local costmaps) with `robot_localization` EKF |
| Manipulation Stack | MoveIt 2 (`move_group`) with analytical top-down IK (`shoulder_x = 0.02 m`, `shoulder_z = 0.56 m`, `l1 = 0.34 m`, `l2 = 0.28 m`, `l3 = 0.115 m`) |
| Arena (`indoor_lab.sdf`) | `home_pad (0.00, 0.00)`, `center_divider`, `east_crate`, `pickup_table (3.40, 1.80)`, `dropoff_table (3.40, -1.80)` with green `dropoff_mat (0.52 x 0.68 m)` |

## Autonomous Mission Pipeline

`src/amm_mission/scripts/autonomous_mission.py` coordinates all subsystems sequentially:

| Stage | Action | Key Mechanism / Target |
|---|---|---|
| Stage 0 | Reset and Home | Detach stale grasp, reset `target_cube` to `(3.18, 1.80, 0.432)`, home arm, open gripper |
| Stage 1 | Navigate to Pick-Up | Nav2 goal `Pick-Up Station (2.22, 1.80)` |
| Stage 2 | Detect and Align | RGB-D `/target_object_pose` visual servoing to `x = 0.50 m` (lateral error under `0.025 m`, 8-sample median) |
| Stage 3 | Pick and Lift | Top-down IK pre-grasp, grasp, close fingers with attach trigger, vertical lift (up to 2 attempts), `carry_arm`, reverse |
| Stage 4 | Transport | Nav2 goal `Drop-Off Station (2.22, -1.80)` |
| Stage 5 | Align and Place | 2D LiDAR `/scan` in `base_link` (`0.25 < px < 1.60`, `|py| < 0.65`) to `front_x = 0.40 m`, 5-scan median, place at `x_place = clamp(front_x + 0.17, 0.48, 0.585)`, `z = 0.345 m`, detach, open fingers, vertical retract, reverse `3.2 s` |
| Stage 6 | Return Home | Nav2 goal `Home Zone (0.00, 0.00)` |

## Analytical Top-Down Inverse Kinematics

A 4-DOF serial arm cannot satisfy arbitrary 6-DOF poses, so `compute_top_down_ik` computes exact joint targets in `base_link` and sends them as MoveIt 2 `JointConstraint` goals:

- `q1 = atan2(dy, dx)` aligns the arm plane toward the target.
- `r = hypot(dx, dy)` and `h = (z_tcp + l3) - shoulder_z` (clamped inside `l1 + l2 - 0.015`).
- `q3 = acos(clamp((r^2 + h^2 - l1^2 - l2^2) / (2 * l1 * l2), -0.98, 0.98))` solves the elbow via the law of cosines.
- `q2 = atan2(r, h) - atan2(l2 * sin(q3), l1 + l2 * cos(q3))` sets the shoulder pitch.
- `q4 = pi - q2 - q3` keeps the gripper vertical (top-down) during grasping and placement.

## Repository Structure

```text
autonomous-mobile-manipulator-ros2/
├── src/
│   ├── amm_description/       # URDF/Xacro model, custom STL meshes, arm, gripper, sensors
│   ├── amm_bringup/           # Gazebo Harmonic world, ros_gz_bridge, ros2_control, EKF, cmd_vel_relay
│   ├── amm_navigation/        # Nav2 params, SLAM params, occupancy map, RViz config
│   ├── amm_perception/        # RGB-D object_detector.py node and TF2 3D pose estimation
│   ├── amm_moveit_config/     # MoveIt 2 SRDF, kinematics, joint limits, controller configs
│   └── amm_mission/           # full_system.launch.py and autonomous_mission.py controller
├── docs/
│   ├── AMM_Project_Report.pdf # Final project report
│   ├── architecture.md        # System architecture, frames, and control flow
│   ├── testing_and_results.md # Verification summary and engineering fixes
│   └── diagrams/              # TF tree PDF/PNG/Graphviz and active ROS 2 snapshots
├── media/
│   └── demo.mp4               # Full autonomous mission recording
├── .gitignore
└── README.md
```

## Prerequisites

- Ubuntu 24.04 (or a `ros-jazzy` Distrobox container on Fedora or other Linux)
- ROS 2 Jazzy Desktop with `ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`, `ros2_control`, `ros2_controllers`
- Nav2 (`navigation2`, `nav2_bringup`), `robot_localization`, MoveIt 2 (`moveit`)
- Gazebo Harmonic (`gz sim`), Python 3 (`numpy`, OpenCV / `cv_bridge`)

## Build Instructions

Clone directly into `~/amm_ws` and build with `colcon`:

```bash
git clone https://github.com/SudoMayo/autonomous-mobile-manipulator-ros2.git ~/amm_ws
cd ~/amm_ws
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source ~/amm_ws/install/setup.bash
```

Fast rebuild for a single package (example: `amm_mission`):

```bash
cd ~/amm_ws
colcon build --symlink-install --packages-select amm_mission --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source ~/amm_ws/install/setup.bash
```

## How to Run

### Tab 1: Launch Simulation, Nav2, MoveIt 2, and Perception

```bash
source ~/amm_ws/install/setup.bash
ros2 launch amm_mission full_system.launch.py
```

Wait roughly 15 to 20 seconds until one Gazebo Sim window and one RViz2 window open and Nav2 logs `Managed nodes are active`. Keep Tab 1 running.

### Tab 2: Run the Autonomous Mission

```bash
source ~/amm_ws/install/setup.bash
ros2 run amm_mission autonomous_mission.py
```

Expected completion log in Tab 2:

```text
[INFO] [autonomous_mission]: Waiting for Nav2 and MoveIt 2 action servers...
[INFO] [autonomous_mission]: Action servers ready.
[INFO] [autonomous_mission]: [NAV2] -> Pick-Up Station (2.22, 1.80) [attempt 1]
[INFO] [autonomous_mission]: [NAV2] -> Drop-Off Station (2.22, -1.80) [attempt 1]
[INFO] [autonomous_mission]: [DROP-OFF] LiDAR start: front_x=...m, center_y=...m -> target front_x=0.40m
[INFO] [autonomous_mission]: [DROP-OFF] LiDAR final (5-scan median): front_x=0.40...m, center_y=...m -> arm target=(0.57..., ...)
[INFO] [autonomous_mission]: [PLACE] Moving arm to (0.57..., ..., 0.345)
[INFO] [autonomous_mission]: [NAV2] -> Home Zone (0.00, 0.00) [attempt 1]
[INFO] [autonomous_mission]: MISSION SUCCEEDED: ALL 5 OBJECTIVES DONE!
```

## Diagnostics and Verification Artifacts

Run these in Tab 2 while Tab 1 is active:

```bash
timeout 5 ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_tools view_frames
ros2 node list
ros2 topic list
ros2 control list_controllers
ros2 run rqt_graph rqt_graph
```

Saved documentation and runtime snapshots:

- [docs/AMM_Project_Report.pdf](docs/AMM_Project_Report.pdf)
- [docs/architecture.md](docs/architecture.md)
- [docs/testing_and_results.md](docs/testing_and_results.md)
- [docs/diagrams/tf_tree.pdf](docs/diagrams/tf_tree.pdf)
- [docs/diagrams/active_nodes.txt](docs/diagrams/active_nodes.txt)
- [docs/diagrams/active_topics.txt](docs/diagrams/active_topics.txt)
- [docs/diagrams/active_controllers.txt](docs/diagrams/active_controllers.txt)

### Transform Tree Preview

![TF Tree](docs/diagrams/tf_tree.png)

## Key Engineering Notes and Troubleshooting

- **Simulation clock jump (`Detected jump back in time`) or duplicate Gazebo windows:** Clear stale background processes before relaunching Tab 1:

```bash
pkill -9 -f "gz sim|gzserver|gzclient|ruby.*gz|rviz2|move_group|controller_server|planner_server|bt_navigator|amcl|ekf_node|robot_state_publisher|parameter_bridge|cmd_vel_relay|object_detector" 2>/dev/null || true
sleep 2
```

- **Drop-off alignment vs. AMCL drift:** Map-frame drop-off coordinates stopped short when global localization drifted by 20 to 25 cm. Switching Stage 5 to live 2D LiDAR servoing in `base_link` locked onto the physical front edge of `dropoff_table` at `0.40 m` across back-to-back runs.
- **Release height calibration (`base_footprint` vs. `base_link`):** Because `base_link` sits above the floor by `wheel_radius`, releasing at `z = 0.345 m` in `base_link` over the enlarged green mat (`0.52 x 0.68 m`) avoids dropping too high and bouncing the cube off the table edge.
