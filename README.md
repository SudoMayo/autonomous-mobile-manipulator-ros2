# Autonomous Mobile Manipulator (ROS 2 Jazzy + Gazebo Harmonic)

An autonomous mobile manipulator simulated in **Gazebo Harmonic** and **ROS 2 Jazzy**. The robot navigates an indoor lab arena, detects a red target cube with an RGB-D camera, picks it up using a 4-DOF arm and 2-finger parallel gripper, transports it to a drop-off table, places it onto a green target mat using 2D LiDAR alignment, and returns home.

## Demo Video

- Full autonomous run: [media/demo.mp4](media/demo.mp4)

## Key Capabilities

1. **Autonomous Indoor Navigation (Nav2 + EKF + AMCL):** Routes around static obstacles (`center_divider`, `east_crate`, walls) using fused wheel odometry and IMU data alongside 2D LiDAR localization.
2. **RGB-D Object Detection & Visual Servoing:** Detects `target_cube` via HSV segmentation and depth back-projection, publishes its 3D pose on `/target_object_pose` through `tf2`, and aligns the base to `x = 0.50 m` before grasping.
3. **Top-Down Analytical IK & MoveIt 2 Manipulation:** Computes exact 4-DOF top-down joint angles (`compute_top_down_ik`) and executes collision-checked trajectories through MoveIt 2 `move_group` with a 2-finger parallel gripper and attach/detach control.
4. **Safe Transport:** Tucks the arm into a compact `carry_arm` posture while Nav2 travels from `Pick-Up Station (2.22, 1.80)` to `Drop-Off Station (2.22, -1.80)`.
5. **LiDAR-Guided Drop-Off & Return Home:** Measures the physical front face of `dropoff_table` from `/scan` in `base_link`, aligns using a 5-scan median at `front_x = 0.40 m`, releases gently onto the green mat at `z = 0.345 m`, lifts vertically, backs away, and returns to `Home Zone (0.00, 0.00)`.

## Robot & Environment Specs

| Component | Details |
|---|---|
| Middleware & Sim | ROS 2 Jazzy, Gazebo Harmonic (`gz sim`), `ros_gz_bridge`, `gz_ros2_control` |
| Mobile Base | 4-wheel differential drive (`diff_drive_controller`), `base_footprint -> base_link` |
| Robotic Arm | 4 revolute joints (`arm_base_joint`, `arm_shoulder_joint`, `arm_elbow_joint`, `arm_wrist_joint`) |
| End Effector | 2-finger parallel gripper (`left_finger_joint`, `right_finger_joint`, `gripper_tcp`) |
| Sensors | Top-mounted 2D LiDAR (`/scan`), chassis RGB-D camera, onboard IMU |
| Navigation Stack | Nav2 (AMCL, NavfnPlanner, global/local costmaps) + `robot_localization` EKF |
| Manipulation Stack | MoveIt 2 (`move_group`) + analytical top-down IK (`shoulder_x = 0.02`, `shoulder_z = 0.56`, `l1 = 0.34`, `l2 = 0.28`, `l3 = 0.115`) |
| Arena (`indoor_lab.sdf`) | `home_pad`, `center_divider`, `east_crate`, `pickup_table (3.40, 1.80)`, `dropoff_table (3.40, -1.80)` with green `dropoff_mat (0.52 x 0.68 m)` |

## Repository Structure

```text
autonomous-mobile-manipulator-ros2/
├── src/
│   ├── amm_description/       # URDF/Xacro robot model, chassis, pedestal, arm, gripper, sensors
│   ├── amm_bringup/           # Gazebo Harmonic world, ros_gz_bridge, ros2_control, cmd_vel_relay
│   ├── amm_navigation/        # Nav2 params, AMCL, EKF config, occupancy map, RViz config
│   ├── amm_perception/        # RGB-D object_detector.py node and TF2 3D pose estimation
│   ├── amm_moveit_config/     # MoveIt 2 SRDF, kinematics, joint limits, controller configs
│   └── amm_mission/           # full_system.launch.py and autonomous_mission.py controller
├── docs/
│   ├── architecture.md        # System architecture, frames, and control flow
│   ├── testing_and_results.md # Verification summary and engineering fixes
│   └── diagrams/              # TF tree PDF/Graphviz and active ROS 2 snapshots
├── media/
│   └── demo.mp4               # Full autonomous mission recording
├── .gitignore
└── README.md
```

## Prerequisites

- Ubuntu 24.04 (or a `ros-jazzy` Distrobox container on Fedora/other Linux)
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

For a fast rebuild of one package (example: `amm_mission`):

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

Wait roughly 15 to 20 seconds until one Gazebo Sim window and one RViz2 window open and Nav2 prints `Managed nodes are active`. Keep Tab 1 running.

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
[INFO] [autonomous_mission]: [DROP-OFF] LiDAR final (5-scan median): front_x=0.40...m, center_y=...m -> arm target=(0.57..., ...)
[INFO] [autonomous_mission]: [PLACE] Moving arm to (0.57..., ..., 0.345)
[INFO] [autonomous_mission]: [NAV2] -> Home Zone (0.00, 0.00) [attempt 1]
[INFO] [autonomous_mission]: MISSION SUCCEEDED: ALL 5 OBJECTIVES DONE!
```

## Diagnostics & Verification

Run these in Tab 2 while Tab 1 is active:

```bash
timeout 5 ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_tools view_frames
ros2 node list
ros2 topic list
ros2 control list_controllers
ros2 run rqt_graph rqt_graph
```

See [docs/architecture.md](docs/architecture.md), [docs/testing_and_results.md](docs/testing_and_results.md), and [docs/diagrams/tf_tree.pdf](docs/diagrams/tf_tree.pdf) for full system snapshots.

## Troubleshooting

**Simulation clock jump (`Detected jump back in time`) or duplicate Gazebo windows:**
Clean up stale background processes before relaunching Tab 1:

```bash
pkill -9 -f "gz sim|gzserver|gzclient|ruby.*gz|rviz2|move_group|controller_server|planner_server|bt_navigator|amcl|ekf_node|robot_state_publisher|parameter_bridge|cmd_vel_relay|object_detector" 2>/dev/null || true
sleep 2
```

**Drop-off alignment:**
The mission reads live 2D LiDAR scans in `base_link` rather than raw AMCL map coordinates at `dropoff_table`, keeping placement steady even when global localization drifts.
