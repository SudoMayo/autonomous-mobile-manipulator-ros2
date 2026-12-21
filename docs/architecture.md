# System Architecture

## Package Layout

- `amm_description`: Modular URDF/Xacro model (`base_footprint -> base_link`), 4-wheel differential-drive base, vertical arm mounting pedestal, 4-DOF arm, 2-finger parallel gripper (`gripper_tcp`), top-mounted 2D LiDAR, chassis RGB-D camera, and IMU.
- `amm_bringup`: Gazebo Harmonic arena (`indoor_lab.sdf`), `ros_gz_bridge` topic mapping, `ros2_control` YAML config, and `cmd_vel_relay.py`.
- `amm_navigation`: Static occupancy map, Nav2 parameters (AMCL, NavfnPlanner, controller server, global/local costmaps), `robot_localization` EKF config, and RViz navigation config.
- `amm_perception`: `object_detector.py` node combining HSV color segmentation, aligned depth lookup, `CameraInfo` back-projection, and `tf2` transforms into `/target_object_pose`.
- `amm_moveit_config`: SRDF planning groups (`arm`, `gripper`), kinematics, joint limits, and MoveIt 2 controller bindings.
- `amm_mission`: Master launch file (`full_system.launch.py`) and finite-state mission executive (`autonomous_mission.py`).

## TF Tree Summary

- `map -> odom`: Published by AMCL using 2D LiDAR scans against the static map.
- `odom -> base_footprint`: Published by `ekf_node` fusing wheel odometry and IMU angular velocity.
- `base_footprint -> base_link`: Fixed offset equal to `wheel_radius`.
- Arm, gripper TCP, LiDAR, IMU, and RGB-D optical frames branch from `base_link`.

See [diagrams/tf_tree.pdf](diagrams/tf_tree.pdf) and the active ROS 2 snapshots inside `docs/diagrams/`.

## Control Flow

1. Stage 0 resets `target_cube` to `(3.18, 1.80, 0.432)`, homes the arm, and opens the gripper.
2. Stage 1 runs Nav2 to `Pick-Up Station (2.22, 1.80)`.
3. Stage 2 performs RGB-D visual servoing to `x = 0.50 m` and computes an 8-sample median pose.
4. Stage 3 solves analytical top-down IK (`q1 = atan2(dy, dx)`, law-of-cosines `q3`, `q2 = alpha - beta`, `q4 = pi - q2 - q3`) and executes pre-grasp, grasp, attach, lift, carry posture, and reverse through MoveIt 2.
5. Stage 4 runs Nav2 to `Drop-Off Station (2.22, -1.80)`.
6. Stage 5 reads `/scan` in `base_link`, servos to `front_x = 0.40 m`, averages 5 scans, lowers the cube to `z = 0.345 m` onto the green `dropoff_mat`, detaches, opens the fingers, lifts vertically, and reverses clear of the table.
7. Stage 6 runs Nav2 back to `Home Zone (0.00, 0.00)`.
