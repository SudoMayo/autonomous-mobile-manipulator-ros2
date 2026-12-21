# Testing and Verification Results

## Verification Artifacts (`docs/diagrams/`)

- `tf_tree.pdf` and latest Graphviz snapshot (`frames_*.gv`): Full transform tree generated with `ros2 run tf2_tools view_frames`.
- `active_nodes.txt`: Active ROS 2 nodes snapshot during simulation.
- `active_topics.txt`: Active ROS 2 topics snapshot during simulation.
- `active_controllers.txt`: `ros2_control` active controllers snapshot.

## Mission Repeatability

After switching drop-off alignment from map-frame coordinates to live 2D LiDAR servoing in `base_link`, back-to-back autonomous runs completed with `MISSION SUCCEEDED: ALL 5 OBJECTIVES DONE!`, placing `target_cube` onto the green `dropoff_mat` and returning to `(0.00, 0.00)`.

## Key Engineering Issues Resolved

1. **AMCL drift at drop-off table:** Nav2 finished at `(2.22, -1.80)` in `map`, but roughly 20 to 25 cm of localization offset caused fixed-coordinate drop-offs to stop short and release in front of the table. Reading live `/scan` points in `base_link` locked onto the physical front face at `0.40 m` regardless of map drift.
2. **`base_footprint` vs `base_link` elevation:** `base_link` sits above the floor by `wheel_radius`, so releasing at world table height (`0.43 m`) inside `base_link` dropped the cube roughly 10 cm high and bounced it off the edge. Calibrating placement height to `z = 0.345 m` in `base_link` with an enlarged green mat (`0.52 x 0.68 m`) produced gentle, repeatable releases.
3. **Simulation clock jumps:** Stale background Gazebo processes published competing `/clock` streams (`Detected jump back in time`). Running process cleanup before launching a single `full_system.launch.py` instance resolved TF resets.
