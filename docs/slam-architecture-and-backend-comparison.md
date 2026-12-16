# JetAuto Pro SLAM Architecture and Backend Comparison

Our cloth-sorting mission (`team2_autonomous_mission`) uses **GMapping** (`slam_gmapping`) via Hiwonder's built-in `jetauto_slam` package rather than writing a custom SLAM backend. This document explains how our SLAM and navigation pipeline works, how Hiwonder's `jetauto_slam` dispatcher is structured, why GMapping is used, and how it compares to the other backends shipped in `jetauto_slam`.

---

## 1. End-to-End Pipeline in `team2_autonomous_mission`

### 1.1 Sensor Fusion and Odometry (`odom -> base_footprint`)
- **Wheel odometry:** `/jetauto_odom_publisher` runs at `50` Hz (`linear_correction_factor: 0.98`, `angular_correction_factor: 1.01`) and publishes `/odom_raw`.
- **IMU + wheel EKF:** `/ekf_localization` runs at `30` Hz in `two_d_mode: True`, fusing `/odom_raw` with `/imu` (filtered by `imu_filter` with `do_adaptive_gain: True`, `do_bias_estimation: True`, `use_mag: False`) to publish `/odom` and the `odom -> base_footprint` TF transform.

### 1.2 2D LiDAR SLAM (`map -> odom` and `/map`)
In `auto` mode, `team2_mission.py` starts `team2_autonomous_mission/launch/slam_patrol.launch`, which includes:
- `$(find jetauto_slam)/launch/include/jetauto_robot.launch`
- `$(find jetauto_slam)/launch/include/gmapping.launch` (node `/jetauto_slam_gmapping`)
- `$(find jetauto_navigation)/launch/include/move_base.launch` + `config/safe_footprint_override.yaml`

Key `/jetauto_slam_gmapping` parameters observed in live runs:
- Frames: `base_frame: base_footprint`, `odom_frame: odom`, `map_frame: map`
- Grid & range: `delta: 0.05` (5 cm/px), `xmin/ymin: -5.0`, `xmax/ymax: 5.0`, `maxUrange: 5.0`, `maxRange: 12.0`
- Particle filter & update rate: `particles: 100`, `minimumScore: 30`, `map_update_interval: 0.2`, `linearUpdate: 0.01`, `angularUpdate: 0.1`

### 1.3 `auto` Mission Lifecycle (Mapping to Patrol Without Restart)
Because `gmapping` and `move_base` stay alive across all phases in `auto` mode, the robot keeps continuous localization from mapping through patrol:
1. **Phase 0 (Startup pull-out & 360 deg scan):** `_startup_pullout_and_scan` checks `/scan` and Orbbec depth clearances, pulls out into open space, performs a 360 deg scan to seed `/map`, and calibrates floor LAB colors.
2. **Phase 1 (Frontier exploration + basket discovery):** Spawns `explore_only.launch` (`explore_lite` with `min_frontier_size: 0.65`, `planner_frequency: 0.33`, `progress_timeout: 15.0`). While `explore_lite` drives frontiers through `/move_base`, `_scan_and_update_baskets` records ArUco basket markers (`ID 0` light, `ID 1` dark) into `BasketRegistry` in `map` coordinates. When exploration finishes, times out, or receives `-FinishMap`, `_save_slam_map` saves `.yaml` and `.pgm` via `map_server/map_saver` if `explore_lite` has not already written them.
3. **Phase 2 & 3 (Optional origin return & serpentine patrol):** After an optional return to `(0, 0, 0)`, `team2_mission.py` reads the live `/map` `OccupancyGrid`, generates clearance-safe serpentine waypoints via `route()`, and executes patrol via `/move_base` (`GlobalPlanner` with Dijkstra + `TebLocalPlannerROS` at `max_vel_x: 0.16`, `max_vel_theta: 0.3`, `min_obstacle_dist: 0.14`).

### 1.4 Saved-Map Reuse (`patrol-pick`) and Live Visualization
- **`patrol-pick`:** Uses `team2_autonomous_mission/launch/patrol_and_pick.launch` (`load_map.launch` + `navigation_base.launch` with `amcl` and `move_base`). The mission publishes `--pose X Y YAW` to `/initialpose`, checks `/amcl_pose` covariance, and enters `_run_patrol_loop`.
- **RViz2 bridge:** `tools/wsl2_slam_rviz2_bridge.py` connects to `rosbridge_websocket` on port `9090` and relays `/map`, `/tf`, `/tf_static`, `/scan`, `/odom`, `/team2_mission/patrol_path`, `/move_base/GlobalPlanner/plan`, `/team2_mission/baskets`, and `/robot_description` (`jetauto_description/jetauto_pro.urdf`) to ROS 2 Jazzy `rviz2` (`rviz/jetauto_slam_ros2.rviz`) in WSL2.

---

## 2. How Hiwonder's `jetauto_slam` Dispatcher Works

Hiwonder's `jetauto_slam` package provides 8 modes under a single `slam_methods` argument (`default="gmapping"`):
1. `jetauto_slam/launch/slam.launch` passes `slam_methods` to `jetauto_robot.launch` (setting `enable_odom=false` for `hector` and `horizontal=true` for `rtabmap`) and to `slam_base.launch`.
2. `jetauto_slam/launch/include/slam_base.launch` switches between:
   - **Standalone SLAM backends:** `gmapping`, `cartographer`, `hector`, `karto`, `rtabmap`.
   - **Autonomous exploration modes:** `frontier`, `explore`, `rrt_exploration`. All three explicitly launch `gmapping.launch` and `move_base.launch` underneath.

---

## 3. Why GMapping Is Used

- **Hiwonder's exploration backbone:** All three autonomous exploration pipelines in `slam_base.launch` (`explore`, `frontier`, `rrt_exploration`) are built directly on `gmapping.launch` + `move_base.launch`.
- **Direct 2D `/map` compatibility:** `slam_gmapping` publishes `nav_msgs/OccupancyGrid` (`/map`) and `map -> odom` TF directly at `0.2` s intervals, so `explore_lite`, `move_base`, `map_saver`, and `route()` consume it with no extra conversion nodes.
- **Low CPU and USB load on Jetson Nano:** GMapping only reads 2D `/scan` and EKF `/odom`. Our `slam_patrol.launch` also disables `/depth_cam/enable_ir` and `/depth_cam/enable_point_cloud` so RGB-D point-cloud processing does not saturate the USB 2.0 hub or compete with dual-camera TensorRT YOLO and ArUco detection.
- **Uses wheel + IMU EKF odometry:** Unlike `hector` (which disables wheel odometry), GMapping uses our 30 Hz `ekf_localization` `/odom` prior, keeping scans aligned during in-place 360 deg turns near flat cardboard arena walls.

---

## 4. Comparison of Hiwonder `jetauto_slam` Backends

All five SLAM backends in `jetauto_slam` run **on CPU only** in this ROS 1 stack, leaving the Jetson GPU free for TensorRT YOLO inference.

| Backend | Method (in `jetauto_slam`) | Inputs | Map & Localization Behavior | CPU / GPU / USB Load |
| :--- | :--- | :--- | :--- | :--- |
| **GMapping** | 2D Rao-Blackwellized Particle Filter (`slam_gmapping`, `100` particles, `0.05` m/px) | 2D `/scan` + EKF `/odom` | Publishes 2D `/map` every `0.2` s; reliable in small arenas (`10 m x 10 m`), without global pose-graph loop closure for very large loops. | **CPU:** Low-Medium<br>**GPU:** 0<br>**USB:** Low |
| **Hector** | 2D Gauss-Newton scan matching (`hector_mapping`, 2 multi-res levels, `0.05` m/px, `map_pub_period: 0.5` s) | 2D `/scan` only (`enable_odom=false`) | Sharp maps when walls have strong corners; prone to slip/smear during fast rotations or along plain cardboard walls because it ignores `/odom`. | **CPU:** Low<br>**GPU:** 0<br>**USB:** Low |
| **Karto** | 2D pose-graph SLAM (`slam_karto`, `0.05` m/px) | 2D `/scan` + `/odom` | Better global loop closure than GMapping in larger spaces, but Hiwonder's launch sets `map_update_interval: 20` s, which is too slow for reactive frontier exploration. | **CPU:** Low-Medium (graph-opt spikes)<br>**GPU:** 0<br>**USB:** Low |
| **Cartographer** | 2D submaps + branch-and-bound loop closure (`cartographer_node` + `cartographer_occupancy_grid_node` at `0.05` m/px) | 2D `/scan` + `/odom` / IMU (`cartographer_params.lua`) | Best 2D loop closure in large multi-room layouts, but needs Lua tuning and an extra occupancy-grid builder node. | **CPU:** Medium-High<br>**GPU:** 0<br>**USB:** Low |
| **RTAB-Map** | 3D RGB-D + LiDAR graph SLAM (`rgbd_sync` + `rtabmap`, `Reg/Strategy=1` ICP, `Grid/MaxObstacleHeight=0.5` m) | Orbbec RGB + Depth + `/scan` + `/odom` | Builds `~/.ros/rtabmap.db` and a 2D projection that can detect obstacles above/below the LiDAR plane, at high CPU and USB cost. | **CPU:** High<br>**GPU:** 0<br>**USB:** High (full RGB-D stream) |
