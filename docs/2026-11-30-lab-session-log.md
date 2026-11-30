---
id: LOG-JETAUTO-PRO-LAB-20261130
title: "Nov 30, 2026 Lab Session Log: Garment Pick, Manual SLAM, Patrol 11/11, and Vision Debug"
type: lab-log
status: verified
created: 2026-11-30
updated: 2026-11-30
course: Robotics
course_code: CSIE5047
semester: 2026-fall
team: 2
tags: [robotics, jetauto-pro, slam, patrol, garment-pick, rviz2, ros1, troubleshooting]
sources:
  - "[[monday-lab-test-plan-and-integrated-runbook|Monday Lab Runbook]]"
  - "[[README|JetAuto Pro Audit Hub]]"
---

# Nov 30, 2026 Lab Session Log (`10.217.210.240`)

## 1. Summary of Outcomes

| Subsystem / Test | Result | Evidence / Notes |
| :--- | :---: | :--- |
| **RPLIDAR A1 + USB bring-up** | `WORKING` | `/scan` steady (`~7.20 Hz` via `rostopic hz`, `10.0 Hz` Boost in `rplidarNode`), Astra Pro Plus, `usb_cam`, and 7 servos online after stopping `start_app_node`, setting `1-2*/power/control=on`, and linking `/dev/lidar`. |
| **Standalone Garment Pick (`team2_garment_pick.py`)** | `WORKING` | Picked folded lavender towel autonomously (`far` preset `z=3.0 cm`, `--grip 700`, `--observe-wrist 215`). Added default post-lift `J1=150` right swing to clear Orbbec. |
| **Manual SLAM + WSL2 RViz2 (`monday_room1`)** | `WORKING` | Mapped cardboard pen via `slam.launch` + `rosbridge.launch` + `wsl2_slam_rviz2_bridge.py --ip 10.217.210.240` + `rviz2`; saved `192×192 @ 0.050 m/pix` map to `/home/jetauto/.ros/team2_mission/monday_room1.{pgm,yaml}`. |
| **Pure Patrol (`patrol-pick --no-pick`)** | `WORKING` | Completed `[PATROL-PICK] Cycle 1 reached 11 of 11` waypoints at `--clearance 0.35 --spacing 0.5 --timeout 30 --loops 1` from `(0, 0, 0)` after `route()` safe-cell snap and TEB tuning. |
| **Autonomous `explore-pick`** | `FAILED` | Started tucked against styrofoam/sofa (`Failed to get a plan`), then hit a `1-2.4` USB hub reset (`Errno 19` / `Errno 5`). |
| **Patrol + Garment Pick (`patrol-pick` with vision)** | `FAILED` | Triggered false Orbbec lock (`bearing=-22`, `+17`, `-17`) on non-garment bright targets; wrong debug stream URL (`/team2_garment_pick/image_result` instead of `/team2_mission/image_result`) hid the overlay. |

---

## 2. Standalone Garment Pick Findings

![Picked lavender towel in high carry pose](assets/2026-11-30/1878992.jpg)

1. **Default wrist angle (`--observe-wrist 215`) vs. tilted up:**
   - Raising `J4` to view further ahead pulled the distant towel, white wall baseboard, and overhead floor glare into `/usb_cam`, where `MORPH_CLOSE` (`15×15`) bridged glare with the far cloth and triggered `[grab]` ~1.2 m early over empty wood planks.
   - Default `J4 = 215` points steeply at the near floor, matches `DEFAULT_STOP_PIXELS["far"] = (333, 310)`, and completed the pickup cleanly.
2. **Post-lift carry rotation (`J1 = 150`):**
   - At `J1 = 500`, the raised arm and hanging cloth sat directly in front of the Orbbec depth camera (`1878992.jpg`).
   - Updated [`execute_grab_sequence()`](file:///D:/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/team2_garment_pick.py#L403-L433) via [`resolve_carry_j1()`](file:///D:/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/team2_garment_pick.py#L394-L400) so both standalone `team2_garment_pick.py` and `team2_mission.py --pick-mode auto` rotate base `J1` to `150` (right) by default after lifting, matching the `t` macro in `team2_manual_arm_wasd.py` (`--keep-center` preserves `500`, `--sort` selects `150` light / `850` dark).
3. **Floor false-target note:**
   - When the garment rolled out of Orbbec's lower crop, Orbbec briefly locked onto a white sock on the floor (`turn +13 deg`). Keep feet, shoes, and bags off the floor during vision runs.

---

## 3. Autonomous `explore-pick` Failure & USB Hub Reset

![Initial autonomous explore start tucked beside styrofoam and sofa](assets/2026-11-30/6186.jpg)

- **Python 3 `tf2_ros` crash fixed:** `team2_mission.py` failed on startup with `ImportError: dynamic module does not define module export function (PyInit__tf2)` because ROS Melodic's `_tf2.so` targets Python 2.7. Replaced `tf2_ros` with a pure-Python `/tf` chain resolver (`_resolve_tf_chain`) and added a 15 s `/scan` watchdog in `explore-pick`.
- **Tight starting corner:** Starting tucked against the white styrofoam block and black sofa (`6186.jpg`) placed the `36×28 cm` footprint inside the `0.30 m` inflation zone (`Failed to get a plan`, `Rotate recovery can't rotate in place`).
- **USB `1-2.4` hub disconnect (`11:27`, `11:43`, `11:44`):** Under motor load, hub `1-2.4` dropped and re-enumerated (`OSError: [Errno 19] No such device`, `Errno 5: Input/output error` in `ros_robot_controller_node.py`), leaving wheels rolling on the last reverse command and shifting RPLIDAR between `/dev/ttyUSB0` and `/dev/ttyUSB1` while `/dev/lidar` still pointed at the old port.
- **Recovery:** Re-linked `/dev/lidar` to the active `1-2.4.4:1.0` `ttyUSB*` port (`sudo ln -sf /dev/ttyUSB0 /dev/lidar`) and re-applied `echo on | sudo tee /sys/bus/usb/devices/1-2*/power/control`.

---

## 4. Manual SLAM (`monday_room1`) & Live WSL2 RViz2

![Live RViz2 map and LaserScan of monday_room1](assets/2026-11-30/rviz2-monday-room1.png)

1. Started `jetauto_slam slam.launch robot_name:=/ master_name:=/ use_joy:=false`, `web_video_server`, and `jetauto_bringup rosbridge.launch` on `10.217.210.240`.
2. Streamed `/map`, `/scan`, `/tf`, `/tf_static`, and `/odom` into WSL2 Ubuntu 24.04 (ROS 2 Jazzy) via:
   ```powershell
   wsl -d Ubuntu-24.04 -- bash -lc "source /opt/ros/jazzy/setup.bash && python3 /mnt/d/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/wsl2_slam_rviz2_bridge.py --ip 10.217.210.240"
   wsl -d Ubuntu-24.04 -- bash -lc "source /opt/ros/jazzy/setup.bash && rviz2 -d /mnt/d/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/jetauto_slam_ros2.rviz"
   ```
3. Drove manually with `team2_manual_arm_wasd.py` and saved `/home/jetauto/.ros/team2_mission/monday_room1.{pgm,yaml}` (`192×192 @ 0.050 m/pix`, `origin [-5.0, -5.0, 0.0]`).

---

## 5. Patrol 11/11 Validation & Pick Failure Analysis

| Initial corner stall (`--clearance 0.25`) | Pen overview during patrol |
| :---: | :---: |
| ![Stuck at cardboard corner](assets/2026-11-30/6190_0.jpg) | ![Robot patrolling cardboard pen](assets/2026-11-30/6187_0.jpg) |
| ![Patrol view 2](assets/2026-11-30/6188_0.jpg) | ![Patrol view 3](assets/2026-11-30/6189_0.jpg) |

### 5.1 Corner Oscillation Fix (`4/8` -> `11/11` Waypoints)
- **Cause:** Because `(0, 0)` in `monday_room1.pgm` had `0.283 m` wall clearance, running `--clearance 0.25` placed waypoint 5 closer to the cardboard wall than TEB's `0.36 m` combined clearance (`0.18 m` half-footprint + `0.18 m` `min_obstacle_dist`), and vendor `xy_goal_tolerance: 0.04 m` caused oscillation until `timediff <= 0`.
- **Fix:** Updated [`route()`](file:///D:/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/team2_autonomous_mission/scripts/team2_mission.py#L117-L145) to snap near-wall start cells to the nearest `0.35 m`-safe cell (`11` waypoints), and tuned [`safe_footprint_override.yaml`](file:///D:/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/team2_autonomous_mission/config/safe_footprint_override.yaml#L13-L23) (`xy_goal_tolerance: 0.15`, `yaw_goal_tolerance: 0.60`, `weight_kinematics_forward_drive: 25.0`, `max_vel_x_backwards: 0.06`).
- **Result:** Pure patrol (`patrol-pick monday_room1 --pose 0 0 0 --spacing 0.5 --clearance 0.35 --timeout 30 --loops 1 --no-pick`) completed **`Cycle 1 reached 11 of 11`**.

### 5.2 Why `patrol-pick` With Vision Failed Afterward
1. **Debug stream URL mismatch (blank stream):**
   - Opened `http://10.217.210.240:8080/stream_viewer?topic=/team2_garment_pick/image_result`, which stays blank during `team2_mission.py`.
   - `team2_mission.py` names its node `team2_mission` and publishes `~image_result`, so the live overlay topic is **`/team2_mission/image_result`** (with `web_video_server` also started after `team2_mission` brings up `rosmaster`):
     ```text
     http://10.217.210.240:8080/stream_viewer?topic=/team2_mission/image_result
     ```
2. **False garment trigger during patrol:**
   - Log sequence: `[MISSION] Calibrated wrist floor LAB=[158.0, 134.0, 125.0]`, `[PATROL-PICK] Generated 11 patrol waypoints`, `[PATROL-PICK] Garment spotted! Cancelling goal & grabbing...`, followed by oscillating `[PICK:search] approach orbbec bearing=-22 -> +17 -> -17 -> -11 deg`.
   - Without `--no-pick`, `check_garment_interrupt()` checks `find_orbbec()` every `0.2 s` while driving. Bright non-garment patches in the room (the white styrofoam block at the pen edge, white bags on the desk, or bright glare/tile beyond the low cardboard border) triggered `4` Orbbec hits, cancelled patrol, and caused Orbbec to bounce between left and right bright targets (`+17 deg` / `-17 deg`).

---

## 6. Next Session Checklist

1. **Always check USB symlinks after boot or any hub hiccup:**
   - Verify `readlink -f /sys/class/tty/ttyUSB*/device` so `/dev/lidar` points to `1-2.4.4:1.0`, and set `/sys/bus/usb/devices/1-2*/power/control` to `on`.
2. **Run `web_video_server` with the right topic during `patrol-pick`:**
   - Start `rosrun web_video_server web_video_server` after `team2_mission` boots, and open `http://10.217.210.240:8080/stream_viewer?topic=/team2_mission/image_result` to verify Orbbec boxes live.
3. **Remove bright edge decoys:**
   - Remove the white styrofoam block from the cardboard border and keep bright bags/socks away from floor height before enabling vision in `patrol-pick`.
