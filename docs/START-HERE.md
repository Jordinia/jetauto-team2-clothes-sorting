---
id: START-HERE-JETAUTO-PRO-20261114
title: "JetAuto Pro Teammate Quick-Start & Handover Guide (Robotics Team 2)"
type: onboarding-guide
status: active
created: 2026-11-14
updated: 2026-11-14
course: Robotics
course_code: CSIE5047
semester: 2026-fall
team: 2
tags: [robotics, jetauto-pro, start-here, onboarding, team-2, clothes-sorting, safety]
sources:
  - "[[README|JetAuto Pro Documentation Hub]]"
  - "[[2026-11-14-team-handover|Nov 13-14 Session Handover Report]]"
  - "[[audit-review-20261113|Independent Audit Review]]"
  - "[[teleoperation-and-motor-control|Teleoperation and Motor Control Guide]]"
  - "[[../clothes-sorting-mobile-manipulation-concept-20261113|Clothes-Sorting Concept Note]]"
---

# START HERE: Hiwonder JetAuto Pro Guide for Robotics Team 2

This guide is the entry point for **Robotics (CSIE5047) Team 2** working with the shared **Hiwonder JetAuto Pro** in **Yongling Building 4F, Room 412**. Read this document first before connecting to the robot or running any commands.

---

## 1. Robot Overview and Hardware

The course unit (NTU CSIE property tag `3013208023-345`, serial `1420625001190`) is a compact mobile manipulator combining an omnidirectional base, a 6-DOF serial-bus robotic arm, and multi-sensor perception on an NVIDIA Jetson Nano.

- **Compute & Display:** NVIDIA Jetson Nano (`P3448-0002`, quad-core ARM Cortex-A57 @ 1.48 GHz, 4 GB LPDDR4 RAM, `MAXN` power mode) running Ubuntu 18.04.6 LTS (`Linux 4.9.337-tegra`) with a rear-mounted 7-inch HDMI touch screen.
- **Storage (`97%` Full Warning):** Root `/` is mounted on `/dev/mmcblk1p1` (59 GB capacity, **55 GB used / 1.8 GB free** on Nov 13). A second block device `/dev/mmcblk0p1` (14 GB capacity, 7.8 GB free) is mounted under `/media/jetauto/...`. Because the `P3448-0002` module carries 16 GB onboard eMMC, the 14 GB `mmcblk0` device is likely the onboard eMMC and the 59 GB `mmcblk1` root filesystem is likely an external microSD/MMC card (physical medium mapping not yet verified).
- **Mobile Base & Lower Controller:** 4-wheel Mecanum drive powered by 12V DC gearmotors with magnetic Hall encoders, driven by an STM32F4 controller board (`/dev/ttyACM1`, symlinked as `/dev/rrc` at 1,000,000 baud) with onboard 6-axis IMU and two physical power toggle switches (`OFF/ON`) under the front LiDAR plate.
- **6-DOF Arm & Gripper:** Hiwonder TTL serial bus servos (`HTS-35H 35KG.CM` verified on shoulder joint) on a green anodized aluminum riser: 5 arm joints (`ID 1`–`5`), 1 auxiliary wrist servo (`ID 6`), and a 2-finger linkage gripper with rubberized fingertips (`ID 10`, `r_joint`).
- **Sensors:**
  - **2D LiDAR:** SLAMTEC RPLIDAR A1 (`115200` baud UART-to-USB).
  - **Top 3D Camera:** Orbbec Astra Pro Plus (`2bc5:050f` RGB on `/dev/video1`; `2bc5:060f` Depth/IR on USB `1-2.3.1`).
  - **Wrist RGB Camera:** `icspring` UVC wide-angle camera (`32e6:9005` on `/dev/video0`, symlinked as `/dev/usb_cam`) mounted directly above the gripper jaws.
  - **Voice/Audio:** iFlyTek 6-mic array (`2207:0001`).

---

## 2. What We Investigated on November 13–19, 2026

On November 13, we connected over SSH (`10.104.225.240`), completed a system/ROS audit, and restored laptop WASD base motion. On November 14, we separated confirmed observations from hypotheses and updated recovery rules for shared-robot safety. On November 19 (`192.168.0.139`), after reconnecting Wi-Fi and reseating the USB hub topology, `/dev/lidar` (`ttyUSB0`), both cameras (`/usb_cam` and `/depth_cam`), `web_video_server` (`:8080`), and manual WASD `slam_gmapping` floor mapping all operated together, producing two saved maps (`team2_floor_test` and `team2_floor_test2`) in `/home/jetauto/team2_ws/maps/`.

---

## 3. Subsystem Status Summary (Software Telemetry vs. Physical Tests)

Do not confuse **running ROS nodes/topics** with **verified physical actuation**. The table below separates software state from physical verification:

| Subsystem / Capability | Status | Software / Telemetry Observation | Physical Hardware Verification |
| :--- | :---: | :--- | :--- |
| **SSH & Network Daemon (`hw_wifi.py`)** | `WORKING` | SSH active on port 22; `wlan0` managed by `hw_wifi.service`. | Reconfigured onto new lab Wi-Fi (`192.168.0.139`) on Nov 19; verified `/sbin/ip -br addr show wlan0`. |
| **Mecanum Base & Odometry (`/odom`)** | `WORKING` | `/odom` and `/tf` (`odom -> base_footprint`) streaming at 50 Hz. | Verified supervised WASD floor driving during both Nov 13 and Nov 19 mapping tests. Stopping behavior still requires validation. |
| **STM32 Baseboard Serial (`/dev/rrc`)** | `PARTIAL` | Works when bound to active `/dev/ttyACM1`, but drops if USB re-enumerates (`ttyACM2 (deleted)`). | Requires scoped `rosnode kill /ros_robot_controller` (`REQUIRES APPROVAL`) or clean `slam.launch` restart if orphaned. |
| **6-DOF Arm & Gripper (`/joint_states`)** | `PARTIAL` | `/hiwonder_servo_manager` detects all 7 servos (`[1..6, 10]`); `/joint_states` streams at 50 Hz. | **`NOT TESTED` physically.** Reach envelope, MoveIt execution, and cloth grasping under load remain Milestone 1. |
| **RPLIDAR A1 & Gmapping SLAM (`/scan`)** | `WORKING` | On Nov 19, QinHeng hub attached on `1-2.3`, creating `/dev/lidar -> ttyUSB0` (`1-2.3.4:1.0`). | Verified `A1M8` (`8 kHz`, `10.0 Hz`) scanning and saving `team2_floor_test` (`640×416 @ 0.05 m/pix`) via manual WASD SLAM. |
| **Wrist RGB Camera (`/usb_cam`)** | `WORKING` | On Nov 19, `/usb_cam/image_raw` (`640×480` YUYV) streamed stably at `~22.7 Hz` via `web_video_server` (`:8080`). | Sustained operation verified during mapping; monitor long-run `dmesg` stability and cloth classification accuracy next. |
| **Orbbec Astra Pro Plus (`/depth_cam`)** | `WORKING` | On Nov 19, `orbbec_camera_node` published `/depth_cam/rgb/image_raw` (`~30.1 Hz`) and `/depth_cam/depth/image_raw` (`~30.3 Hz`). | Color and depth streams viewed over `web_video_server` (`:8080`). Avoid opening all streams at full FPS simultaneously on USB 2.0. |
| **Root Filesystem Storage (`/`)** | `PARTIAL` | `/dev/mmcblk1p1` is **98% full** (55 GB used, **1.7 GB free** as of Nov 19; Docker uses 21.5 GB). | User-cache cleanup (~2.5 GB) requires TA approval; store only lightweight maps in `/home/jetauto/team2_ws/maps/`. |
| **ROS 2 Humble Container (`jetauto`)** | `NOT TESTED` | Docker container installed (`--net=host`, `--privileged`), Nav2 present, ROS 2 graph idle. | Host ROS 1 currently owns serial devices; switching stacks `REQUIRES APPROVAL`. |

---

## 4. Confirmed Failures and Unresolved Hypotheses

1. **RPLIDAR Missing `/dev/lidar` Alias:** Confirmed that `/etc/udev/rules.d/lidar.rules` pins `KERNELS=="1-2.3.4:1.0"`, which is empty. However, because **two** QinHeng CH340 (`1a86:7523`) serial adapters are plugged into Hub B (`/dev/ttyUSB0` and `/dev/ttyUSB1`), software logs alone do not prove which one is the LiDAR. Trace the physical LiDAR cable in Room 412 before changing any port or rule.
2. **Wrist Camera `SIGABRT` After ~60 Seconds:** Confirmed that `usb_cam` aborts with code `-6` near a kernel `usb 1-2.1: usb_suspend_both` message and a `focus_auto` V4L2 warning. Whether USB autosuspend is the sole cause is a **hypothesis** until verified by an A/B test in the lab.
3. **Orbbec Depth Timeouts:** Confirmed USB interface timeout (`-110`) and protocol error (`-71`) on `1-2.3.1`, plus `OrbbecSDK_ROS1` `OB_SENSOR_IR` failure. Do not rely on 3D depth for our initial project milestones.
4. **STM32 USB Re-Enumeration:** Confirmed that a transient USB reset shifts the STM32 from `/dev/ttyACM2` to `/dev/ttyACM1`, leaving `ros_robot_controller_node.py` writing to a `(deleted)` file descriptor until that node is restarted.

---

## 5. SSH Access and the Dynamic-IP Caveat

- **Username:** `jetauto` (obtain the SSH password from the team or TAs via private message; never commit passwords or hotspot credentials to Git).
- **Dynamic IP Caveat:** The address `10.104.225.240` was dynamically leased from a mobile hotspot (`10.104.225.176`) on November 13. **It will change across sessions.** Furthermore, `/home/jetauto/jetauto_ws/.jetautorc` sets `ROS_MASTER_URI` and `ROS_HOSTNAME` from `wlan0`'s IP when a shell starts; if the Wi-Fi IP changes mid-session, existing ROS nodes will lose communication.
- **How to Find / Connect to the Robot in Yongling 412:**
  1. **Check the 7-inch Screen or Hotspot Client List:** Run `ip -br addr show wlan0` locally or check your hotspot's connected devices, then `ssh jetauto@<CURRENT_IP>`.
  2. **Micro-USB Cable Failsafe (Always Fixed IP):** Connect a Micro-USB data cable from your laptop to the Jetson Nano's Micro-USB OTG port and run:
     ```bash
     ssh jetauto@192.168.55.1
     ```
  3. **Hiwonder AP Fallback:** If the configured hotspot is off, wait 45 seconds after boot, join the robot's `HW-<serial>` Wi-Fi network, and run `ssh jetauto@192.168.149.1`.

---

## 6. ROS 1 vs. ROS 2 Architecture

- **Native Host = ROS 1 Melodic (Ubuntu 18.04):** Actively runs the motor driver (`ros_robot_controller`), Mecanum odometry (`jetauto_odom_publisher`), 6-DOF servo manager (`hiwonder_servo_manager`), MoveIt (`jetauto_arm_moveit`), and Gmapping/Nav1 packages in `/home/jetauto/jetauto_ws/`.
- **Docker Container `jetauto` = ROS 2 Humble (Ubuntu 22.04):** Holds `/home/ubuntu/ros2_ws/` with Nav2 and `astra_camera`, but was completely idle during our audit.
- **No Bridge & Hardware Locking:** `ros1_bridge` is not installed. While ROS 1 and ROS 2 processes can coexist in memory, they **cannot simultaneously open the same hardware serial ports (`/dev/rrc`, `/dev/ttyUSB*`) or cameras**.
- **Team 2 Decision:** **Use native ROS 1 Melodic** for our clothes-sorting project. Always invoke remote commands via `zsh -c 'source ~/.zshrc; ...'` so that `LIDAR_TYPE`, `MACHINE_TYPE`, and `ROS_MASTER_URI` are loaded properly.

---

## 7. Safe Teleoperation Instructions and Limitations

> [!CAUTION]
> **Supervised use only — stopping behavior requires validation.**
> Never run broad `killall -9` commands targeting `roscore`, `rosmaster`, or `python`/`python3` on this shared robot, and never treat a software command or node restart as an emergency stop. The **physical power switch** on the expansion board is the only true emergency stop.

To drive the robot with WASD from your laptop (with a spotter standing next to the robot on a clear floor):

```bash
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; rosrun jetauto_peripherals teleop_key_control.py'"
```

### Critical Source-Code Behavior (`teleop_key_control.py`)
We inspected `/home/jetauto/jetauto_ws/src/jetauto_peripherals/scripts/teleop_key_control.py` directly:
- **`w` (`+0.20 m/s` forward) and `s` (`-0.20 m/s` backward) are LATCHED:** Releasing `w` or `s` does **not** stop linear motion! When no key is pressed (`key == ''`), the script resets `control_angular_vel = 0` but **keeps `control_linear_vel` unchanged**.
- **Pressing `s` DOES NOT STOP the robot:** `s` commands `-0.20 m/s` reverse motion.
- **`a` and `d` zero linear velocity while turning:** Pressing `a` (`+0.50 rad/s` left) or `d` (`-0.50 rad/s` right) sets `control_linear_vel = 0` and rotates while held.
- **How to Stop:** Press **`Ctrl+C`**, which triggers the `finally:` block to publish a zero `Twist` (`0, 0, 0`) before exiting.
- **SSH Disconnect Hazard:** If Wi-Fi drops abruptly while the robot is moving, `finally:` may not reach the ROS master and there is no short command-timeout watchdog in `odom_publisher.py`. Flip the physical power switch immediately if SSH freezes.

---

## 8. Important Commands for Read-Only Diagnostics

All commands below are **100% read-only** and safe to run at any time without moving the robot or altering files:

```bash
# 1. Check disk space and memory
df -h / /media/jetauto/* 2>/dev/null && free -h

# 2. Check active ROS 1 nodes and topics
zsh -c 'source ~/.zshrc; rosnode list; rostopic list'

# 3. Check if STM32 serial handle is healthy or "(deleted)"
PID=$(pgrep -f ros_robot_controller_node.py | head -n 1)
ls -l /proc/$PID/fd 2>/dev/null | grep tty
ls -l /dev/rrc /dev/ttyACM* /dev/lidar /dev/ttyUSB* /dev/video* 2>/dev/null

# 4. Verify odometry, IMU, battery, and 6-DOF arm joint telemetry (1 message each)
zsh -c 'source ~/.zshrc; rostopic echo -n 1 /odom; rostopic echo -n 1 /joint_states; rostopic echo -n 1 /ros_robot_controller/battery'
```

If `/proc/$PID/fd` shows `/dev/ttyACM2 (deleted)`, ask the TA for approval to run the scoped node restart:
```bash
# [REQUIRES TA APPROVAL] Restart only the baseboard serial node
zsh -c 'source ~/.zshrc; rosnode kill /ros_robot_controller'
```

---

## 9. What We Need to Repair or Validate Next (In Priority Order)

1. **Milestone 1 — Supervised Arm & Gripper Test (`NOT TESTED`):** Measure the 6-DOF arm's physical reach and gripper pinch force on a single lightweight garment placed at a known, reachable position.
2. **Wrist Camera Stability A/B Test (`REQUIRES APPROVAL`):** Test `/dev/video0` (`usb_cam`) past 90 seconds; if `usb 1-2.1: usb_suspend_both` causes the `SIGABRT` crash, test disabling USB autosuspend (`echo -1 > /sys/module/usbcore/parameters/autosuspend`) with TA permission, or evaluate the top RGB camera (`/dev/video1`).
3. **RPLIDAR Physical Cable Trace (`REQUIRES APPROVAL`):** Trace the RPLIDAR USB cable in Room 412 to identify whether it is `/dev/ttyUSB0` or `/dev/ttyUSB1`, then test `roslaunch rplidar_ros rplidar.launch serial_port:=/dev/ttyUSB0`.
4. **Disk Space Cleanup (`REQUIRES APPROVAL`):** Obtain TA permission to clear ~2.5 GB of stale user caches (`~/.cache/pip`, old `~/.ros/log/*`, duplicate `.vscode-server` builds) so root free space increases from 1.8 GB to ~4.3 GB.

---

## 10. How the Robot Supports Our Clothes-Sorting Proposal

Our latest Team 2 proposal (**Autonomous Clothes Collection, Recognition, and Sorting Using JetAuto Pro**, documented in [clothes-sorting-mobile-manipulation-concept-20261113.md](../clothes-sorting-mobile-manipulation-concept-20261113.md)) targets five stages:
1. **Navigate to clothing pickup locations** (reusing waypoint navigation / marker localization).
2. **Grasp a garment** using the 6-DOF arm and 2-finger gripper.
3. **Classify light/white vs. dark/colored clothing** using an onboard RGB camera.
4. **Deliver the garment** to Basket 1 (Light/White) or Basket 2 (Dark/Colored).
5. **Return home.**

**Staged Demonstration Strategy:** Because arbitrary floor-pile cloth grasping is high-risk and untested, our first deliverable milestone is a **supervised single-garment pickup and release** from a repeatable presentation point, followed by **binary light/dark camera classification**, and finally **multi-point navigation and full loop integration**.

---

## 11. Recommended Reading Order & Detailed Documentation Links

1. **[START-HERE.md](START-HERE.md)** *(this document)* — Overview, safety rules, and status summary.
2. **[slam-mapping-and-camera-streaming-guide.md](slam-mapping-and-camera-streaming-guide.md)** — Exact Nov 19 step-by-step runbook: Wi-Fi IP check, `slam.launch`, browser `web_video_server` dual-camera streaming, Jetson RViz, WASD teleop, and saving maps to `/home/jetauto/team2_ws/maps/`.
3. **[2026-11-14-team-handover.md](2026-11-14-team-handover.md)** — Chronological log of Nov 13–14 plus Nov 19 mapping addendum and next-session lab checklist.
4. **[teleoperation-and-motor-control.md](teleoperation-and-motor-control.md)** — Exact `teleop_key_control.py` source behavior, stopping warnings, and scoped motor recovery.
5. **[audit-review-20261113.md](audit-review-20261113.md)** — Critical review separating confirmed hardware facts from unverified hypotheses.
6. **[../clothes-sorting-mobile-manipulation-concept-20261113.md](../clothes-sorting-mobile-manipulation-concept-20261113.md)** & **[project-readiness.md](project-readiness.md)** — Clothes-sorting architecture, literature references, and staged milestone plan.
7. **Deep-Dive Technical References:**
   - [README.md](README.md) — Documentation hub and architecture map.
   - [troubleshooting-playbook.md](troubleshooting-playbook.md) — Step-by-step field runbook for Yongling 412.
   - [sensors-and-diagnostics.md](sensors-and-diagnostics.md) — RPLIDAR, Orbbec Astra, wrist camera, and STM32 forensics.
   - [hardware-inventory.md](hardware-inventory.md) — Compute, USB tree, servos, and physical inspection checklist.
   - [ros-architecture.md](ros-architecture.md) — Native ROS 1 Melodic vs. Docker ROS 2 Humble comparison.
   - [network-and-ssh.md](network-and-ssh.md) — `hw_wifi.py` state machine, AP fallback, and Micro-USB access.
   - [storage-and-system-health.md](storage-and-system-health.md) — 97–98% disk breakdown and TA-approved cleanup candidates.
   - [existing-software-and-assets.md](existing-software-and-assets.md) — Manufacturer packages, prior student files, and academic integrity rules.
   - [2026-11-13-system-audit.md](2026-11-13-system-audit.md) — Original 14-section baseline audit snapshot.
