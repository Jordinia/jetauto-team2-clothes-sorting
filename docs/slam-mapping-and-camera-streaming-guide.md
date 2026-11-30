---
id: GUIDE-JETAUTO-PRO-SLAM-STREAM-20261119
title: "Hiwonder JetAuto Pro Manual Gmapping SLAM, Dual Camera Streaming, and WASD Guide"
type: guide
status: verified
created: 2026-11-19
updated: 2026-11-19
course: Robotics
course_code: CSIE5047
semester: 2026-fall
team: 2
tags: [robotics, jetauto-pro, slam, gmapping, lidar, usb-cam, orbbec, web-video-server, teleop]
sources:
  - "[[START-HERE|Teammate Quick-Start Guide]]"
  - "[[README|JetAuto Pro Audit Hub]]"
  - "[[teleoperation-and-motor-control|Teleoperation and Motor Control Guide]]"
  - "[[2026-11-14-team-handover|Session Handover Report & Nov 19 Addendum]]"
---

# Hiwonder JetAuto Pro Manual Gmapping SLAM, Dual Camera Streaming, and WASD Guide

This field runbook documents the verified end-to-end procedure for running manual `slam_gmapping` mapping on the Hiwonder JetAuto Pro while streaming live camera feeds to a laptop browser and driving with laptop WASD controls.

---

## 1. November 19 Verified State (`192.168.0.139`)

During the November 19, 2026 lab session in Yongling Building Room 412, Team 2 verified all subsystems needed for teleoperated floor mapping:

| Subsystem | Observed State on Nov 19 | Measured / Verified Details |
| :--- | :---: | :--- |
| **USB Topology & Symlinks** | `WORKING` | `/dev/lidar -> ttyUSB0` (`1-2.3.4:1.0` matched `lidar.rules`), `/dev/rrc -> ttyACM1`, `/dev/usb_cam -> video0`, Orbbec Astra (`2bc5:050f` & `2bc5:060f` on `1-2.4`). |
| **RPLIDAR A1 (`rplidarNode`)** | `WORKING` | `A1M8`, FW `1.29`, Hardware Rev `7`, Boost mode `8 kHz` / `10.0 Hz`, publishing `/scan_raw` and `/scan`. |
| **Wrist RGB Camera (`/usb_cam`)** | `WORKING` | `640×480` YUYV publishing `/usb_cam/image_raw` at `~22.7 Hz`. |
| **Orbbec Astra Pro Plus (`/depth_cam`)** | `WORKING` | RGB (`640×480`) publishing `/depth_cam/rgb/image_raw` at `~30.1 Hz`; Depth (`640×480`) publishing `/depth_cam/depth/image_raw` at `~30.3 Hz`. |
| **Browser Video Stream (`web_video_server`)** | `WORKING` | Port `8080` serving MJPEG streams cleanly while `slam_gmapping` runs (`~1.5 GB` RAM free of `3,955 MB`). |
| **Floor Mapping & Saved Maps** | `WORKING` | Saved `team2_floor_test.{pgm,yaml}` (`640×416 @ 0.050 m/pix`) and `team2_floor_test2.{pgm,yaml}` to `/home/jetauto/team2_ws/maps/`. |

---

## 2. Step-by-Step Procedure (Wi-Fi to Saved Map)

Ensure the robot sits on a clear floor area with a human spotter positioned next to the physical power toggle switch on the expansion board.

### Step 0: Connect Wi-Fi & Find the Robot IP

1. Configure `/home/jetauto/hiwonder-toolbox/hiwonder_wifi_conf.py` (`HW_WIFI_MODE = 2`, target SSID and key) via Micro-USB (`ssh jetauto@192.168.55.1`) or AP fallback (`192.168.149.1`), then run:
   ```bash
   sudo systemctl restart hw_wifi.service
   ```
2. Default `zsh` `PATH` omits `/sbin`, so `ip` alone fails with `zsh: command not found: ip`. Check the assigned IP with:
   ```bash
   /sbin/ip -br addr show wlan0
   ```
   *(Alternatives: `hostname -I` or `/sbin/ifconfig wlan0`.)*

### Step 1: Stop `start_app_node` & Clear Orphaned ROS Processes

Hiwonder's auto-boot service (`start_app_node`) runs `bringup.launch` on `127.0.0.1:11311`, claiming `/dev/rrc` and port `11311`. Stop it cleanly before starting SLAM (with TA approval):

```bash
ssh -t jetauto@<ROBOT_IP> "sudo systemctl stop start_app_node"
```

If an earlier manual SLAM session did not shut down cleanly, clear only leftover ROS nodes before relaunching (never use broad `killall -9 python python3`, which kills `hw_wifi.py`):

```bash
ssh jetauto@<ROBOT_IP> "pkill -f 'rosmaster|rosout|rplidarNode|ros_robot_controller_node.py|odom_publisher.py|slam_gmapping|usb_cam_node|orbbec_camera_node|web_video_server|rviz|teleop_key_control.py'"
```

### Step 2 (Terminal 1): Start SLAM + Base Controller + LiDAR + Cameras

Open **Terminal 1** on your laptop and launch `slam.launch`:

```bash
ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; roslaunch jetauto_slam slam.launch robot_name:=/ master_name:=/'"
```

Wait ~10 seconds until initialization settles. Notice two critical behaviors verified on November 19:
- `slam.launch` includes `jetauto_robot.launch`, which **already starts `/usb_cam` and `/depth_cam`**. Do **not** run `usb_cam.launch` or `depth_cam.launch` separately after starting `slam.launch`.
- Keep Terminal 1 running until mapping and `map_saver` finish, because it hosts `rosmaster` (`<ROBOT_IP>:11311`).

### Step 3 (Terminal 2): Start `web_video_server` & Open Browser Streams

Open **Terminal 2** on your laptop and start `web_video_server` against the active `rosmaster`:

```bash
ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; rosrun web_video_server web_video_server'"
```

Open any of these URLs in Chrome/Edge on your laptop (`type=mjpeg&quality=50` prevents the multi-second lag caused by `vp8` on ARM):

- **Topic index:** `http://<ROBOT_IP>:8080/`
- **Wrist RGB camera:** `http://<ROBOT_IP>:8080/stream?topic=/usb_cam/image_raw&type=mjpeg&quality=50`
- **Orbbec Astra RGB:** `http://<ROBOT_IP>:8080/stream?topic=/depth_cam/rgb/image_raw&type=mjpeg&quality=50`
- **Orbbec Astra Depth:** `http://<ROBOT_IP>:8080/stream?topic=/depth_cam/depth/image_raw&type=mjpeg&quality=50`

> [!NOTE]
> All USB 2.0 devices (wrist camera, Orbbec Astra, RPLIDAR, STM32) share a single `480 Mbps` root hub (`Bus 01.Port 1`). Keep only the stream(s) you need open so USB 2.0 bandwidth stays clear.

### Step 4 (Terminal 3 — Optional): View Live Map in RViz on the Jetson Screen

To display the live `slam_gmapping` map on the robot's rear 7-inch HDMI screen, open **Terminal 3** and run:

```bash
ssh jetauto@<ROBOT_IP> "zsh -c 'export DISPLAY=:0; source ~/.zshrc; roscd jetauto_slam/rviz; rviz -d gmapping_desktop.rviz'"
```

Run only **one** `rviz` instance at a time; a single desktop `rviz` process consumes ~35% CPU on the Jetson Nano.

### Step 5 (Terminal 4): Drive Manually via Laptop WASD

Open **Terminal 4** with `-t` (required for `termios` raw keyboard capture):

```bash
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; rosrun jetauto_peripherals teleop_key_control.py'"
```

> [!CAUTION]
> **Supervised use only — `w` and `s` latch velocity.** Releasing `w` (`+0.20 m/s`) or `s` (`-0.20 m/s`) zeros angular velocity only; linear velocity stays active. Pressing `s` drives **backward** rather than stopping. Tap `a` or `d` to zero linear velocity while turning, or press **`Ctrl+C`** to publish a zero `Twist` and exit. Keep a spotter at the physical power switch at all times.

### Step 6 (Terminal 5): Save the Map to `/home/jetauto/team2_ws/maps/`

While `slam.launch` (Terminal 1) is still running, open **Terminal 5** and save the occupancy grid into Team 2's dedicated folder:

```bash
ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; rosrun map_server map_saver -f /home/jetauto/team2_ws/maps/<map_name>'"
```

Wait for `Writing map occupancy data ... Done`. Then shut down cleanly by pressing `Ctrl+C` in Teleop (Terminal 4), RViz (Terminal 3), `web_video_server` (Terminal 2), and `slam.launch` (Terminal 1). *(Optional: restore auto-boot with `ssh -t jetauto@<ROBOT_IP> "sudo systemctl start start_app_node"`.)*

### Step 7: Download & Inspect Maps on Your Laptop (PNG & WSL RViz2)

Copy saved maps to Windows PowerShell:

```powershell
scp jetauto@<ROBOT_IP>:/home/jetauto/team2_ws/maps/<map_name>.* .
```

1. **Quick PNG conversion (Python Pillow):**
   ```powershell
   python -c "from PIL import Image; Image.open('<map_name>.pgm').save('<map_name>.png')"
   ```
2. **Viewing in WSL Ubuntu 24.04 (`rviz2`) when `nav2_map_server` is absent:**
   - Update line 1 of `<map_name>.yaml` (`sed -i 's|^image: .*|image: <map_name>.pgm|' <map_name>.yaml`) if it references a Jetson path.
   - Publish `nav_msgs/msg/OccupancyGrid` on `/map` with `TRANSIENT_LOCAL` QoS from `rclpy`, then open `rviz2`, set **Fixed Frame** to `map`, add **Map** with Topic `/map` (and **Durability Policy** `Transient Local`).

---

## 3. Common Failure Modes During Mapping

| Symptom | Root Cause | Recovery |
| :--- | :--- | :--- |
| **`teleop_key_control.py` prints controls, but wheels do not move** | `odom_publisher` / `ros_robot_controller` are running under an orphaned `rosmaster` (`/jetauto_controller/cmd_vel` shows `Subscribers: None`) or hold a `(deleted)` `/dev/ttyACM*` fd. | Close all terminals, run the scoped `pkill -f` cleanup in Step 1, then start `slam.launch` first. |
| **`slam.launch` exits ~15 s after startup (`REQUIRED process [jetauto_odom_publisher-15] has died!`)** | Duplicate `slam.launch` session caused `Reason: new node registered with same name`; the old `rosmaster` exited, breaking `192.168.0.139:11311`. Not a disk-full failure. | Run the scoped `pkill -f` cleanup in Step 1 so zero stale ROS nodes remain, then launch a single `slam.launch`. |
| **`http://<ROBOT_IP>:8080` refuses connection** | `web_video_server` is stopped (`NO_8080`) or was attached to an earlier dead `rosmaster`. | Confirm `slam.launch` is running, then run `rosrun web_video_server web_video_server` in Terminal 2. |
| **Browser `/astra_cam/...` shows nothing during manual SLAM** | Manual `depth_cam.launch` (and `slam.launch`) publishes under `/depth_cam/rgb/image_raw` and `/depth_cam/depth/image_raw`, whereas `start_app_node` uses `/astra_cam/...`. | Use `topic=/depth_cam/rgb/image_raw` in the `web_video_server` URL during manual SLAM. |
