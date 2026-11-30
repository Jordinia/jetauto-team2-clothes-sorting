---
id: PB-JETAUTO-PRO-TROUBLESHOOTING-20261113
title: "JetAuto Pro Field Troubleshooting Playbook for Lab Sessions"
type: playbook
created: 2026-11-13
updated: 2026-11-14
verified_at: 2026-11-14T17:15:00+08:00
status: active
course: Robotics
course_code: CSIE5047
semester: 2026-fall
tags: [robotics, jetauto-pro, playbook, troubleshooting, commands, field-guide]
sources:
  - "[[START-HERE|Teammate Quick-Start Guide]]"
  - "[[2026-11-13-system-audit|Master System Audit]]"
  - "[[audit-review-20261113|Independent Audit Review]]"
  - "[[sensors-and-diagnostics|Sensor Diagnostics]]"
  - "[[teleoperation-and-motor-control|Teleoperation and Motor Control Guide]]"
---

# JetAuto Pro Field Troubleshooting Playbook for Lab Sessions

This playbook defines step-by-step diagnostic procedures for Robotics Team 2 during in-lab testing in Yongling Building Room 412. Commands without tags are **read-only diagnostics**. Procedures marked **[REQUIRES TA APPROVAL]** alter runtime state, restart shared drivers, or modify files and must only be executed after confirming with course TAs and verifying physical surroundings.

> [!CAUTION]
> **Never run broad `killall -9` commands** (such as killing all `python` or `python3` processes) on this shared robot. Doing so terminates background system scripts (`hw_wifi.py`, `clear_log.py`) and can disrupt other teams' work. Also remember that **software node restarts are never an emergency stop**—always use the physical power switch on the expansion board to halt unintended motion.

---

## 1. SSH Connection Troubleshooting

### Problem: Cannot connect to `10.104.225.240` over SSH
The IP address `10.104.225.240` was dynamically leased from a mobile hotspot (`10.104.225.176`) during the November 13 session and will change whenever the hotspot or DHCP lease changes.

1. **Check Local Subnet & Ping:** Confirm your laptop is joined to the same Wi-Fi hotspot as the robot, or check the current IP on the robot's 7-inch HDMI screen. Because `/sbin` is missing from default `zsh` `PATH` (`zsh: command not found: ip`), call `/sbin/ip` explicitly:
   ```bash
   /sbin/ip -br addr show wlan0
   # Alternatives: hostname -I  or  /sbin/ifconfig wlan0
   ```
   ```powershell
   Test-NetConnection -ComputerName <CURRENT_ROBOT_IP> -Port 22
   ```
2. **Option A — Micro-USB Virtual Ethernet (Most Reliable in Lab):**
   Plug a Micro-USB data cable from your laptop into the Jetson Nano's Micro-USB OTG port and SSH into the fixed USB gadget IP:
   ```bash
   ssh jetauto@192.168.55.1
   ```
   Once logged in, inspect the active wireless IP:
   ```bash
   /sbin/ip -br addr show wlan0
   ```
3. **Option B — Hiwonder AP Fallback Mode:**
   If the configured hotspot is off, wait 45 seconds after boot for `hw_wifi.py` to broadcast its fallback access point (`HW-<serial>`). Join that Wi-Fi network from your laptop and connect to:
   ```bash
   ssh jetauto@192.168.149.1
   ```

---

## 2. ROS Environment & Shell Sourcing

### Problem: `setup.bash:.:8: no such file or directory: /home/jetauto/setup.sh`
- **Cause:** The host default shell is `zsh`, and hardware profile variables (`LIDAR_TYPE=A1`, `MACHINE_TYPE=JetAutoPro`, `DEPTH_CAMERA_TYPE=AstraProPlus`) are loaded through `/home/jetauto/.zshrc`. Sourcing `setup.bash` inside `zsh` fails due to `$0` path resolution differences, and running plain `bash -c` skips `.zshrc` entirely.
- **Correct Interactive Usage (inside Zsh):**
  ```zsh
  source ~/.zshrc
  ```
- **Correct One-Liner SSH Invocation:**
  ```bash
  ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; rostopic list'"
  ```

---

## 3. Host vs Docker Container Verification

### Problem: Unsure whether your shell is on the Jetson Host (ROS 1) or inside the Docker Container (ROS 2)
Run this read-only check:
```bash
cat /proc/1/cgroup | head -n 3
```
- Output showing `/docker/<container_id>`: **Inside the ROS 2 Humble container (`jetauto`).**
- Output showing `/init.scope` or `systemd`: **On the native Ubuntu 18.04 host (ROS 1 Melodic).**

### Inspecting the ROS 2 Humble Container (Read-Only):
```bash
docker exec -it jetauto /bin/zsh -c "source /home/ubuntu/ros2_ws/install/setup.zsh && ros2 pkg list"
```

---

## 4. Diagnosing RPLIDAR A1 (`/dev/lidar` Missing)

### Background & Confidence Note
On November 13, `/dev/lidar` was absent because `/etc/udev/rules.d/lidar.rules` pins `SYMLINK+="lidar"` to physical USB topology path `1-2.3.4:1.0`, which had no device attached. Two QinHeng CH340 serial converters (`1a86:7523`) were active on `/dev/ttyUSB0` (`1-2.4.4`) and `/dev/ttyUSB1` (`1-2.4.1.1`). Because two identical `1a86:7523` converters exist on the bus, **physical cable tracing is required** before assuming which `/dev/ttyUSB*` port belongs to the RPLIDAR.

### Step 1: Read-Only Port Inspection
```bash
ls -la /dev/lidar /dev/ttyUSB* 2>/dev/null
udevadm info -a -n /dev/ttyUSB0 | grep -E 'KERNELS|idVendor|idProduct' | head -n 12
udevadm info -a -n /dev/ttyUSB1 | grep -E 'KERNELS|idVendor|idProduct' | head -n 12
```

### Step 2: Controlled Port Override Test **[REQUIRES TA APPROVAL]**
After physically tracing the RPLIDAR cable in Room 412 (and obtaining TA permission), test launching `rplidar.launch` against the identified `/dev/ttyUSB*` port without modifying `/etc/udev/rules.d/lidar.rules`:
```bash
zsh -c 'source ~/.zshrc; roslaunch rplidar_ros rplidar.launch serial_port:=/dev/ttyUSB0 serial_baudrate:=115200'
```
If `/dev/ttyUSB0` is not the LiDAR, test `/dev/ttyUSB1`. Do **not** replace `lidar.rules` with a vendor-only match (`1a86:7523`), because both `/dev/ttyUSB0` and `/dev/ttyUSB1` share that vendor/product ID.

### Step 3: Verify Laser Scan Topic (Read-Only)
```bash
rostopic hz /scan_raw
```

---

## 5. Diagnosing Stale STM32 Serial Handles (`/dev/ttyACM* (deleted)`)

### Problem: Base motors, `/ros_robot_controller/imu_raw`, or `/ros_robot_controller/battery` stop responding
When the STM32 controller (`1a86:55d4`) resets on the USB bus, it re-enumerates under a new `/dev/ttyACM*` number while `ros_robot_controller_node.py` stays attached to the old `(deleted)` file descriptor.

### Step 1: Read-Only Descriptor Check
```bash
PID=$(pgrep -f ros_robot_controller_node.py | head -n 1)
echo "PID: $PID"
ls -l /proc/$PID/fd 2>/dev/null | grep tty
ls -l /dev/rrc /dev/ttyACM* 2>/dev/null
```
If the output shows `/dev/ttyACM2 (deleted)` (or any `(deleted)` suffix), the driver handle is stale.

### Step 2: Scoped Node Restart **[REQUIRES TA APPROVAL]**
Request TA approval before restarting shared ROS drivers. Terminate only the `/ros_robot_controller` node:
```bash
zsh -c 'source ~/.zshrc; rosnode kill /ros_robot_controller'
```
If `jetauto_controller.launch` is running with `respawn="true"`, it will respawn `ros_robot_controller_node.py` within 2–3 seconds and bind to the current `/dev/rrc` symlink. If no parent `roslaunch` is active, see Section 9 below.

### Step 3: Verify IMU and Battery Telemetry (Read-Only)
```bash
rostopic echo -n 1 /ros_robot_controller/imu_raw
rostopic echo -n 1 /ros_robot_controller/battery
```

---

## 6. Diagnosing Wrist USB Camera Crash (`SIGABRT`, Exit -6)

### Background & Confidence Note
On November 13, `usb_cam` (`/dev/video0`, `32e6:9005`) started cleanly, logged `unknown control 'focus_auto'`, and aborted with `exit code -6` (`SIGABRT`) around the same time kernel `dmesg` logged `usb 1-2.1: usb_suspend_both: status 0`. Whether USB autosuspend is the sole cause or interacts with V4L2/OpenCV frame handling remains an **unverified hypothesis** until an A/B test is performed.

### Step 1: Read-Only Camera and Kernel Parameter Check
```bash
ls -l /dev/usb_cam /dev/video*
cat /sys/module/usbcore/parameters/autosuspend
dmesg | grep -E "1-2.1|uvcvideo|video0" | tail -n 20
```

### Step 2: Controlled A/B Test **[REQUIRES TA APPROVAL]**
1. First, test launching `usb_cam` alone in a clean terminal to observe whether it stays up past 90 seconds without changing kernel parameters:
   ```bash
   zsh -c 'source ~/.zshrc; roslaunch jetauto_peripherals usb_cam.launch'
   ```
2. If `dmesg` again shows `usb 1-2.1: usb_suspend_both` right before the crash, ask the TA for permission to test disabling USB autosuspend temporarily (resets on reboot):
   ```bash
   sudo sh -c 'echo -1 > /sys/module/usbcore/parameters/autosuspend'
   ```
3. Check frame rate read-only:
   ```bash
   rostopic hz /usb_cam/image_raw
   ```

---

## 7. Diagnosing Low Root Storage (`97%` Full)

### Step 1: Read-Only Disk and Directory Check
```bash
df -h / /media/jetauto/* 2>/dev/null
du -sh ~/.cache/pip ~/.ros/log ~/.vscode-server* ~/.codeium 2>/dev/null
```

### Step 2: Optional Cache Cleanup **[REQUIRES TA APPROVAL]**
Do **not** delete any files without TA approval, and never touch `/home/jetauto/Desktop/team*` or Docker containers. With TA permission, user-level cache directories (`~/.cache/pip`, old `~/.ros/log/*`, or duplicate inactive `.vscode-server` builds) can be reviewed for cleanup as documented in [Storage and System Health](storage-and-system-health.md).

---

## 8. Odometry, Arm Joint States, and TF Verification (Read-Only)

```bash
# Check wheel odometry publishing rate (expected ~50 Hz)
rostopic hz /odom

# Check 6-DOF arm joint state publishing rate (expected ~50 Hz)
rostopic echo -n 1 /joint_states

# Check TF tree between odom, base_footprint, and lidar_frame
rosrun tf tf_echo odom base_footprint
rosrun tf tf_echo base_footprint lidar_frame
```

---

## 9. Supervised Laptop WASD Teleoperation

> [!WARNING]
> **Supervised use only — stopping behavior requires validation.**
> Pressing `w` (`+0.20 m/s`) or `s` (`-0.20 m/s`) latches continuous linear motion. Pressing `s` drives **backward** and does not stop the robot. Use `Ctrl+C` to send a zero-velocity `Twist` message on exit, and keep a spotter next to the physical power switch. Full details: [Teleoperation and Motor Control Guide](teleoperation-and-motor-control.md).

### Step 1: Verify Controller Health (Read-Only)
Confirm `ros_robot_controller_node.py` and `odom_publisher.py` are running and holding a valid `/dev/ttyACM*` descriptor (see Section 5, Step 1).

### Step 2: Start Base Controller If Not Running **[REQUIRES TA APPROVAL]**
If no base controller is active, obtain TA approval and start `jetauto_controller.launch` without killing unrelated processes:
```bash
ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; nohup roslaunch jetauto_controller jetauto_controller.launch > /tmp/jetauto_controller.log 2>&1 &'"
```

### Step 3: Launch Supervised WASD Teleop from Laptop
```bash
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; rosrun jetauto_peripherals teleop_key_control.py'"
```
Press **`Ctrl+C`** to stop the motors and exit cleanly.

---

## 10. Diagnosing Orphaned `rosmaster` / `slam.launch` Auto-Shutdown

### Symptom
1. `teleop_key_control.py` prints `Control Your Robot!` cleanly, but pressing `w`/`a`/`s`/`d` does not move the wheels, and `rostopic info /jetauto_controller/cmd_vel` reports `Subscribers: None` even though `odom_publisher.py` shows in `pgrep`.
2. Or `slam.launch` exits ~15 seconds after startup with `Reason: new node registered with same name` followed by `REQUIRED process [jetauto_odom_publisher-15] has died!`.

### Scoped Recovery (No `killall -9 python`)
1. Close any open `teleop`, `rviz`, `web_video_server`, and `slam.launch` terminals (`Ctrl+C`).
2. Clear only leftover ROS processes (preserving `hw_wifi.py` and OS daemons):
   ```bash
   ssh jetauto@<ROBOT_IP> "pkill -f 'rosmaster|rosout|rplidarNode|ros_robot_controller_node.py|odom_publisher.py|slam_gmapping|usb_cam_node|orbbec_camera_node|web_video_server|rviz|teleop_key_control.py'"
   ```
3. Relaunch `slam.launch` first, then run standalone `web_video_server` (do not relaunch `usb_cam.launch` or `depth_cam.launch` while `slam.launch` is running). See [Manual Gmapping SLAM & Camera Streaming Guide](slam-mapping-and-camera-streaming-guide.md).
