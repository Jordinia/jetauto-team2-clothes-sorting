---
id: GUIDE-JETAUTO-PRO-ARM-WASD-DATASET-20261123
title: "Hiwonder JetAuto Pro Lab Runbook — Dual Cameras, Dataset Recording, Arm Grip, and Safe WASD"
type: guide
status: ready-for-lab-test
created: 2026-11-22
updated: 2026-11-23
course: Robotics
course_code: CSIE5047
semester: 2026-fall
team: 2
tags: [robotics, jetauto-pro, arm, gripper, wasd, dataset, usb-cam, orbbec, web-video-server]
sources:
  - "[[START-HERE|Teammate Quick-Start Guide]]"
  - "[[slam-mapping-and-camera-streaming-guide|Manual SLAM & Camera Streaming Guide]]"
  - "[[teleoperation-and-motor-control|Teleoperation and Motor Control Guide]]"
  - "[[2026-11-14-team-handover|Session Handover Report & Nov 19 Addendum]]"
---

# JetAuto Pro Lab Runbook — Dual Cameras, Dataset Recording, Arm Grip, and Safe WASD

This field checklist covers tomorrow's lab session in **Yongling Building 4F, Room 412**: starting both the **Orbbec Astra Pro Plus** and **arm wrist USB camera**, capturing a labeled image dataset on your laptop without filling the Jetson's 98%-full disk, and manually running the full **start → arm down → grip → arm up → WASD drive → arm down → gripper off** sequence.

> [!CAUTION]
> **Physical safety and shared-robot rules:**
> - Keep one teammate next to the physical power toggle switch on the expansion board during all wheel and arm movements.
> - Stop `start_app_node` and clear stale ROS nodes before launching. Never run `killall -9 python`, which kills `hw_wifi.py`.
> - Local scripts for deployment live in `D:\JOB\NTU\Projects\Class\Robotics\team2_clothes_sorting\`.

---

## Phase 1: Connect and Start Both Cameras + Base + Arm (`Terminal 1` & `Terminal 2`)

### 1.1 Find the Robot IP (`wlan0`)
Join the same lab Wi-Fi as the robot (or plug in the Micro-USB OTG cable at `192.168.55.1`). Because `/sbin` is omitted from default `zsh` `PATH`, check the wireless IP with `/sbin/ip`:

```bash
ssh jetauto@<ROBOT_IP> "/sbin/ip -br addr show wlan0; df -h /"
```

### 1.2 Deploy the Team 2 & CV Dataset Scripts (One Time per Session)
From Windows PowerShell inside `D:\JOB\NTU\Projects\Class\Robotics\team2_clothes_sorting\`:

```powershell
ssh jetauto@<ROBOT_IP> "mkdir -p /home/jetauto/team2_ws/scripts /home/jetauto/team2_ws/dataset"
scp capture_frames.py jetauto@<ROBOT_IP>:~/capture_frames.py
scp team2_manual_arm_wasd.py team2_clothes_sorter.py team2_floor_grid_calibration.py jetauto@<ROBOT_IP>:/home/jetauto/team2_ws/scripts/
```

Verify the SD card (`/media/jetauto/*`) is mounted and writable (`~7.8 GB` free) so `capture_frames.py` does not fall back to the 98%-full root partition (`/`):

```bash
ssh jetauto@<ROBOT_IP> "df -h / /media/jetauto/*"
```

### 1.3 Clean Up `start_app_node` and Orphaned ROS Processes
`start_app_node` occupies port `8080` (`web_video_server`), `/usb_cam`, and `/astra_cam`. Stop it cleanly before starting manual nodes:

```bash
ssh -t jetauto@<ROBOT_IP> "sudo systemctl stop start_app_node"
ssh jetauto@<ROBOT_IP> "pkill -f '[r]oslaunch|[r]osmaster|[r]osout|[r]plidarNode|[r]os_robot_controller_node.py|[o]dom_publisher.py|[s]lam_gmapping|[u]sb_cam_node|[i]mage_proc|[o]rbbec_camera_node|[w]eb_video_server|[r]viz|[t]eleop_key_control.py|[c]ontroller_manager.py|[j]oint_state_publisher.py|[e]kf_localization_node|[s]can_to_scan_filter_chain|[j]oystick_control.py|[r]obot_state_publisher|[i]nit_pose.py|[t]eam2_' || true"
```

### 1.4 Terminal 1 — Start Base, 6-DOF Arm, LiDAR, Wrist USB Cam, and Orbbec Camera
`slam.launch` includes `jetauto_robot.launch`, which starts `/ros_robot_controller`, `/hiwonder_servo_manager`, `/usb_cam/image_raw`, and `/depth_cam/rgb/image_raw` together without node collisions (`-t` is required so `Ctrl+C` terminates remote `roslaunch` instead of orphaning ROS nodes):

```bash
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; roslaunch jetauto_slam slam.launch robot_name:=/ master_name:=/'"
```

Wait ~10 seconds until servo initialization and camera streams settle.

*(Alternative if you want stationary arm + cameras **without** SLAM/LiDAR: run `roslaunch jetauto_controller jetauto_controller.launch`, `roslaunch jetauto_peripherals usb_cam.launch`, and `roslaunch jetauto_peripherals depth_cam.launch` in separate terminals instead of `slam.launch`.)*

### 1.5 Terminal 2 — Start `web_video_server` and View Both Cameras
```bash
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; rosrun web_video_server web_video_server'"
```

Verify both streams in Chrome/Edge (MJPEG `quality=50` avoids VP8 ARM lag and respects the shared `480 Mbps` USB 2.0 hub):
- **Topic index:** `http://<ROBOT_IP>:8080/`
- **Arm wrist USB camera:** `http://<ROBOT_IP>:8080/stream?topic=/usb_cam/image_raw&type=mjpeg&quality=50`
- **Orbbec RGB camera:** `http://<ROBOT_IP>:8080/stream?topic=/depth_cam/rgb/image_raw&type=mjpeg&quality=50`
- **Orbbec Depth (only when needed):** `http://<ROBOT_IP>:8080/stream?topic=/depth_cam/depth/image_raw&type=mjpeg&quality=50`

---

## Phase 2: Record Camera Streams & JC's Computer Vision Dataset (`capture_frames.py`)

### Why JC's Three Dataset Captures Work Together
JC's script `~/capture_frames.py` writes directly to `/media/jetauto/<SD_UUID>/garment_dataset/<tag>_<timestamp>/` (stopping automatically if free space drops below `500 MB`), records `color_%06d.jpg` (JPEG quality 95), optional `depth_%06d.png` (`uint16` mm when `--depth` is passed), `stamps.csv`, `session.json`, and `camera_info_*.json` (`K`, `D`, `R`, `P` intrinsics).

Because **Task 3 requires moving the arm out of camera view** after placing tape marks on the floor, capture all three tasks with the **chassis-fixed Orbbec Astra Pro Plus** (`/depth_cam/rgb/image_raw` + `/depth_cam/depth/image_raw`), whose camera-to-base extrinsic matrix stays fixed when the arm moves:
1. **Task 1 (`empty_floor`, ~20 frames):** Builds the static background model of Yongling 412 floor tiles for background subtraction.
2. **Task 2 (clothes on floor, ~150 frames):** Provides training/evaluation data across fabric classes (white, black, jeans, printed shirt), deformation (flat vs. crumpled), and range (near vs. far).
3. **Task 3 (`tape_marks`, 6–9 floor points + arm `(x, y)` coordinates):** Pairs pixel coordinates `(u, v)` of numbered tape marks (captured with the arm out of view) with physical arm Forward-Kinematics `(x, y)` meters to solve the ground-plane homography `H: (u, v) -> (x, y)` (plus 3D camera-to-arm alignment from depth).

### Step 2.1: List Active Camera Topics (`capture_frames.py --list`)
With `slam.launch` running in Terminal 1, run in **Terminal 3**:

```bash
ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python ~/capture_frames.py --list'"
```

Confirm you see `/depth_cam/rgb/image_raw`, `/depth_cam/depth/image_raw`, and `/usb_cam/image_raw` alongside their `camera_info` topics.

### Step 2.2: Capture Task 1 — Empty Floor (~20 Frames)
Clear the floor in front of the robot and move the arm out of view (`--out-view`) if desired, then capture 20 frames (auto-stops after `--max 20`):

```bash
ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python ~/capture_frames.py --color /depth_cam/rgb/image_raw --depth /depth_cam/depth/image_raw --tag empty_floor --rate 1 --max 20 --note \"empty room 412 floor baseline\"'"
```

*(Optional wrist-cam baseline: `python ~/capture_frames.py --color /usb_cam/image_raw --tag empty_floor_wrist --rate 1 --max 20`.)*

### Step 2.3: Capture Task 2 — Clothes on Floor (~150 Frames Across 4 Categories)
Run four ~40-frame batches (`~160` total frames). Between frames, vary **flat vs. crumpled** and **near (`~20 cm`) vs. far (`~45–60 cm`)**:

1. **White garment (~40 frames):**
   ```bash
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python ~/capture_frames.py --color /depth_cam/rgb/image_raw --depth /depth_cam/depth/image_raw --tag white_cloth --rate 1 --max 40 --note \"white flat/crumpled near/far\"'"
   ```
2. **Black garment (~40 frames):**
   ```bash
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python ~/capture_frames.py --color /depth_cam/rgb/image_raw --depth /depth_cam/depth/image_raw --tag black_cloth --rate 1 --max 40 --note \"black flat/crumpled near/far\"'"
   ```
3. **Jeans (~40 frames):**
   ```bash
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python ~/capture_frames.py --color /depth_cam/rgb/image_raw --depth /depth_cam/depth/image_raw --tag jeans --rate 1 --max 40 --note \"jeans flat/crumpled near/far\"'"
   ```
4. **Printed shirt (~40 frames):**
   ```bash
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python ~/capture_frames.py --color /depth_cam/rgb/image_raw --depth /depth_cam/depth/image_raw --tag printed_shirt --rate 1 --max 40 --note \"printed shirt flat/crumpled near/far\"'"
   ```

*(Optional continuous wrist-camera dataset on your laptop using 0 MB on the Jetson: run `& "D:\JOB\NTU\Projects\Class\Robotics\.tmp\team2-python\python.exe" laptop_dataset_recorder.py --ip <ROBOT_IP> --label light --camera both --fps 2` from PowerShell while `web_video_server` is open in Terminal 2.)*

### Step 2.4: Capture Task 3 — 6 to 9 Gripper Floor Tape Marks + Arm `(x, y)` Table
Keep the robot wheels stationary throughout Task 3 so the floor-to-camera pose never shifts!

1. **Run the 9-point gripper calibration helper in Terminal 3 (`ssh -t`):**
   ```bash
   ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_floor_grid_calibration.py'"
   ```
2. **At each point (`P1` through `P9`):**
   - Use `w` / `s` (height `±0.5 cm`), `i` / `k` (forward/back `±1 cm`), `j` / `l` (left/right `±1 cm`), and `q` / `e` (wrist pitch) until the closed gripper tip (`ID 10 = 680`) **barely touches the floor tile**.
   - Place a piece of masking tape directly under the gripper tip and write its point number (`1`–`9`) visibly on the tape.
   - Press **`ENTER`** to record the arm's Forward-Kinematics `(x_m, y_m, z_m)` and servo pulses `[id1..id5]` to `tape_marks_xy_<timestamp>.csv/.json` on the SD card, then advance automatically to the next point.
3. **Move arm out of Orbbec view (`o` key after `P9`, or run manually):**
   ```bash
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_floor_grid_calibration.py --out-view'"
   ```
4. **Capture the tape-mark calibration images (arm out of view, robot still stationary):**
   ```bash
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python ~/capture_frames.py --color /depth_cam/rgb/image_raw --depth /depth_cam/depth/image_raw --tag tape_marks --rate 1 --max 10 --note \"9 floor tape marks with arm out of view\"'"
   ```
5. **Copy the complete SD-card dataset and `tape_marks_xy_*.csv` back to your laptop:**
   ```powershell
   scp -O -r "jetauto@<ROBOT_IP>:/media/jetauto/5481d751-9ab2-4800-a945-1ca5cf91af152/garment_dataset" "D:\JOB\NTU\Projects\Class\Robotics\team2_clothes_sorting\garment_dataset"
   ```
   *(Pass `-O` or use the exact SD UUID path above on Windows OpenSSH 9.5+ because SFTP mode does not expand `*` wildcards.)*

### Alternative Laptop-Only Capture Methods (`laptop_dataset_recorder.py`, `curl.exe`, `ffmpeg`)
- **Dual-stream HTTP recorder on laptop:** `& "D:\JOB\NTU\Projects\Class\Robotics\.tmp\team2-python\python.exe" laptop_dataset_recorder.py --ip <ROBOT_IP> --label light --camera both --fps 2`
- **Single JPEG snapshot from PowerShell:**
  ```powershell
  curl.exe -s "http://<ROBOT_IP>:8080/snapshot?topic=/usb_cam/image_raw" -o usb_cam_test.jpg
  curl.exe -s "http://<ROBOT_IP>:8080/snapshot?topic=/depth_cam/rgb/image_raw" -o orbbec_rgb_test.jpg
  ```
- **Continuous `.mp4` clip on laptop (if `ffmpeg` is installed):**
  ```bash
  ffmpeg -f mjpeg -i "http://<ROBOT_IP>:8080/stream?topic=/usb_cam/image_raw&type=mjpeg&quality=85" -c:v libx264 -pix_fmt yuv420p usb_cam_dataset.mp4
  ```

---

## Phase 3: Manual Sequence — Start → Arm Down → Grip → Arm Up → WASD → Arm Down → Gripper Off

### Option A: Interactive Keyboard Controller (Recommended)
Run `team2_manual_arm_wasd.py` in **Terminal 3** with `ssh -t` (required for raw keyboard capture):

```bash
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_manual_arm_wasd.py'"
```

Execute your exact test sequence with single keypresses:

| Step | Physical Action | Key to Press | Servo / Topic Effect |
| :---: | :--- | :---: | :--- |
| **1** | **Normal / Compact Center (Unblocked Orbbec)** | **`0`** or **`h`** | `IDs [1,2,3,4,5] = [500, 700, 15, 290, 500]` (wider wrist-cam view), keeping forward Orbbec camera clear |
| **2** | **1-Button Take & Carry Right** | **`t`** | Center (`500`) -> Stretched Far (`[173,307,395,500]`) -> Grip (`700`) -> High Forward (`[375,435,575,500]`) -> Rotate Right (`150`) |
| **3** | **Manual Pick Steps (Optional)** | **`2`** (or **`4`**) -> **`g`** -> **`1`** -> **`e`** | `2` (`+19.7cm`) / `4` (`+22.7cm`) / `5` (close); `6` (max fwd horiz `+30.9cm`); `g` closes to `700` (`[`/`]` `±20`); `1` lifts high (`z=58.3cm`); `3` max height (`z=62.9cm`); `q`/`c`/`e` Left/Center/Right |
| **4** | **Drive Robot Manually (WASD)** | **`w`/`a`/`s`/`d`** then **`SPACE`** | Moves base (`0.18 m/s`, `0.45 rad/s`) with cloth held safely to the side; **`SPACE` or `x` stops wheels** |
| **5** | **1-Button Return Center & Basket Drop** | **`y`** | Base to center (`500`, high `grip=700`) -> Stretch max fwd (`[160,500,500,500]`, `+30.4cm`) -> Open (`200`) -> Compact center (`0`) |
| **6** | **Manual Fine-Tune / Release** | **`u`/`j`**, **`i`/`k`**, **`o`/`l`**, **`f`** (`r`) | `u/j` (J2 `±25`), `i/k` (J3 `±25`), `o/l` (J4 `±25`); `f`/`r` opens gripper (`200`) |
| **7** | **Capture Dataset Pair / Exit** | **`p`** / **`Ctrl+C`** | `p` saves both camera frames; `Ctrl+C` publishes zero `Twist` and exits |

### Option B: Standalone Basket Return-and-Drop Simulator & CLI Actions (Terminal 3)
1. **Simulate Returning & Dropping into Front Basket (`team2_return_and_drop_basket.py`):**
   Runs: optional pre-drop turn/drive -> base center (`500`, high) -> stretch max forward (`+30.4 cm` `basket` default, or `full-horiz` `+30.9 cm`) -> gripper open (`200`) -> compact center (`0`):
   ```bash
   # Arm-only return center + stretch forward + open + compact (from right-carry pose)
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_return_and_drop_basket.py'"
   # With timed forward drive toward the basket (e.g., 2.0s at 0.18 m/s) before stretching forward
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_return_and_drop_basket.py --drive-forward-sec 2.0 --stretch-preset full-horiz'"
   ```
2. **1-Button Take & Carry Right / Drop & Reset (`team2_manual_arm_wasd.py`):**
   ```bash
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_manual_arm_wasd.py --action take'"
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_manual_arm_wasd.py --action drop_reset'"
   ```
3. **Individual Step Commands:**
   ```bash
   # Compact Normal Center (Open Gripper)
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_manual_arm_wasd.py --action home'"
   # Stretched Far Down (down, down_far, or down_close)
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_manual_arm_wasd.py --action down'"
   # Grip (default pulse 700, fully closed)
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_manual_arm_wasd.py --action grip --grip-pulse 700'"
   # Lift High Forward (up or up_max)
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_manual_arm_wasd.py --action up --grip-pulse 700'"
   # Interactive WASD Drive (Ctrl+C exits cleanly)
   ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_manual_arm_wasd.py'"
   # Gripper Off (Release)
   ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_manual_arm_wasd.py --action release'"
   ```

---

## Phase 4: Clean Shutdown After Testing

1. Press `Ctrl+C` in Terminal 3 (`team2_manual_arm_wasd.py`), Terminal 2 (`web_video_server`), and Terminal 1 (`slam.launch`).
2. Verify no leftover nodes remain before leaving Room 412, or restore Hiwonder's default service if requested by TAs:
   ```bash
   ssh -t jetauto@<ROBOT_IP> "sudo systemctl start start_app_node"
   ```
