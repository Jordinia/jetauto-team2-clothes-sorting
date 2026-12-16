# Teammate Step-by-Step Guide: Running JetAuto Pro (Hotspot -> Auto Map, Patrol & Pick)

Use this guide to connect to the robot over the lab hotspot, verify sensors, launch autonomous mapping + patrolling + garment pickup, watch live camera & map streams, or drive manually.

---

## Step 1: Connect to the Lab Wi-Fi Hotspot

Connect your laptop (and confirm the JetAuto Pro is on the same Wi-Fi) to the lab hotspot:

- **Wi-Fi Name (SSID):** `robot_413`
- **Password:** `tensorflow_good`

**Why:** Your laptop and the JetAuto's Jetson Nano must share the `robot_413` subnet so SSH, `web_video_server` (`:8080`), and `rosbridge` (`:9090`) can reach each other.

---

## Step 2: Find the JetAuto IP Address

DHCP assigns a fresh IP when the robot joins `robot_413`. Find `<ROBOT_IP>` using one of these methods:

1. **Read the hotspot / router client list** (or Windows **Settings -> Network -> Mobile hotspot** if your laptop hosts `robot_413`) and look for hostname `jetauto_1`.
2. **Look at the rear 7-inch touchscreen** on the JetAuto (`ROS_HOSTNAME` / Wi-Fi widget shows the current `wlan0` IP).
3. **Resolve hostname from PowerShell:**
   ```powershell
   ping jetauto_1
   ```
   **Why:** Checks mDNS/local DNS resolution on `robot_413` and prints the IPv4 address if router DNS forwards local hostnames.
4. **USB-cable fallback (if Wi-Fi IP is unknown):** Plug the Micro-USB cable from your laptop into the Jetson OTG port (`192.168.55.1`) and query `wlan0`:
   ```powershell
   ssh jetauto@192.168.55.1 "/sbin/ip -br addr show wlan0"
   ```
   **Why:** Connects over USB ethernet so you can read the `wlan0` Wi-Fi IP directly. Use `/sbin/ip` because the Jetson's default shell omits `/sbin` from `PATH`.

Set `$IP` once in PowerShell so every command below works without retyping it:

```powershell
$IP = "10.29.174.240"   # Replace with the IP you found above
```

---

## Step 3: Clone / Pull This Repo & Open PowerShell in the Folder

```powershell
cd D:\JOB\NTU\Projects\Class\Robotics\team2_clothes_sorting
git pull origin main
```

**Why:** Ensures your laptop has the latest `run_lab_demo.ps1`, `team2_mission.py`, and RViz2 config (`rviz/jetauto_slam_ros2.rviz`).

---

## Step 3b (One Time): Build the YOLO Garment Engine on the Jetson

The garment model is `models/garment_v2.onnx` (YOLOv5s, 1 class `garment`, 480x640 input). The Jetson must build its own TensorRT engine from it once. After that, `team2_mission.py` loads `/home/jetauto/team2_ws/garment.engine` automatically and only accepts colour blobs inside YOLO garment boxes.

```powershell
scp models/garment_v2.onnx jetauto@${IP}:/home/jetauto/team2_ws/
ssh -t jetauto@$IP "/usr/src/tensorrt/bin/trtexec --onnx=/home/jetauto/team2_ws/garment_v2.onnx --saveEngine=/home/jetauto/team2_ws/garment.engine --fp16 --workspace=1024"
```

**Why:** The engine is GPU-specific, so it cannot be built on a laptop. The build takes about 5–15 min and must end with `&&&& PASSED`.

Then deploy with `-Deploy` (Step 4). At mission start the terminal must print:

```text
[YOLO] garment gate ON: /home/jetauto/team2_ws/garment.engine (NN ms/frame)
```

- `OFF (no engine ...)`: the engine file is missing; detection is colour-only (old behaviour).
- Crash on `import pycuda` / `import tensorrt`, or garments flicker out: fall back to colour-only by renaming the engine, then tell JC:
  `ssh jetauto@$IP "mv ~/team2_ws/garment.engine ~/team2_ws/garment.engine.off"`
- `YOLO_CONF = 0.4` in `scripts/team2_garment_pick.py`: raise it if non-garments get boxed, lower it if garments flicker out.

---

## Step 4 (Fastest): Launch Everything with One Script (`run_lab_demo.ps1`)

Keep the arena floor empty until **`[AUTO] Phase 3: Entering looping patrol`** appears in the terminal, then toss clothes into the arena.

### First Run After Pulling Code (`-Deploy`)

```powershell
.\run_lab_demo.ps1 -RobotIp $IP -Deploy
```

**Why:** Does all five setup actions automatically:
1. Stops the factory auto-start service (`start_app_node`), disables USB autosuspend, and verifies `/dev/lidar`, `/dev/rrc`, and `/dev/usb_cam`.
2. Uploads the latest Python scripts and `team2_autonomous_mission` package via `scp`, runs `catkin_make`, and runs `--self-check` on the Jetson.
3. Opens a second window launching WSL2 `rviz2` + `tools/wsl2_slam_rviz2_bridge.py` (`PatrolPath` green, `ActivePlan` cyan, `/map`, `/scan`, `/tf`, `/odom`).
4. Waits until TCP port `8080` responds and opens `http://<ROBOT_IP>:8080/stream_viewer?topic=/team2_mission/image_result` in your browser.
5. Starts `team2_mission.py auto arena_dec2 --rosbridge` in the current terminal (guard-pulls away from any starting wall, calibrates cameras on open floor, maps with `explore_lite`, loops patrol, picks clothes, delivers to home, drops, and resumes patrolling).

### Subsequent Runs (Code Already Deployed)

```powershell
.\run_lab_demo.ps1 -RobotIp $IP
```

**Why:** Skips `scp` and `catkin_make` while still stopping `start_app_node`, opening RViz2 + browser stream, and starting the mission.

### Second-Terminal Controls While Running

```powershell
.\run_lab_demo.ps1 -RobotIp $IP -FinishMap
```
**Why:** Stops `explore_lite` early, saves the current map, and jumps straight to Phase 3 patrol.

```powershell
.\run_lab_demo.ps1 -RobotIp $IP -ViewersOnly
```
**Why:** Reopens the browser video tab and WSL2 RViz2 window without restarting the mission on the robot.

```powershell
.\run_lab_demo.ps1 -RobotIp $IP -Stop
```
**Why:** Sends `SIGINT` to the active `team2_mission.py` process so `move_base` cancels, wheels publish zero velocity, and nodes shut down cleanly.

---

## Step 5 (Manual Alternative): Every Command Explained One by One

Run these manually in separate terminals if you want full control over each stage instead of `run_lab_demo.ps1`.

### 5.1 Pre-Flight Hardware & Service Check

```powershell
ssh -t jetauto@$IP "sudo systemctl stop start_app_node && echo on | sudo tee /sys/bus/usb/devices/1-2*/power/control >/dev/null && ls -l /dev/rrc /dev/usb_cam /dev/lidar /dev/ttyUSB*"
```

**Why:**
- `sudo systemctl stop start_app_node`: Stops Hiwonder's factory phone-app bring-up, which otherwise holds `/dev/rrc` and port `8080` and blocks SLAM.
- `echo on | sudo tee /sys/bus/usb/devices/1-2*/power/control`: Prevents Jetson USB autosuspend from resetting the USB hub under motor load.
- `ls -l ...`: Verifies the STM32 base (`/dev/rrc`), wrist cam (`/dev/usb_cam`), and LiDAR (`/dev/lidar`) symlinks exist before launching ROS.

If `/dev/lidar` is missing, relink it after checking USB ports:

```powershell
ssh -t jetauto@$IP "sudo ln -sf /dev/ttyUSB0 /dev/lidar"
```

**Why:** Pins `/dev/lidar` to the CH340 serial port so `rplidarNode` does not fail with error `80008004`.

### 5.2 Confirm No Leftover ROS Master Is Running

```powershell
ssh jetauto@$IP "zsh -c 'source ~/.zshrc; rosnode list 2>&1'"
```

**Why:** Expect **`ERROR: Unable to communicate with master!`**. Because `team2_mission.py` launches `jetauto_robot.launch` itself, launching while an old ROS master exists creates duplicate nodes and serial conflicts. (Remember `source ~/.zshrc` — Jetson `.zshrc` sets `ROS_MASTER_URI`, `ROS_HOSTNAME`, and workspace paths.)

### 5.3 Upload Code, Build `~/team2_ws`, and Run Offline Checks

```powershell
scp scripts/team2_garment_pick.py scripts/team2_garment_macro_backup.py scripts/team2_manual_arm_wasd.py scripts/team2_return_and_drop_basket.py jetauto@${IP}:/home/jetauto/team2_ws/scripts/
scp -r team2_autonomous_mission jetauto@${IP}:/home/jetauto/team2_ws/src/
ssh -t jetauto@$IP "zsh -c 'source ~/.zshrc; chmod +x ~/team2_ws/scripts/*.py ~/team2_ws/src/team2_autonomous_mission/scripts/team2_mission.py; cd ~/team2_ws && catkin_make && python3 ~/team2_ws/scripts/team2_garment_pick.py --self-check && python3 ~/team2_ws/src/team2_autonomous_mission/scripts/team2_mission.py --self-check'"
```

**Why:** Syncs local edits to the Jetson, ensures Python files are executable (`rosrun` ignores non-executable scripts), compiles the `team2_autonomous_mission` Catkin overlay, and checks Python 3.6 syntax + vision + launch configs offline.

### 5.4 Run the Autonomous Mission (`Terminal 1`)

```powershell
ssh -t jetauto@$IP "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py auto arena_dec2 --rosbridge'"
```

**Why:**
- `source ~/team2_ws/devel/setup.zsh`: Exposes our custom `team2_autonomous_mission` package alongside Hiwonder's workspace.
- `auto arena_dec2`: Runs guarded pull-out from any starting wall -> floor LAB calibration -> `explore_lite` mapping -> saves `~/.ros/team2_mission/arena_dec2.{yaml,pgm}` -> looping serpentine patrol (`0.30 m` clearance, `0.10 m` wall margin) -> garment pick -> return & drop at `(0, 0, 0)` (or safe home pose) -> resume patrol.
- `--rosbridge`: Opens port `9090` for WSL2 RViz2.
- *(Tip)* If someone collects dropped clothes by hand from home base between rounds, append `--drop-zone-radius 0` so the robot never skips clothes tossed back near `(0, 0)`.

### 5.5 Watch Live Camera & Detection Overlay (`Browser`)

Open in Chrome/Edge once Terminal 1 prints `[MISSION] Overlay stream`:

```text
http://<ROBOT_IP>:8080/stream_viewer?topic=/team2_mission/image_result
```

**Why:** Shows side-by-side Orbbec + wrist views with green detection boxes, magenta settle crosshairs, and orange false-positive rejection tags (`no-depth`, `attached`, `tall`, `below`, `out-map`, `drop-zone`).

### 5.6 Watch Live Map, Scan & Patrol Paths (`Terminal 2 — WSL2`)

```powershell
wsl -d Ubuntu-24.04 -- bash -lc "source /opt/ros/jazzy/setup.bash; python3 /mnt/d/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/tools/wsl2_slam_rviz2_bridge.py --ip $IP & BRIDGE_PID=\$!; trap 'kill \$BRIDGE_PID 2>/dev/null || true' EXIT; rviz2 -d /mnt/d/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/rviz/jetauto_slam_ros2.rviz"
```

**Why:** Connects to `rosbridge` (`ws://<IP>:9090`), converts ROS 1 messages (`/map`, `/scan`, `/tf`, `/odom`, `/team2_mission/patrol_path`, `/move_base/GlobalPlanner/plan`) to ROS 2 Jazzy topics inside WSL2, and displays green patrol coverage + cyan active plans in RViz2 without needing native ROS 1 on Windows.

---

## Step 6: Manual Mode Commands (Driving + Arm Macros Without Auto-Nav)

Use this when testing hardware or recording images manually (stop `team2_mission.py` first):

1. **Terminal 1 (Sensors, SLAM & Motors):**
   ```powershell
   ssh -t jetauto@$IP "zsh -c 'source ~/.zshrc; roslaunch jetauto_slam slam.launch robot_name:=/ master_name:=/ use_joy:=false'"
   ```
   **Why:** Starts chassis motors, 7 arm servos, LiDAR, `usb_cam`, `depth_cam`, and `gmapping` together with no topic collisions.
2. **Terminal 2 (Browser Video Server):**
   ```powershell
   ssh -t jetauto@$IP "zsh -c 'source ~/.zshrc; rosrun web_video_server web_video_server'"
   ```
   **Why:** Serves MJPEG streams on `:8080` (open `http://<IP>:8080/stream?topic=/usb_cam/image_raw&type=mjpeg&quality=50` or `/depth_cam/rgb/image_raw`).
3. **Terminal 3 (Keyboard WASD + Pick/Drop Macros):**
   ```powershell
   ssh -t jetauto@$IP "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_manual_arm_wasd.py'"
   ```
   **Why:** Drives with `w/a/s/d`, stops wheels immediately with `SPACE` or `x`, executes 1-key grab & right carry (`t`), executes 1-key basket drop (`y`), resets arm (`0`), and zeroes velocity cleanly on `Ctrl+C`.

---

## Quick Troubleshooting

| Symptom | Cause | Fix |
| :--- | :--- | :--- |
| `ssh: Connection timed out` | Laptop not on `robot_413` or IP changed | Connect to `robot_413` (`tensorflow_good`), re-check `$IP` on touchscreen/router, retry. |
| `Host key verification failed` | First SSH after robot IP changed | Run `ssh -o StrictHostKeyChecking=accept-new jetauto@$IP "echo ok"` once. |
| `Address already in use` / serial error | Old ROS launch or `start_app_node` active | Run `.\run_lab_demo.ps1 -RobotIp $IP -Stop` and `sudo systemctl stop start_app_node`. |
| Browser `:8080` shows spinning wait | Terminal 1 still booting Astra + `move_base` (~20 s) | Wait for `[MISSION] Overlay stream:` to print, then refresh browser. |
