---
id: GUIDE-JETAUTO-PRO-MONDAY-RUNBOOK-20261127
title: "Monday Lab Test Plan, Nov 26 Incident Record, and Integrated SLAM + Garment Pick Runbook"
type: guide
status: ready-for-lab-test
created: 2026-11-27
updated: 2026-11-30
course: Robotics
course_code: CSIE5047
semester: 2026-fall
team: 2
tags: [robotics, jetauto-pro, slam, patrol, garment-pick, macros, runbook, lidar, ros1]
sources:
  - "[[START-HERE|Teammate Quick-Start Guide]]"
  - "[[slam-mapping-and-camera-streaming-guide|Manual Gmapping SLAM and Streaming Guide]]"
  - "[[sensors-and-diagnostics|Sensor Forensics and Diagnostics]]"
  - "[[README|JetAuto Pro Audit Hub]]"
---

# Monday Lab Test Plan and Integrated SLAM + Garment Pick Runbook

This runbook records what failed during the November 26, 2026 lab session, explains how the customized scripts fix each failure mode, and lays out the exact Monday test sequence from LiDAR bring-up through integrated autonomous SLAM mapping and garment pickup.

---

## 1. November 26 Lab Incident Record & Root-Cause Evidence

### 1.1 Factory Reference Verification (`automatic_pick*.zip`)
SHA-256 hashes confirm that all three reference archives exported from JetAuto match Hiwonder's factory `jetauto_example` source files byte for byte:

| Archive | Extracted File | Size | Verified Match Against Factory Repo |
| :--- | :--- | ---: | :--- |
| `automatic_pick_roi.zip` | `automatic_pick_roi.yaml` | 81 B | Exact match (`pick_stop_pixel_coordinate: [333, 387]`, `place_stop_pixel_coordinate: [341, 265]`) |
| `automatic_pick.zip` | `automatic_pick.py` | 18,131 B | Exact match (`jetauto_example/scripts/navigation_transport/automatic_pick.py`) |
| `automatic_pick(1).zip` | `automatic_pick.launch` | 891 B | Exact match (`jetauto_example/scripts/navigation_transport/automatic_pick.launch`) |

### 1.2 Hardware Failures Blocking Tests on November 26 (`10.58.70.240`)

1. **RPLIDAR A1 Died on Launch (`code: 80008004`, `exit code 255`) — Blocked Vinay's Patrol Code:**
   - Launching `jetauto_robot.launch` logged `Error, unexpected error, code: 80008004` (`[rplidarNode-9] process has died [pid 17099, exit code 255]`).
   - `/dev/lidar` was missing because the internal USB hub enumerated under port `1-2.4` (`1-2.4.4` and `1-2.4.1.1`) rather than `1-2.3.4:1.0`, which `/etc/udev/rules.d/lidar.rules` requires for `/dev/lidar`.
   - Because Vinay's `jetpatrol` blocks on `/amcl_pose` and aborts if `/scan` is older than `2 s`, autonomous patrol and exploration could not run until LiDAR enumeration is restored.

2. **STM32 Baseboard Disconnected Mid-Run (`Errno 5: Input/output error`):**
   - `ros_robot_controller_node.py` (`PID 17122`) logged repeated `SerialException: write failed: [Errno 5] Input/output error`.
   - `/proc/17122/fd` held a stale `/dev/ttyACM2 (deleted)` handle while the STM32 re-enumerated onto `/dev/rrc -> ttyACM1`. Kernel USB autosuspend had reset to `auto` on reboot (`1-2`, `1-2.1`, `1-2.2`, `1-2.4`). Writing `on` to `/sys/bus/usb/devices/1-2*/power/control` after reboot stopped the disconnects.

3. **Live Run Failure in Teammate's `team2_garment_pick.py` (`[grab]` Hung 39 s With Idle Arm):**
   - **False wrist trigger:** `find_wrist()` locked onto a top-edge light pixel blob (`(277, 19)`) because the filter only discarded top-corner boxes (`y == 0 and (x == 0 or x + bw == w)`), missing top-center objects.
   - **Mecanum stiction stall:** Factory `automatic_pick.py` tightens `d_x`/`d_y` from `10 px` to `5 px` for 11 consecutive frames (`count_stop` 10→20) using `P = 0.0028` / `0.003`. Near target, those velocity outputs fall below Mecanum static friction, leaving the robot stationary at `[grab] factory approach to stop pixel [333, 387]` without ever setting `ap.pick = True`.
   - **Up-close wrist ring dropout:** `find_wrist()` sampled the floor color dynamically from the bottom/side frame borders. When a garment fills the close-up view, the border turns into cloth color and detection drops to `None`.
   - **Block-height grab & 0 ms duration bug:** Factory `action_thread()` descends to `z = 5.5 cm` (too high for flat fabric) and passes `0.5 s` / `0.3 s` to `set_servos()`, which `hiwonder_servo_io.py` truncates via `int(duration)` to `0 ms`.
   - **Blind depth stop:** `NEAR_MM = 350 mm` falls below the Orbbec Astra Pro Plus `0.6–8.0 m` structured-light minimum range (`645 mm` observed on Nov 24), so close obstacles read as `0` and never trigger the pause.

---

## 2. Integrated Software Architecture

All new code lives under `D:\JOB\NTU\Projects\Class\Robotics\team2_clothes_sorting\` locally and deploys into JetAuto's overlay workspace **`/home/jetauto/team2_ws/`**. Never run `catkin_make` inside shared vendor `~/jetauto_ws`.

```mermaid
flowchart TD
    BOOT["1. Boot JetAuto: stop start_app_node + USB power=on + verify /dev/rrc & /dev/lidar"] --> STAGE2["2. Verify Standalone Pick: team2_garment_pick.py"]
    BOOT --> STAGE3["3. Verify Backup Macro Pick: team2_garment_macro_backup.py (t / y macros)"]
    STAGE2 --> STAGE4["4. Verify Saved-Map Patrol+Pick: team2_mission.py patrol-pick"]
    STAGE3 --> STAGE4
    STAGE4 --> STAGE5["5. Monday Target: team2_mission.py explore-pick (SLAM + Mapping + Pick)"]

    subgraph FSM ["team2_mission.py State Machine"]
        NAV["Explore (explore_lite) OR Serpentine Patrol (AMCL + move_base)"] -->|"4 Orbbec or 3 wrist hits"| CANCEL["rosnode kill /explore + cancel_all_goals + 5x zero Twist"]
        CANCEL -->|"Exclusive cmd_vel ownership"| APP["Orbbec -> Wrist Stiction-Aware Approach (tol 28x24 px)"]
        APP -->|"macro-t (default) or auto"| GRAB["Far Floor Pick (z=3.0cm) -> Grip 700 -> High Carry -> Rotate Right (J1=150)"]
        GRAB --> SAVE["map_server map_saver -> ~/.ros/team2_mission/<name>.yaml"]
    end
```

### Files Deployed in `team2_clothes_sorting/`
- **[team2_garment_pick.py](file:///D:/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/team2_garment_pick.py):** Standalone Orbbec + wrist garment approach and pick node (no `automatic_pick.py` import). Uses startup frozen wrist floor LAB calibration, rejects `y <= 5` / `cy < 70` wrist false triggers, enforces min `0.06 m/s` / `0.18 rad/s` approach speeds against Mecanum stiction, widens settle window to `28×24 px`, enforces integer `>= 1 s` servo durations, and uses `680 mm` Orbbec depth + `/scan` obstacle guards.
- **[team2_garment_macro_backup.py](file:///D:/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/team2_garment_macro_backup.py):** Fallback controller combining live dual-camera detection with your verified `t` (`TAKE & CARRY RIGHT`: `POSE_DOWN_JOINTS` → grip `700` → `POSE_UP_JOINTS` → `J1=150`) and `y` (`DROP & RESET`: center → `POSE_BASKET_DROP_JOINTS` → open `200` → `ID4=290` compact) macros. Supports interactive `ssh -t` (`w/s/a/d`, `g` auto-nudge, `t`, `y`) and `--auto-approach`.
- **[team2_autonomous_mission/](file:///D:/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/team2_autonomous_mission/):** Overlay ROS 1 Catkin package integrating Vinay's exploration/patrol code ([team2_mission.py](file:///D:/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/team2_autonomous_mission/scripts/team2_mission.py)), safe polygon footprint overrides ([safe_footprint_override.yaml](file:///D:/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/team2_autonomous_mission/config/safe_footprint_override.yaml): `[[-0.18,-0.14],[-0.18,0.14],[0.18,0.14],[0.18,-0.14]]`, TEB `min_obstacle_dist: 0.18 m` replacing vendor `robot_radius: 0.05 m`), and canonical `move_base` goal cancellation before visual pick. Includes a pure-NumPy fallback in `route()` if `scipy` is absent.

---

## 3. Monday Bring-Up & Deploy Procedure

Wait ~45 s after powering on JetAuto. Current Monday IP: **`10.217.210.240`**. Keep a spotter next to the physical power toggle switch on all wheel-moving runs.

### Step 0: Stop `start_app_node`, Disable USB Autosuspend, and Fix `/dev/lidar`
```powershell
ssh -t jetauto@10.217.210.240 "sudo systemctl stop start_app_node"
ssh -t jetauto@10.217.210.240 "echo on | sudo tee /sys/bus/usb/devices/1-2*/power/control"
ssh jetauto@10.217.210.240 "ls -l /dev/rrc /dev/usb_cam /dev/lidar /dev/ttyUSB* 2>&1"
```

If `/dev/lidar` is **missing** while `/dev/ttyUSB0` and `/dev/ttyUSB1` exist:
```powershell
# Inspect which USB port each ttyUSB belongs to (1-2.3.4:1.0 or 1-2.4.4:1.0 is usually RPLIDAR, 1-2.*.1.1 is iFlyTek mic)
ssh jetauto@10.217.210.240 "for d in /sys/class/tty/ttyUSB*; do echo \"\$d -> \$(readlink -f \$d/device)\"; done"
```
1. **Preferred hardware fix:** check the rear Jetson USB hub cable and reseat it into the original port (`1-2.3`) so `/etc/udev/rules.d/lidar.rules` auto-creates `/dev/lidar`.
2. **Non-destructive session symlink (with TA approval, resets on reboot):** once you identify which `ttyUSB*` ends in `.4:1.0` (`ch341` LiDAR adapter, e.g., `/dev/ttyUSB0`), create a temporary symlink without modifying `/etc/udev/rules.d/`:
   ```powershell
   ssh -t jetauto@10.217.210.240 "sudo ln -sf /dev/ttyUSB0 /dev/lidar && ls -l /dev/lidar"
   ```

### Step 1: Deploy Updated Scripts & Build the `~/team2_ws` Overlay Package
Run these from Windows PowerShell (`--self-check` verifies Python 3.6 compatibility and XML/YAML syntax directly on JetAuto):

```powershell
scp "D:\JOB\NTU\Projects\Class\Robotics\team2_clothes_sorting\team2_garment_pick.py" `
    "D:\JOB\NTU\Projects\Class\Robotics\team2_clothes_sorting\team2_garment_macro_backup.py" `
    jetauto@10.217.210.240:/home/jetauto/team2_ws/scripts/

ssh -t jetauto@10.217.210.240 "rm -rf /tmp/team2_autonomous_mission && mkdir -p ~/team2_ws/src"
scp -r "D:\JOB\NTU\Projects\Class\Robotics\team2_clothes_sorting\team2_autonomous_mission" `
    jetauto@10.217.210.240:/home/jetauto/team2_ws/src/

ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; chmod +x ~/team2_ws/scripts/*.py ~/team2_ws/src/team2_autonomous_mission/scripts/team2_mission.py; cd ~/team2_ws && catkin_make && source devel/setup.zsh && python3 ~/team2_ws/scripts/team2_garment_pick.py --self-check && python3 ~/team2_ws/scripts/team2_garment_macro_backup.py --self-check && rosrun team2_autonomous_mission team2_mission.py --self-check'"
```

---

## 4. Staged Monday Test Sequence

### Stage 1: Verify LiDAR (`~10 Hz`), STM32, and Both Cameras Together
Start `jetauto_robot.launch` in **Terminal 1** and `web_video_server` in **Terminal 2**:
```powershell
# Terminal 1
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; roslaunch jetauto_slam jetauto_robot.launch robot_name:=/ master_name:=/ set_pose:=false'"

# Terminal 2
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; rosrun web_video_server web_video_server'"
```
Verify `/scan` rate in **Terminal 3** before doing any navigation:
```powershell
ssh jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; timeout 5 rostopic hz /scan'"
```
- **Pass:** `rplidarNode` stays alive, `rostopic hz /scan` prints steady scans (verified on Nov 30 at `~7.2 Hz`, `min 0.133 s / max 0.150 s`, `std dev ~0.006 s` via `/dev/lidar -> ttyUSB0`), and `Device Astra Pro Plus connected` + `Found 7 motors` appear in Terminal 1.

### Stage 2: Standalone `team2_garment_pick.py`
Open **one** browser tab: `http://10.217.210.240:8080/stream_viewer?topic=/team2_garment_pick/image_result`.

1. **Dry run first (`--no-drive`):** Place a bunched shirt ~1.3 m ahead (no baskets/shoes in frame), then slide it to the pickup spot under the wrist camera to verify the green box enters the magenta `[333±28, 310±24]` rectangle:
   ```powershell
   ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_garment_pick.py --no-drive'"
   ```
   *(If the ideal physical pickup spot centers at a different pixel `(X, Y)`, pass `--stop-pixel X,Y` below.)*
2. **Full autonomous pick:**
   ```powershell
   ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_garment_pick.py --grip 700'"
   ```
- **Pass:** Robot drives smoothly without stalling near `[333, 310]`, settles `4/4`, stops wheels, lowers to `z = 3.0 cm`, grips at `700`, and lifts high (`GRAB FINISHED`).

### Stage 3: Backup Macro Controller (`team2_garment_macro_backup.py`)
Use this if autonomous pixel settling still misses the cloth folds, or to verify manual `g` + `t`/`y` macros. View `http://10.217.210.240:8080/stream_viewer?topic=/team2_garment_macro_backup/image_result`.

- **Interactive assisted mode (drive + `g` auto-nudge + `t` take + `y` drop):**
  ```powershell
  ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_garment_macro_backup.py'"
  ```
  Drive close with `w/s/a/d`, press `g` to auto-align onto `[333, 310]`, wait for **`READY TO PRESS t`**, press `t` to grab and swing right (`J1=150`), and test `y` to drop forward and fold back.
- **Autonomous approach + verified `t` macro pick:**
  ```powershell
  ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_garment_macro_backup.py --auto-approach --grip 700'"
  ```

### Stage 4: Integrated Patrol + Garment Pick (`team2_mission.py patrol-pick`)
Press `Ctrl+C` in Terminals 1 and 2 first (`team2_mission.py` launches its own `jetauto_robot`, AMCL, `move_base`, and safe footprint overrides).

1. **Stage a verified map into `~/.ros/team2_mission/`:**
   ```powershell
   ssh jetauto@10.217.210.240 "mkdir -p ~/.ros/team2_mission && cp ~/team2_ws/maps/team2_floor_test.pgm ~/.ros/team2_mission/lab_test.pgm && cp ~/team2_ws/maps/team2_floor_test.yaml ~/.ros/team2_mission/lab_test.yaml && sed -i 's|^image: .*|image: lab_test.pgm|' ~/.ros/team2_mission/lab_test.yaml"
   ```
2. **Pure patrol check (`--no-pick`) from known map origin `(0, 0, 0)` facing `+X`:**
   ```powershell
   ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py patrol-pick lab_test --pose 0 0 0 --clearance 0.35 --loops 1 --no-pick'"
   ```
3. **Patrol + garment interrupt pick (`--pick-mode macro-t`):**
   *(Open `http://10.217.210.240:8080/stream_viewer?topic=/team2_mission/image_result` if you launch `web_video_server` separately after `team2_mission` brings up `rosmaster`.)*
   ```powershell
   ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py patrol-pick lab_test --pose 0 0 0 --clearance 0.35 --loops 1 --pick-mode macro-t'"
   ```

### Stage 5: Final Monday Target — Autonomous SLAM Explore + Garment Pick
Physically enclose the floor test area (cardboard/boards/chairs closing open corridor exits so `explore_lite` frontiers remain bounded), leave one garment in the room, and run:

```powershell
# Start autonomous SLAM mapping + exploration + garment pick
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py explore-pick monday_run1 --pick-mode macro-t'"
```

Optional controls from a **second** PowerShell window (or attach `web_video_server` / WSL2 `rviz2` once `rosmaster` is live):
```powershell
# Save map early and stop exploration cleanly
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py save monday_run1'"

# Emergency mission abort (cancels move_base goals and zeros cmd_vel)
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py stop'"

# Watch live SLAM map in WSL2 Ubuntu-24.04 alongside the mission (launch rosbridge on JetAuto first)
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; roslaunch jetauto_bringup rosbridge.launch'"
```

Saved maps live in `/home/jetauto/.ros/team2_mission/monday_run1.{pgm,yaml}`.

---

## 5. Script CLI Argument Reference

All three Python nodes run on JetAuto at `10.217.210.240` under `/home/jetauto/team2_ws/` (ROS 1 environment via `source ~/.zshrc`).

### `team2_garment_pick.py` (Standalone Search, Approach, and Pick)

Path: `/home/jetauto/team2_ws/scripts/team2_garment_pick.py`

| Flag | Values / Type | Default | Function |
| :--- | :--- | :--- | :--- |
| `--self-check` | flag | `false` | Runs offline unit checks (`self-check ok`) and exits without ROS or motor commands. |
| `--no-drive` | flag | `false` | Moves the arm to the observe pose and streams `/team2_garment_pick/image_result`, while wheels stay stopped and grab is skipped. |
| `--pick-reach` | `far \| close \| max-far` | `far` | Selects arm grab height and default stop pixel (`far`: `z=3.0 cm`, `(333,310)`; `close`: `z=5.5 cm`, `(333,387)`; `max-far`: `z=2.5 cm`, `(333,270)`). |
| `--carry-pose` | `high \| compact` | `high` | Selects post-pick arm carry servo pose (`high`: `[375,435,575,500]`; `compact`: `[700,15,290,500]`). |
| `--stop-pixel` | `X,Y` string | matches `--pick-reach` | Overrides the magenta crosshair `(x, y)` in the `640x480` wrist image. |
| `--grip` | `int` (`200..700`) | `700` | Closed gripper servo pulse. Use `700` for thin flat cloth. |
| `--tol-x` | `int` (px) | `28` | Horizontal pixel deadband around `--stop-pixel` `x` during closed-loop wrist settle. |
| `--tol-y` | `int` (px) | `24` | Vertical pixel deadband around `--stop-pixel` `y` during closed-loop wrist settle. |
| `--wrist-min-y` | `int` (px) | `70` | Minimum contour centroid `y` accepted by the wrist detector to reject distant top-edge blobs. |
| `--observe-wrist` | `int` (`0..1000`) | `215` | Servo `J4` pitch pulse during search and closed-loop wrist approach. Raising it tilts the wrist up to see farther, which shifts floor pixels and invalidates the default `(333,310)` stop calibration unless re-verified with `--no-drive`. |
| `--duration` | `int` (`>= 1` s) | `2` | Integer-second hold duration for arm pick and lift motions. |
| `--no-floor-cal` | flag | `false` | Disables the 8-frame startup wrist floor LAB baseline calibration. |
| `--sort` | flag | `false` | Rotates base servo `J1` to `150` (right) for `light` garments or `850` (left) for `dark` garments after lift, instead of always `150` (right). |
| `--keep-center` | flag | `false` | Keeps base servo `J1` centered at `500` after lift instead of rotating `150` (right) to clear the Orbbec view. |

By default after lifting to `--carry-pose`, Stage 4 rotates `J1` to `150` (right) so the carried cloth clears the Orbbec view during return navigation. Example autonomous run with tight pinch and default reach (`far` / `observe-wrist=215`):

```bash
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_garment_pick.py --grip 700'"
```

### `team2_garment_macro_backup.py` (Interactive Backup Pick)

Path: `/home/jetauto/team2_ws/scripts/team2_garment_macro_backup.py`

Interactive keys: `w/s/a/d` drive, `SPACE`/`x` stop wheels, `g` auto-nudge onto target, `t` TAKE & CARRY RIGHT, `y` DROP & RESET.

| Flag | Values / Type | Default | Function |
| :--- | :--- | :--- | :--- |
| `--self-check` | flag | `false` | Runs offline unit checks (`macro backup self-check ok`). |
| `--auto-approach` | flag | `false` | Runs automatic visual approach into the wrist stop box before manual `t`/`y` triggers. |
| `--no-drive` | flag | `false` | Streams `/team2_garment_pick/image_result` with wheel output blocked. |
| `--stop-pixel` | `X,Y` string | `333,310` | Wrist stop crosshair `(x, y)`. |
| `--grip` | `int` | `700` | Closed gripper servo pulse. |
| `--tol-x` | `int` (px) | `28` | Horizontal pixel tolerance. |
| `--tol-y` | `int` (px) | `24` | Vertical pixel tolerance. |
| `--wrist-min-y` | `int` (px) | `70` | Minimum wrist contour centroid `y`. |
| `--linear` | `float` (m/s) | `0.14` | Manual linear drive speed. |
| `--angular` | `float` (rad/s) | `0.40` | Manual angular turn speed. |
| `--duration` | `int` (s) | `2` | Arm macro segment duration. |
| `--no-floor-cal` | flag | `false` | Disables startup wrist floor LAB calibration. |

### `team2_mission.py` (Integrated SLAM Exploration / Patrol + Pick)

Package: `team2_autonomous_mission` (`scripts/team2_mission.py`, catkin overlay in `/home/jetauto/team2_ws`)

| Argument / Flag | Values / Type | Default | Function |
| :--- | :--- | :--- | :--- |
| `command` | `explore-pick \| patrol-pick \| save \| stop \| maps` | `explore-pick` | Selects exploration-pick, saved-map patrol-pick, map save, mission stop, or map listing. |
| `name` | string | `room1` | Map name used by `explore-pick`, `patrol-pick`, and `save`. |
| `--self-check` | flag | `false` | Runs offline checks (`team2_mission self-check ok`). |
| `--sim` | flag | `false` | Simulation mode toggle. |
| `--loops` | `int` | `1` | Patrol loop count for `patrol-pick`. |
| `--spacing` | `float` (m) | `0.65` | Patrol / search grid spacing. |
| `--clearance` | `float` (m) | `0.32` | Obstacle clearance threshold. |
| `--timeout` | `float` (s) | `90.0` | Per-goal navigation timeout. |
| `--pose` | `X Y YAW` | unset | Explicit target pose (`X Y YAW`). |
| `--no-pick` | flag | `false` | Runs navigation/mapping only without invoking garment pick. |
| `--no-drive-pick` | flag | `false` | Passes `--no-drive` into the pick handoff. |
| `--pick-mode` | `macro-t \| auto` | `macro-t` | Selects supervised macro (`macro-t`) or autonomous pick (`auto`). |
| `--pick-reach` | `far \| close \| max-far` | `far` | Forwarded `--pick-reach` preset for the pick step. |
| `--stop-pixel` | `X,Y` string | unset | Forwarded `--stop-pixel` override for the pick step. |
| `--grip` | `int` | `700` | Forwarded gripper close pulse. |
| `--tol-x` | `int` (px) | `28` | Forwarded horizontal pixel tolerance. |
| `--tol-y` | `int` (px) | `24` | Forwarded vertical pixel tolerance. |
| `--continue-after-pick` | flag | `false` | Resumes exploration or patrol after finishing a pick. |
