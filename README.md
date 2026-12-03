# Team 2 JetAuto Pro — Autonomous Garment Pick, SLAM, and Patrol

NTU Robotics (`CSIE5047`) Team 2 codebase and field runbooks for the **Hiwonder JetAuto Pro** (ROS 1 Melodic on Jetson Nano + optional ROS 2 Jazzy WSL2 RViz2 viewer).

---

## Repository Layout

| Path | Purpose |
| :--- | :--- |
| `team2_garment_pick.py` | Standalone Orbbec + wrist closed-loop garment search, approach, grab (`z=3.0 cm`, `grip=700`), lift, and `J1=150` right carry. |
| `team2_garment_macro_backup.py` | Interactive (`w/s/a/d`, `g` auto-nudge, `t`/`y`) and `--auto-approach` fallback pick controller. |
| `team2_manual_arm_wasd.py` | Safe manual base WASD, joint nudges, and `t`/`y` 1-button pick/drop macros. |
| `team2_return_and_drop_basket.py` | Return-and-drop sequence (`center -> stretch +30.4 cm -> open -> compact`). |
| `team2_autonomous_mission/` | ROS 1 Catkin overlay (`auto`, `explore-pick`, `patrol-pick`, `finish-map`, `save`, `stop`, `maps`) with `safe_footprint_override.yaml` and split `slam_patrol` / `explore_only` launches. |
| `run_lab_demo.ps1` | Windows one-command launcher: stops `start_app_node`, optionally deploys, starts `auto` on JetAuto, opens WSL2 RViz2 + bridge, and opens browser video. |
| `wsl2_slam_rviz2_bridge.py` | ROS 1 (`rosbridge :9090`) to ROS 2 Jazzy (`rviz2`) live `/map`, `/scan`, `/tf`, `/odom` bridge. |
| `jetauto_slam_ros2.rviz` | Preconfigured RViz2 layout (`Fixed Frame: map`). |
| `tools/` | Calibration, dataset capture utilities (`capture_frames.py`, `laptop_dataset_recorder.py`), and offline vision/mission regression tests (`test_mission_and_vision.py`). |
| `archive/` | Early prototypes (`team2_clothes_sorter.py`, `teammate_test/team2_garment_pick.py`). |
| `dataset/` | Offline regression test images (`23` files). |
| `docs/` | Field guides, bring-up runbook, CLI reference, and lab session logs. |

---

## Quick-Start Commands (`<ROBOT_IP>`, Hotspot `robot_413` / Pass `tensorflow_good`)

> **Teammate step-by-step walkthrough (hotspot, finding IP, what every command does):** [docs/TEAMMATE-COMMAND-GUIDE.md](docs/TEAMMATE-COMMAND-GUIDE.md)

### 1. Boot Bring-Up & USB / LiDAR Check
Stop `start_app_node`, disable USB autosuspend, and verify `/dev/lidar`, `/dev/rrc`, and `/dev/usb_cam`:

```powershell
ssh -t jetauto@<ROBOT_IP> "sudo systemctl stop start_app_node && echo on | sudo tee /sys/bus/usb/devices/1-2*/power/control && ls -l /dev/rrc /dev/usb_cam /dev/lidar /dev/ttyUSB*"
```

If `/dev/lidar` is missing or points to the wrong `ttyUSB*` after a USB hub reset, check `readlink -f /sys/class/tty/ttyUSB*/device` for port `1-2.4.4:1.0` (`ch341`) and re-link:

```powershell
ssh -t jetauto@<ROBOT_IP> "sudo ln -sf /dev/ttyUSB0 /dev/lidar"
```

### 2. Clear Old ROS Nodes Before Switching Modes
```powershell
ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; rosnode list 2>&1'"
```
Confirm `ERROR: Unable to communicate with master!` before launching `team2_mission.py` (which starts its own `jetauto_robot.launch`).

### 3. Deploy Scripts & Build `~/team2_ws`
```powershell
scp team2_garment_pick.py team2_garment_macro_backup.py team2_manual_arm_wasd.py team2_return_and_drop_basket.py jetauto@<ROBOT_IP>:/home/jetauto/team2_ws/scripts/
scp -r team2_autonomous_mission jetauto@<ROBOT_IP>:/home/jetauto/team2_ws/src/
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; chmod +x ~/team2_ws/scripts/*.py ~/team2_ws/src/team2_autonomous_mission/scripts/team2_mission.py; cd ~/team2_ws && catkin_make'"
```

### 4. One-Command Autonomous Map -> Patrol -> Pick -> Return to `(0, 0, 0)` (`auto`)
Keep the arena clear until `[AUTO] Phase 3: Entering looping patrol` prints, then toss garments onto the floor. In `auto` mode, each picked garment is carried back to `(0, 0, 0)`, dropped in front of origin (`--drop-preset basket`), excluded from re-picking (`--drop-zone-radius 0.55`), and patrol resumes automatically:

```powershell
# Recommended on Windows laptop: pre-flight + deploy + JetAuto `auto` + live browser video + WSL2 RViz2
.\run_lab_demo.ps1 -Deploy

# Daily run after already deployed:
.\run_lab_demo.ps1

# Second terminal helpers: end mapping early or stop mission
.\run_lab_demo.ps1 -FinishMap -MapName arena_dec2
.\run_lab_demo.ps1 -Stop
```

Or run the mission directly via SSH (defaults to return + drop + loop):

```powershell
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py auto arena_dec2 --rosbridge'"
```

Live debug stream (with orange reject tags): `http://<ROBOT_IP>:8080/stream_viewer?topic=/team2_mission/image_result`. See [docs/2026-12-02-auto-map-patrol-pick-runbook.md](docs/2026-12-02-auto-map-patrol-pick-runbook.md) for all flags, step-by-step viewers, and fallback modes.

### 5. Standalone Garment Pick
```powershell
# Terminal 1: base sensors + arm
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; roslaunch jetauto_slam jetauto_robot.launch robot_name:=/ master_name:=/ set_pose:=false'"

# Terminal 2: live stream (http://<ROBOT_IP>:8080/stream_viewer?topic=/team2_garment_pick/image_result)
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; rosrun web_video_server web_video_server'"

# Terminal 3: dry run (--no-drive) or live pick
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_garment_pick.py --grip 700'"
```

### 6. Manual SLAM + Live WSL2 RViz2 + Patrol
```powershell
# Terminal 1: SLAM
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; roslaunch jetauto_slam slam.launch robot_name:=/ master_name:=/ use_joy:=false'"

# Terminal 2: rosbridge
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; roslaunch jetauto_bringup rosbridge.launch'"

# Terminal 3 (WSL2): ROS 1 -> ROS 2 bridge
wsl -d Ubuntu-24.04 -- bash -lc "source /opt/ros/jazzy/setup.bash && python3 /mnt/d/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/wsl2_slam_rviz2_bridge.py --ip <ROBOT_IP>"

# Terminal 4 (WSL2): RViz2
wsl -d Ubuntu-24.04 -- bash -lc "source /opt/ros/jazzy/setup.bash && rviz2 -d /mnt/d/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/jetauto_slam_ros2.rviz"

# Save map for team2_mission.py
ssh jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; mkdir -p ~/.ros/team2_mission && rosrun map_server map_saver -f /home/jetauto/.ros/team2_mission/monday_room1'"

# Run patrol (close SLAM terminals first)
ssh -t jetauto@<ROBOT_IP> "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py patrol-pick monday_room1 --pose 0 0 0 --spacing 0.5 --clearance 0.35 --timeout 30 --loops 1 --pick-mode auto --grip 700'"
```

---

## Documentation (`docs/`)

- [TEAMMATE-COMMAND-GUIDE.md](docs/TEAMMATE-COMMAND-GUIDE.md) — Hotspot (`robot_413`), IP lookup, and step-by-step commands with explanations for teammates.
- [START-HERE.md](docs/START-HERE.md) — Hardware status, onboarding, and safe WASD rules.
- [2026-12-02-auto-map-patrol-pick-runbook.md](docs/2026-12-02-auto-map-patrol-pick-runbook.md) — Continuous `auto` map -> patrol -> pick workflow, vision reject tags, and Dec 2 field runbook.
- [monday-lab-test-plan-and-integrated-runbook.md](docs/monday-lab-test-plan-and-integrated-runbook.md) — Bring-up, Stages 1–5, and full CLI argument reference.
- [slam-mapping-and-camera-streaming-guide.md](docs/slam-mapping-and-camera-streaming-guide.md) — Manual Gmapping SLAM, `web_video_server`, and map saving.
- [manual-arm-wasd-and-dataset-capture-guide.md](docs/manual-arm-wasd-and-dataset-capture-guide.md) — Manual arm control, `t`/`y` macros, and dataset snapshots.
- [troubleshooting-playbook.md](docs/troubleshooting-playbook.md) — Diagnostics for RPLIDAR, STM32 serial, cameras, and ROS nodes.
- [2026-11-30-lab-session-log.md](docs/2026-11-30-lab-session-log.md) — Nov 30 lab log (garment pick, `monday_room1` map, `11/11` patrol, vision debug).
