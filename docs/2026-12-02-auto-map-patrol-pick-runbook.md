# Dec 2 Lab Runbook: Autonomous Map, Patrol, and Garment Pick

One command (`auto`) maps the cardboard arena with `gmapping` + `explore_lite`, saves the map without restarting cameras or LiDAR, optionally returns to `(0, 0, 0)`, and enters a looping serpentine patrol that interrupts on verified garments.

---

## 1. Pre-Flight Check & Deploy (`<ROBOT_IP>`, e.g. `10.217.210.240`)

Keep the arena empty during Phase 1 startup calibration and autonomous mapping. Wait until `Phase 3: Entering looping patrol` prints before throwing garments on the floor.

```powershell
# 1. Stop factory service, disable USB autosuspend, confirm device links
ssh -t jetauto@10.217.210.240 "sudo systemctl stop start_app_node && echo on | sudo tee /sys/bus/usb/devices/1-2*/power/control && ls -l /dev/rrc /dev/usb_cam /dev/lidar /dev/ttyUSB*"

# 2. Verify no stale ROS master is running before starting team2_mission.py
ssh jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; rosnode list 2>&1'"
```

If `/dev/lidar` is missing after a USB hub reset, check `readlink -f /sys/class/tty/ttyUSB*/device` for port `1-2.4.4:1.0` (`ch341`) and re-link:

```powershell
ssh -t jetauto@10.217.210.240 "sudo ln -sf /dev/ttyUSB0 /dev/lidar"
```

Deploy updated scripts and rebuild `~/team2_ws`:

```powershell
scp team2_garment_pick.py team2_garment_macro_backup.py team2_manual_arm_wasd.py team2_return_and_drop_basket.py jetauto@10.217.210.240:/home/jetauto/team2_ws/scripts/
scp -r team2_autonomous_mission jetauto@10.217.210.240:/home/jetauto/team2_ws/src/
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; chmod +x ~/team2_ws/scripts/*.py ~/team2_ws/src/team2_autonomous_mission/scripts/team2_mission.py; cd ~/team2_ws && catkin_make'"
```

Run offline verification on the Jetson before moving wheels:

```powershell
ssh jetauto@10.217.210.240 "zsh -c 'python3 ~/team2_ws/scripts/team2_garment_pick.py --self-check && python3 ~/team2_ws/scripts/team2_garment_macro_backup.py --self-check && python3 ~/team2_ws/src/team2_autonomous_mission/scripts/team2_mission.py --self-check'"
```

---

## 2. One-Command Laptop Launch (`run_lab_demo.ps1`)

Run from `D:\JOB\NTU\Projects\Class\Robotics\team2_clothes_sorting`. This stops `start_app_node`, optionally deploys local changes, starts `team2_mission.py auto` on the JetAuto, opens WSL2 RViz2 + `wsl2_slam_rviz2_bridge.py`, and opens `http://10.217.210.240:8080/stream_viewer?topic=/team2_mission/image_result` automatically once port `8080` is ready:

```powershell
# First run of the day (deploys scripts + builds catkin_make + runs mission + opens browser & RViz2)
.\run_lab_demo.ps1 -Deploy

# Subsequent runs without re-deploying
.\run_lab_demo.ps1

# Optional flags: wait for Enter before moving, and also return to (0,0) after Phase 1 mapping
.\run_lab_demo.ps1 -WaitEnter -ReturnAfterMap

# Reopen browser stream + WSL2 RViz2 without touching an already running robot mission
.\run_lab_demo.ps1 -ViewersOnly

# End Phase 1 mapping early from a second terminal, or stop the mission cleanly
.\run_lab_demo.ps1 -FinishMap
.\run_lab_demo.ps1 -Stop
```

---

## 3. Manual Step-by-Step Commands (Browser + RViz2 + SSH)

If you prefer separate terminals instead of `.\run_lab_demo.ps1`:

### Terminal 1 (JetAuto Mission — Map -> Patrol -> Pick -> Return & Drop at `(0, 0, 0)`)

By default in `auto` mode, picking a garment drives back to `(0, 0, 0)`, releases it forward (`--drop-preset basket`), marks that drop spot in `drop-zone` (`0.55 m` exclusion radius), resets the arm, and continues looping patrol.

```powershell
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py auto arena_dec2 --rosbridge'"
```

Optional overrides: `--wait-enter`, `--return-origin` (return to `(0,0,0)` after Phase 1 mapping too), `--no-drop` (hold at `(0,0,0)` without releasing), `--stop-after-pick`, or `--drop-preset low`.

### Terminal 2 (WSL2 RViz2 Bridge + Viewer)

Run on your laptop after the mission prints `move_base` / `rosbridge` startup:

```powershell
wsl -d Ubuntu-24.04 -- bash -lc "source /opt/ros/jazzy/setup.bash; python3 /mnt/d/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/wsl2_slam_rviz2_bridge.py --ip 10.217.210.240 & BRIDGE_PID=\$!; trap 'kill \$BRIDGE_PID 2>/dev/null || true' EXIT; rviz2 -d /mnt/d/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/jetauto_slam_ros2.rviz"
```

### Browser Video Stream (All Phases)

Open while the mission runs (stays active through mapping, patrol, pickup, and return-to-origin transit):
- `http://10.217.210.240:8080/stream_viewer?topic=/team2_mission/image_result`

### Controlling Active Phases from Another Terminal

```powershell
# End Phase 1 mapping early, save ~/.ros/team2_mission/arena_dec2.{yaml,pgm}, and jump to Phase 2/3 patrol
ssh jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py finish-map arena_dec2'"

# Cleanly cancel move_base, stop wheels, and shut down the mission
ssh jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py stop'"
```

---

## 4. What Changed After Yesterday's Lab Run

| Component | Change | Reason |
| :--- | :--- | :--- |
| Continuous `slam_patrol.launch` + `explore_only.launch` | Spawns `/explore` in a child process and stops it cleanly without closing `jetauto_robot` or `depth_cam` | Avoids USB 2.0 camera disconnects and clock resets between mapping and patrol |
| Orbbec USB stream load | Sets `/depth_cam/enable_ir=false` and `/depth_cam/enable_point_cloud=false` in all mission launch files | Cuts USB 2.0 hub bandwidth and Jetson CPU load while keeping RGB and raw depth active |
| TEB + costmap (`safe_footprint_override.yaml`) | `min_obstacle_dist: 0.14`, `inflation_dist: 0.25`, `costmap_obstacles_behind_robot_dist: 0.6`, `yaw_goal_tolerance: 3.14` | Stops TEB from blocking near cardboard borders or stalling on 180° turns at row ends |
| Smooth path-tangent patrol | `waypoint_yaws()` aims each waypoint along the serpentine vector instead of fixed yaw `0` | Removes in-place spins before every reverse row |
| Multi-layer false-positive guard | Startup `orb_floor_lab`, dynamic depth-filtered floor pixels, `no-depth` glare reject, `attached` above-blob height check, `is_in_arena()` map gate, and `TemporalGarmentGate` (4 consistent frames within `(70, 45)` px) | Filters specular floor glare, cardboard walls, chair bases, and outside tiles |
| Return & drop at `(0, 0, 0)` | In `auto` mode, grabbed garments return to `(0, 0, 0)`, execute `execute_drop_sequence()` (`basket` stretch + open), record a `drop-zone` exclusion radius (`0.55 m`), and keep patrolling | Prevents re-picking already delivered garments while continuously streaming overlay frames |
| Pick recovery & deadline | If `[pick:search]` exceeds `--pick-search-timeout 25`, mission resets the arm to observe pose and resumes patrol after a `2.5 s` cooldown | Prevents getting stuck if a transient shadow clears after nav stops |

### Reading Orange Overlay Reject Tags (`~image_result`)

- `no-depth`: Bright patch has `< 20%` valid depth pixels past `0.78 m` (specular glare on shiny floor).
- `attached`: Pixel strip above the candidate shares the same depth (`<= 0.16 m`) and rises `> 0.15 m` (wall baseboard, chair leg, table stand).
- `tall` / `below` / `z-err`: Depth contradicts a flat garment resting on the floor (`h90 > 0.12 m`, `h10 < -0.10 m`, or large range error).
- `edge` / `far` / `out-map` / `drop-zone`: Within `6 px` of frame edge, farther than `2.4 m`, outside mapped interior (`arena_margin=0.20 m`), or inside a previously dropped origin zone (`0.55 m`).

---

## 5. Safe Fallbacks (If Time Is Tight)

```powershell
# Re-run patrol on the saved map without remapping (requires known pose)
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py patrol-pick arena_dec2 --pose 0 0 0 --loops 0 --continue-after-pick --rosbridge'"

# Pure auto-map + patrol with garment vision disabled (--no-pick)
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py auto arena_dec2 --no-pick --rosbridge'"

# Standalone proven garment pick (requires jetauto_robot.launch in a separate terminal)
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; python3 ~/team2_ws/scripts/team2_garment_pick.py --grip 700'"
```
