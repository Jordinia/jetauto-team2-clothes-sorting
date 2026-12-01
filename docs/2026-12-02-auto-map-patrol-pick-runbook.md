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

## 2. Launch Full `auto` Workflow (Map -> Optional Origin -> Patrol -> Pick)

### Option A: Auto-map, go straight to looping patrol, watch for thrown clothes

```powershell
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py auto arena_dec2 --rosbridge'"
```

### Option B: Auto-map, return to `(0, 0, 0)`, then loop patrol (wait for Enter before starting)

```powershell
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py auto arena_dec2 --wait-enter --return-origin --return-after-pick --continue-after-pick --rosbridge'"
```

### Live Monitoring (Browser + WSL2 RViz2)

- **Camera + rejection overlay:** `http://10.217.210.240:8080/stream_viewer?topic=/team2_mission/image_result`
- **WSL2 RViz2 bridge (if `--rosbridge` is enabled):**

```powershell
wsl -d Ubuntu-24.04 -- bash -lc "source /opt/ros/jazzy/setup.bash && python3 /mnt/d/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/wsl2_slam_rviz2_bridge.py --ip 10.217.210.240"
wsl -d Ubuntu-24.04 -- bash -lc "source /opt/ros/jazzy/setup.bash && rviz2 -d /mnt/d/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting/jetauto_slam_ros2.rviz"
```

### Controlling Active Phases from a Second Terminal

```powershell
# End Phase 1 mapping early, save ~/.ros/team2_mission/arena_dec2.{yaml,pgm}, and jump to Phase 2/3 patrol
ssh jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py finish-map arena_dec2'"

# Cleanly cancel move_base, stop wheels, and shut down the mission
ssh jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py stop'"
```

---

## 3. What Changed After Yesterday's Lab Run

| Component | Change | Reason |
| :--- | :--- | :--- |
| Continuous `slam_patrol.launch` + `explore_only.launch` | Spawns `/explore` in a child process and stops it cleanly without closing `jetauto_robot` or `depth_cam` | Avoids USB 2.0 camera disconnects and clock resets between mapping and patrol |
| Orbbec USB stream load | Sets `/depth_cam/enable_ir=false` and `/depth_cam/enable_point_cloud=false` in all mission launch files | Cuts USB 2.0 hub bandwidth and Jetson CPU load while keeping RGB and raw depth active |
| TEB + costmap (`safe_footprint_override.yaml`) | `min_obstacle_dist: 0.14`, `inflation_dist: 0.25`, `costmap_obstacles_behind_robot_dist: 0.6`, `yaw_goal_tolerance: 3.14` | Stops TEB from blocking near cardboard borders or stalling on 180° turns at row ends |
| Smooth path-tangent patrol | `waypoint_yaws()` aims each waypoint along the serpentine vector instead of fixed yaw `0` | Removes in-place spins before every reverse row |
| Multi-layer false-positive guard | Startup `orb_floor_lab`, dynamic depth-filtered floor pixels, `no-depth` glare reject, `attached` above-blob height check, `is_in_arena()` map gate, and `TemporalGarmentGate` (4 consistent frames within `(70, 45)` px) | Filters specular floor glare, cardboard walls, chair bases, and outside tiles |
| Pick recovery & deadline | If `[pick:search]` exceeds `--pick-search-timeout 25`, mission resets the arm to observe pose and resumes patrol after a `2.5 s` cooldown | Prevents getting stuck if a transient shadow clears after nav stops |

### Reading Orange Overlay Reject Tags (`~image_result`)

- `no-depth`: Bright patch has `< 20%` valid depth pixels past `0.78 m` (specular glare on shiny floor).
- `attached`: Pixel strip above the candidate shares the same depth (`<= 0.16 m`) and rises `> 0.15 m` (wall baseboard, chair leg, table stand).
- `tall` / `below` / `z-err`: Depth contradicts a flat garment resting on the floor (`h90 > 0.12 m`, `h10 < -0.10 m`, or large range error).
- `edge` / `far` / `out-map`: Within `6 px` of frame edge, farther than `2.4 m`, or projected outside the mapped cardboard interior (`arena_margin=0.20 m`).

---

## 4. Safe Fallbacks (If Time Is Tight)

```powershell
# Re-run patrol on the saved map without remapping (requires known pose)
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py patrol-pick arena_dec2 --pose 0 0 0 --loops 0 --continue-after-pick --rosbridge'"

# Pure auto-map + patrol with garment vision disabled (--no-pick)
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py auto arena_dec2 --no-pick --rosbridge'"

# Standalone proven garment pick (requires jetauto_robot.launch in a separate terminal)
ssh -t jetauto@10.217.210.240 "zsh -c 'source ~/.zshrc; python3 ~/team2_ws/scripts/team2_garment_pick.py --grip 700'"
```
