# ArUco Basket Setup & Lab Measurement Guide (`DICT_4X4_50`)

Use this step-by-step guide in the lab to calibrate the exact ArUco square size and camera-to-marker stopping distance before running full autonomous sorting.

- **Marker ID `0`:** Light garment basket (arm carries **left up**, `J1 = 850`)
- **Marker ID `1`:** Dark garment basket (arm carries **right up**, `J1 = 150`)

---

## 1. Prepare and Measure the Printed Markers

1. Print both PDFs (`ID 0` and `ID 1`) at **100% scale** on matte white paper.
2. Measure the **outer black square** edge length with a ruler in meters (for example, `10.0 cm = 0.10`, `15.0 cm = 0.15`). Exclude the white border when measuring.
3. Glue or tape the sheets flat onto rigid cardboard backing (tape behind or outside the black border, never over the black square).
4. Mount each marker vertically on a rigid non-twisting stick attached to the **back edge** of its basket, facing open floor, with the **marker center ~45 to 50 cm above the floor** (near Orbbec camera height `43.7 cm`).

---

## 2. Deploy Latest Code and Verify OpenCV ArUco

Run from Windows PowerShell on your laptop (`robot_413` / `tensorflow_good`):

```powershell
$IP = "192.168.0.139"   # Replace with JetAuto's current IP
cd D:\JOB\NTU\Projects\Class\Robotics\team2_clothes_sorting
git pull origin main

scp scripts/team2_garment_pick.py scripts/team2_garment_macro_backup.py scripts/team2_manual_arm_wasd.py scripts/team2_return_and_drop_basket.py jetauto@${IP}:/home/jetauto/team2_ws/scripts/
scp -r team2_autonomous_mission jetauto@${IP}:/home/jetauto/team2_ws/src/
ssh -t jetauto@${IP} "zsh -c 'source ~/.zshrc; chmod +x ~/team2_ws/scripts/*.py ~/team2_ws/src/team2_autonomous_mission/scripts/team2_mission.py; cd ~/team2_ws && catkin_make'"
```

Confirm OpenCV has `cv2.aruco` and check offline unit checks on the Nano:

```powershell
ssh jetauto@${IP} "zsh -c 'source ~/.zshrc; python3 -c \"import cv2; print(cv2.__version__, hasattr(cv2, \\\"aruco\\\"))\"; python3 ~/team2_ws/scripts/team2_garment_pick.py --self-check; python3 ~/team2_ws/src/team2_autonomous_mission/scripts/team2_mission.py --self-check'"
```

---

## 3. Measure Exact Stopping Distance (`--basket-stop-dist`)

Why this step matters: when dropping clothes (`DROP_POSES["basket"]`), the gripper reaches `+30.4 cm` ahead of the front bumper, while the Orbbec camera sits `~31 cm` behind the front bumper. Stopping the camera `~70 to 85 cm` away from a back-edge marker normally puts the front bumper right in front of the basket and the gripper centered over the basket opening.

1. Start base sensors + video stream on the JetAuto:
   ```powershell
   # Terminal 1
   ssh -t jetauto@${IP} "sudo systemctl stop start_app_node && echo on | sudo tee /sys/bus/usb/devices/1-2*/power/control && zsh -c 'source ~/.zshrc; roslaunch jetauto_slam jetauto_robot.launch robot_name:=/ master_name:=/ set_pose:=false'"

   # Terminal 2
   ssh -t jetauto@${IP} "zsh -c 'source ~/.zshrc; rosrun web_video_server web_video_server'"
   ```
   Open in browser: `http://<ROBOT_IP>:8080/stream_viewer?topic=/team2_garment_pick/image_result`

2. Start the stationary ArUco range reader (wheels and arm do not move), substituting your ruler-measured black square width (`0.10` or `0.15`):
   ```powershell
   # Terminal 3
   ssh -t jetauto@${IP} "zsh -c 'source ~/.zshrc; python3 /home/jetauto/team2_ws/scripts/team2_garment_pick.py --test-aruco --marker-size 0.10'"
   ```

3. Place the robot **square in front of the basket** by hand at the spot where `DROP_POSES["basket"]` releases cleanly inside the basket opening without hitting the rim or pole.
   - To check the arm drop pose at that spot safely, stop Terminal 3 (`Ctrl+C`) and fold/extend with `team2_manual_arm_wasd.py` or test holding a shirt.

4. Read the printed line in Terminal 3 while parked at that exact drop spot:
   ```text
   [ARUCO-TEST] ID0(light) dist=0.742m depth=0.741 pnp=0.755 src=depth+pnp cx=318 cy=212 ...
   ```
   Record **`dist=0.XXXm`** (and verify `depth` matches a ruler/tape measure from the Orbbec front face to the ArUco card within ~2 cm). That `dist` value is your exact **`--basket-stop-dist`** (for example, `0.74`).

5. **Carry visibility check:** Set a light shirt in the gripper with arm left up (`J1 = 850`) and a dark shirt with arm right up (`J1 = 150`). Confirm both ID `0` and ID `1` stay unobstructed in the Orbbec overlay stream at `0.7 m`, `1.0 m`, `1.5 m`, and `2.0 m`. If hanging fabric blocks the marker at the stop spot, raise the marker 5 cm or rotate/angle the pole slightly outward.

---

## 4. Check Basket Rim Clearance Against LiDAR (`--basket-front-stop`)

In `jetauto_pro.urdf`, the RPLIDAR A1 turret (`lidar_link`) sits at **`z = 0.1284 m` (`12.84 cm`)** above `base_footprint`. Shallow **8 to 10 cm** white baskets sit **below the horizontal laser plane** (only the rear card post or cardboard wall behind the basket sits high enough for the LiDAR beam).
- Before trusting `--basket-front-stop` (default **`0.22 m`** from `base_footprint`) to catch the basket edge, inspect RViz2 in person and verify whether live red `/scan` dots appear on your basket front rim.
- Even when the shallow rim passes beneath `/scan`, `team2_mission.py` protects the basket area by skipping patrol waypoints and floor garment detections within **`--basket-exclude-radius`** (default **`0.55 m`** around confirmed basket poses), stopping visually at `--basket-stop-dist`, and rejecting oblique approaches beyond **`--basket-max-yaw-deg`** (default **`35.0`** deg).
- If a taller basket or marker stand triggers a front LiDAR pause a few centimeters before your ideal drop spot, measure from chassis center (`base_footprint`) to the basket front rim and adjust `--basket-front-stop` (for example, `0.20`).
- Also confirm in WSL2 RViz2 (`Baskets` MarkerArray on `/team2_mission/baskets`) that **`LIGHT (ID 0)`** (yellow cube) and **`DARK (ID 1)`** (blue cube) appear in `/map` during mapping and patrol, and a green staging sphere appears before docking.

---

## 5. Run Full Autonomous Sorting + Moved-Basket Test

Close the standalone sensor terminals from Section 3 first so `team2_mission.py` can launch cleanly, then run with your calibrated flags:

```powershell
.\run_lab_demo.ps1 -RobotIp $IP -MarkerSize 0.10 -BasketStopDist 0.75 -BasketFrontStop 0.22 -BasketMaxYawDeg 35 -BasketExcludeRadius 0.55
```

(`run_lab_demo.ps1` also accepts `-DeliveryMode basket|home`; it defaults to `basket`.)

Or launch manually on the robot with your measured values:

```powershell
ssh -t jetauto@${IP} "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py auto arena_dec8 --rosbridge --marker-size 0.10 --basket-stop-dist 0.75 --basket-front-stop 0.22 --basket-max-yaw-deg 35 --basket-exclude-radius 0.55'"
```

1. **Static test:** Keep the floor empty and baskets clearly visible during Phase 1 mapping so RViz2 marks both ID `0` and ID `1`. Once `[AUTO] Phase 3: Entering looping patrol` prints, drop a light and dark garment. Verify Light goes **arm left up (`J1=850`) -> ID 0**, and Dark goes **arm right up (`J1=150`) -> ID 1**, then resumes patrolling.
2. **Moved-basket test:** While the robot patrols or approaches a garment, physically move one basket to a new wall spot inside the arena. When the robot drives to the old cached spot (or sees it elsewhere during patrol), verify RViz2 clears the stale marker, searches the arena holding the garment (`J1` stays up, garment interrupt paused), locks onto the moved ArUco ID, docks, drops, and resumes patrol.
