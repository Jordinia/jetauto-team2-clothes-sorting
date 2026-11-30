#!/usr/bin/env python3
# encoding: utf-8
"""
Team 2 Integrated Autonomous SLAM / Patrol + Garment Pick Controller (ROS 1).

Merges Vinay's `jetauto_autonomous_patrol` (explore_lite + AMCL + move_base
serpentine waypoint patrol) with `team2_garment_pick` and verified macro pickup
(`team2_garment_macro_backup`), enforcing:
  - Safe footprint overrides on /move_base (`safe_footprint_override.yaml`).
  - Canonical ROS 1 interrupt-and-grasp state machine: cancels explore/move_base
    before taking cmd_vel ownership for Orbbec -> wrist visual approach -> arm grab.
  - Pure-NumPy fallback for `route()` if `scipy` is unavailable.
"""

import argparse
import collections
import fcntl
import importlib.util
import math
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

try:
    from scipy.ndimage import distance_transform_edt as _scipy_edt
    from scipy.ndimage import label as _scipy_label
except ImportError:
    _scipy_edt = None
    _scipy_label = None

ROOT = Path.home() / ".ros" / "team2_mission"
ORBBEC_INTERRUPT_HITS = 4
WRIST_INTERRUPT_HITS = 3


def _load_team2_modules():
    """Locate and import `team2_garment_pick` and `team2_garment_macro_backup`."""
    here = Path(__file__).resolve()
    candidates = [
        Path("/home/jetauto/team2_ws/scripts"),
        here.parent,
        here.parent.parent,
        here.parent.parent.parent,
    ]
    found_dir = None
    for d in candidates:
        if (d / "team2_garment_pick.py").is_file() and (d / "team2_garment_macro_backup.py").is_file():
            found_dir = str(d)
            break
    if found_dir is None:
        raise FileNotFoundError(
            "Cannot locate team2_garment_pick.py and team2_garment_macro_backup.py in %s"
            % [str(c) for c in candidates]
        )
    if found_dir not in sys.path:
        sys.path.insert(0, found_dir)

    def _imp(name):
        spec = importlib.util.spec_from_file_location(name, os.path.join(found_dir, name + ".py"))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod

    return _imp("team2_garment_pick"), _imp("team2_garment_macro_backup")


def _safe_clearance_mask(free, resolution, clearance):
    """Exact clearance mask using scipy EDT when present, else exact circular dilation fallback."""
    if _scipy_edt is not None:
        return (_scipy_edt(np.pad(free, 1))[1:-1, 1:-1] * resolution) >= clearance

    rad_cells = int(math.ceil(clearance / float(resolution)))
    padded = np.pad(~free, rad_cells, mode="constant", constant_values=True)
    h, w = free.shape
    unsafe = np.zeros((h, w), dtype=bool)
    thresh_sq = (clearance / float(resolution)) ** 2
    for dy in range(-rad_cells, rad_cells + 1):
        for dx in range(-rad_cells, rad_cells + 1):
            if (dy * dy + dx * dx) < thresh_sq:
                y0 = rad_cells + dy
                x0 = rad_cells + dx
                unsafe |= padded[y0 : y0 + h, x0 : x0 + w]
    return ~unsafe


def _connected_component_mask(binary_mask, start_yx):
    """Return boolean mask of 4-connected component containing `start_yx`."""
    if _scipy_label is not None:
        regions, _ = _scipy_label(binary_mask)
        sy, sx = start_yx
        if not (0 <= sy < binary_mask.shape[0] and 0 <= sx < binary_mask.shape[1]) or not regions[sy, sx]:
            return None
        return regions == regions[sy, sx]

    h, w = binary_mask.shape
    sy, sx = start_yx
    if not (0 <= sy < h and 0 <= sx < w) or not binary_mask[sy, sx]:
        return None
    comp = np.zeros((h, w), dtype=bool)
    comp[sy, sx] = True
    q = collections.deque([(sy, sx)])
    while q:
        cy, cx = q.popleft()
        for ny, nx in ((cy - 1, cx), (cy + 1, cx), (cy, cx - 1), (cy, cx + 1)):
            if 0 <= ny < h and 0 <= nx < w and binary_mask[ny, nx] and not comp[ny, nx]:
                comp[ny, nx] = True
                q.append((ny, nx))
    return comp


def route(grid, resolution, start, clearance, spacing):
    """Compute clearance-safe serpentine patrol waypoints reachable from `start` (row, col)."""
    free = grid == 0
    free_comp = _connected_component_mask(free, start)
    if free_comp is None:
        raise RuntimeError("Robot pose is outside free space; verify localization.")
    safe_all = _safe_clearance_mask(free, resolution, clearance)
    seed = start
    if not safe_all[seed]:
        ys, xs = np.where(safe_all & free_comp)
        if not ys.size:
            raise RuntimeError("No clearance-safe free space reachable from robot pose; reduce clearance.")
        idx = int(np.argmin((ys - start[0]) ** 2 + (xs - start[1]) ** 2))
        seed = (int(ys[idx]), int(xs[idx]))
    safe = _connected_component_mask(safe_all, seed)
    if safe is None:
        raise RuntimeError("Robot pose is outside clearance-safe free space; verify localization or clearance.")

    step = max(1, round(spacing / resolution))
    points = []
    for y in range(0, grid.shape[0], step):
        row = [(y, x) for x in range(0, grid.shape[1], step) if safe[y, x]]
        if (y // step) % 2:
            row.reverse()
        points.extend(row)
    if not points:
        raise RuntimeError("No patrol waypoints; reduce spacing.")
    return points


def _quat_mul(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def _quat_rotate(q, v):
    qx, qy, qz, qw = q
    vx, vy, vz = v
    t = _quat_mul((qx, qy, qz, qw), (vx, vy, vz, 0.0))
    rx, ry, rz, _ = _quat_mul(t, (-qx, -qy, -qz, qw))
    return (rx, ry, rz)


def _compose_tf(a, b):
    pa, qa = a[:3], a[3:]
    pb, qb = b[:3], b[3:]
    rb = _quat_rotate(qa, pb)
    return (pa[0] + rb[0], pa[1] + rb[1], pa[2] + rb[2]) + _quat_mul(qa, qb)


def _resolve_tf_chain(edges, source_frame, target_frame):
    """Resolve source->target transform from directed (parent, child) edge tuples without _tf2.so."""
    src = source_frame.lstrip("/")
    dst = target_frame.lstrip("/")
    ident = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    if src == dst:
        return ident
    seen = {src}
    q = collections.deque([(src, ident)])
    while q:
        frame, acc = q.popleft()
        for (parent, child), edge_tf in edges.items():
            if parent != frame or child in seen:
                continue
            nxt = _compose_tf(acc, edge_tf)
            if child == dst:
                return nxt
            seen.add(child)
            q.append((child, nxt))
    return None


def _save_slam_map(prefix):
    subprocess.run(
        ["rosrun", "map_server", "map_saver", "-f", str(prefix), "map:=/map"],
        check=True,
        timeout=30,
    )


def _run_approach_and_pick(args, gp, gmb, rospy, latest, latest_lock, joints_pub, cmd_pub, debug_pub, state, wrist_floor_lab, Image, Twist):
    """Take exclusive cmd_vel ownership after move_base stops and execute garment pick."""
    stop_px = (
        tuple(int(v.strip()) for v in args.stop_pixel.split(","))
        if args.stop_pixel
        else gp.DEFAULT_STOP_PIXELS[args.pick_reach]
    )
    grip_pulse = gp.clamp(args.grip, gp.GRIPPER_MIN, gp.GRIPPER_MAX)
    pick_pose = gp.PICK_POSES[args.pick_reach]
    carry_pose = gp.CARRY_POSES["high"]

    def stop_wheels():
        for _ in range(5):
            cmd_pub.publish(Twist())
            time.sleep(0.03)

    def obstacle_active(vx):
        if state["near"] > gp.NEAR_PIXELS and vx > 0.0:
            return True
        if (time.time() - state["scan_ts"]) < gp.SCAN_STALE_S and state["scan_blocked"] and vx > 0.0:
            return True
        return False

    def drive(vx=0.0, wz=0.0):
        if args.no_drive_pick:
            return
        t = Twist()
        if obstacle_active(vx):
            cmd_pub.publish(t)
            return
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        cmd_pub.publish(t)

    stop_wheels()
    phase = "search"
    t0 = time.time()
    last_log = 0.0
    last_orb = None
    wrist_hits = 0
    settle_hits = 0
    wrist_lost = 0
    last_color = None

    while not rospy.is_shutdown():
        loop_t = time.time()
        with latest_lock:
            orb_m = latest.get(gp.ORB_RGB)
            dep_m = latest.get(gp.ORB_DEPTH)
            wri_m = latest.get(gp.WRIST)
        if orb_m is None or dep_m is None or wri_m is None:
            time.sleep(0.05)
            continue

        orb = gp.ros_image_to_bgr(orb_m)
        wrist = gp.ros_image_to_bgr(wri_m)
        depth = gp.ros_depth_to_m(dep_m)
        if orb is None or wrist is None or depth is None:
            time.sleep(0.05)
            continue

        near_roi = depth[60:320, 160:480]
        state["near"] = int(((near_roi > 0.2) & (near_roi < gp.NEAR_MM / 1000.0)).sum())
        g_w = gp.find_wrist(wrist, floor_lab=wrist_floor_lab, min_y=gp.WRIST_MIN_Y)
        if g_w is not None:
            last_color = g_w["color"]
        wrist_hits = wrist_hits + 1 if g_w is not None else 0
        g_o = None
        note = ""

        if phase == "search":
            if wrist_hits >= gp.WRIST_HITS:
                drive(0.0, 0.0)
                phase = "grab"
                t0 = time.time()
                settle_hits = 0
                wrist_lost = 0
            else:
                g_o = gp.find_orbbec(orb, depth)
                if g_o is not None:
                    b = g_o["bearing"]
                    last_orb = (g_o, time.time())
                    if abs(b) > gp.TURN_FIRST:
                        drive(0.0, math.copysign(max(0.18, min(0.40, 1.5 * abs(b))), b))
                    else:
                        drive(gp.DRIVE_SPEED, 1.5 * b)
                    note = "approach orbbec bearing=%+.0f deg" % math.degrees(b)
                elif (
                    last_orb
                    and (last_orb[0]["box"][1] + last_orb[0]["box"][3]) >= gp.ORB_ROBOT_BOX[1] - 5
                    and (time.time() - last_orb[1]) < gp.BLIND_S
                ):
                    drive(gp.BLIND_SPEED, 0.0)
                    note = "creeping below Orbbec view"
                else:
                    drive(0.0, 0.0)
                    note = "lost garment during approach"
                if (time.time() - t0) > gp.SEARCH_TIMEOUT_S and not args.no_drive_pick:
                    stop_wheels()
                    return False
        else:
            if g_w is None:
                drive(0.0, 0.0)
                settle_hits = 0
                wrist_lost += 1
                note = "wrist lost (%d/%d)" % (wrist_lost, gp.WRIST_LOST_LIMIT)
                if wrist_lost >= gp.WRIST_LOST_LIMIT:
                    stop_wheels()
                    return False
            else:
                wrist_lost = 0
                vx, wz, settled = gp.compute_wrist_approach_cmd(
                    g_w["cx"], g_w["cy"], stop_px[0], stop_px[1], args.tol_x, args.tol_y
                )
                err_x = g_w["cx"] - stop_px[0]
                err_y = g_w["cy"] - stop_px[1]
                if settled:
                    settle_hits += 1
                    drive(0.0, 0.0)
                    note = "settled (%+.0f,%+.0f) %d/%d" % (err_x, err_y, settle_hits, gp.SETTLE_HITS)
                    if not args.no_drive_pick and settle_hits >= gp.SETTLE_HITS:
                        stop_wheels()
                        if args.pick_mode == "macro-t":
                            return gmb.macro_take_and_carry_right(rospy, joints_pub, grip_pulse, 2)
                        return gp.execute_grab_sequence(rospy, joints_pub, pick_pose, carry_pose, grip_pulse, 2)
                    if args.no_drive_pick and settle_hits >= gp.SETTLE_HITS:
                        print("[NO-DRIVE-PICK] Settled cleanly inside stop box.", flush=True)
                        return False
                else:
                    settle_hits = 0
                    drive(vx, wz)
                    note = "wrist approach err=(%+.0f,%+.0f)" % (err_x, err_y)
            if (time.time() - t0) > gp.GRAB_TIMEOUT_S and not args.no_drive_pick:
                stop_wheels()
                return False

        import cv2
        w_vis = gp.draw(wrist, g_w, "wrist")
        sx, sy = stop_px
        cv2.rectangle(w_vis, (sx - args.tol_x, sy - args.tol_y), (sx + args.tol_x, sy + args.tol_y), (255, 0, 255), 2)
        cv2.drawMarker(w_vis, (sx, sy), (255, 0, 255), cv2.MARKER_CROSS, 16, 2)
        vis = np.hstack((gp.draw(orb, g_o, "Orbbec [pick]"), w_vis))
        cv2.putText(vis, note, (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        vis = cv2.resize(vis, (640, 240), interpolation=cv2.INTER_AREA)
        debug_pub.publish(Image(height=240, width=640, encoding="bgr8", step=640 * 3, data=vis.tobytes()))

        if (time.time() - last_log) > 1.0:
            print("[PICK:%s] %s" % (phase, note), flush=True)
            last_log = time.time()
        time.sleep(max(0.0, 0.1 - (time.time() - loop_t)))

    stop_wheels()
    return False


def self_check():
    import xml.etree.ElementTree as ET

    pkg_dir = Path(__file__).resolve().parent.parent
    gp, gmb = _load_team2_modules()
    assert hasattr(gp, "find_orbbec") and hasattr(gp, "find_wrist")
    assert hasattr(gmb, "macro_take_and_carry_right")

    # Test route() on a 40x40 synthetic map with central obstacle block
    grid = np.zeros((40, 40), dtype=np.int8)
    grid[15:25, 18:22] = 100
    pts = route(grid, 0.05, (4, 4), clearance=0.20, spacing=0.35)
    assert len(pts) > 5, pts
    # Confirm serpentine alternation across y rows
    step = max(1, round(0.35 / 0.05))
    ys = sorted({y for y, _ in pts})
    assert len(ys) >= 2
    first_row = [x for y, x in pts if y == ys[0]]
    second_row = [x for y, x in pts if y == ys[1]]
    assert first_row == sorted(first_row, reverse=bool((ys[0] // step) % 2)), first_row
    assert second_row == sorted(second_row, reverse=bool((ys[1] // step) % 2)), second_row
    assert ((ys[0] // step) % 2) != ((ys[1] // step) % 2), (ys[0], ys[1])

    # Confirm occupied obstacle pose raises RuntimeError and near-wall free pose snaps cleanly
    failed = False
    try:
        route(grid, 0.05, (18, 20), clearance=0.20, spacing=0.35)
    except RuntimeError:
        failed = True
    assert failed, "Expected RuntimeError inside obstacle cell"
    assert len(route(grid, 0.05, (16, 17), clearance=0.20, spacing=0.35)) > 5

    # Validate XML files and YAML config syntax
    for rel in ("package.xml", "launch/explore_and_pick.launch", "launch/patrol_and_pick.launch"):
        ET.parse(str(pkg_dir / rel))

    yaml_text = (pkg_dir / "config/safe_footprint_override.yaml").read_text(encoding="utf-8")
    try:
        import yaml
        cfg = yaml.safe_load(yaml_text)
        assert cfg["global_costmap"]["footprint"]
        assert cfg["TebLocalPlannerROS"]["footprint_model"]["type"] == "polygon"
    except ImportError:
        assert "TebLocalPlannerROS:" in yaml_text and "footprint:" in yaml_text

    # Validate pure-Python TF chain composition (map -> odom rotated +90 deg -> base_footprint +2m x)
    s45 = math.sin(math.pi / 4.0)
    c45 = math.cos(math.pi / 4.0)
    tf_map = {
        ("/map", "odom"): (1.0, 0.0, 0.0, 0.0, 0.0, s45, c45),
        ("odom", "/base_footprint"): (2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    }
    res_tf = _resolve_tf_chain(
        {(p.lstrip("/"), c.lstrip("/")): v for (p, c), v in tf_map.items()},
        "map",
        "base_footprint",
    )
    assert res_tf is not None
    assert abs(res_tf[0] - 1.0) < 1e-6 and abs(res_tf[1] - 2.0) < 1e-6 and abs(res_tf[5] - s45) < 1e-6, res_tf
    assert _resolve_tf_chain({}, "map", "base_footprint") is None

    print("team2_mission self-check ok")


def parse_args():
    p = argparse.ArgumentParser(description="Team 2 integrated SLAM explore / AMCL patrol + garment pick controller")
    p.add_argument("--self-check", action="store_true", help="Run offline unit checks and exit")
    p.add_argument("command", nargs="?", choices=["explore-pick", "patrol-pick", "save", "stop", "maps"], default="explore-pick")
    p.add_argument("name", nargs="?", default="room1")
    p.add_argument("--sim", action="store_true")
    p.add_argument("--loops", type=int, default=1, help="Patrol loops (0 = infinite, default: 1)")
    p.add_argument("--spacing", type=float, default=0.65, help="Patrol grid spacing m (default: 0.65)")
    p.add_argument("--clearance", type=float, default=0.32, help="Patrol obstacle clearance m (default: 0.32)")
    p.add_argument("--timeout", type=float, default=90.0, help="Per-waypoint move_base timeout s (default: 90)")
    p.add_argument("--pose", nargs=3, type=float, metavar=("X", "Y", "YAW"), help="Initial map pose for patrol-pick")
    p.add_argument("--no-pick", action="store_true", help="Pure explore/patrol without garment vision interrupt")
    p.add_argument("--no-drive-pick", action="store_true", help="Cancel nav on detection but do not drive/grab")
    p.add_argument("--pick-mode", choices=["macro-t", "auto"], default="macro-t", help="Arm grab routine on settle (default: macro-t)")
    p.add_argument("--pick-reach", choices=["far", "close", "max-far"], default="far", help="Pickup pose preset (default: far)")
    p.add_argument("--stop-pixel", help="Override wrist stop pixel x,y")
    p.add_argument("--grip", type=int, default=700, help="Gripper close pulse [200..700] (default: 700)")
    p.add_argument("--tol-x", type=int, default=28, help="Wrist stop x tolerance px (default: 28)")
    p.add_argument("--tol-y", type=int, default=24, help="Wrist stop y tolerance px (default: 24)")
    p.add_argument("--continue-after-pick", action="store_true", help="Resume remaining patrol waypoints after grab (patrol-pick)")
    return p.parse_args()


def main():
    args = parse_args()
    if args.self_check:
        self_check()
        return

    ROOT.mkdir(parents=True, exist_ok=True)
    if not re.fullmatch(r"[A-Za-z0-9_-]+", args.name):
        raise SystemExit("Invalid map name: %s" % args.name)
    if min(args.spacing, args.clearance, args.timeout) <= 0 or args.loops < 0:
        raise SystemExit("Invalid numeric settings")

    prefix = ROOT / args.name
    yaml_path = prefix.with_suffix(".yaml")
    pgm_path = prefix.with_suffix(".pgm")

    if args.command == "maps":
        print("\n".join(x.stem for x in ROOT.glob("*.yaml") if x.with_suffix(".pgm").exists()))
        return

    if args.command == "stop":
        with open(str(ROOT / "mission.lock"), "a") as guard:
            try:
                fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                pass
            else:
                raise RuntimeError("No active mission")
            pid = int((ROOT / "mission.pid").read_text().strip())
            os.kill(pid, signal.SIGINT)
            return

    if args.command == "save":
        if (ROOT / "mission.mode").read_text().strip() != "explore-pick " + args.name:
            raise RuntimeError("Save requires matching active explore-pick map name")
        subprocess.run(["rosnode", "kill", "/explore"], check=False)
        _save_slam_map(prefix)
        return

    lock = open(str(ROOT / "mission.lock"), "w")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    (ROOT / "mission.pid").write_text(str(os.getpid()))
    (ROOT / "mission.mode").write_text(args.command + " " + args.name)

    gp, gmb = _load_team2_modules()
    child = None
    client = None
    cmd_pub = None
    try:
        if args.command == "explore-pick" and (yaml_path.exists() or pgm_path.exists()):
            raise RuntimeError("Map %s exists; choose a new name." % args.name)
        if args.command == "patrol-pick" and (not yaml_path.exists() or not pgm_path.exists() or args.pose is None):
            raise RuntimeError("Saved map in ~/.ros/team2_mission and --pose X Y YAW required.")

        launch_name = "explore_and_pick.launch" if args.command == "explore-pick" else "patrol_and_pick.launch"
        launch_arg = ("prefix:=" + str(prefix)) if args.command == "explore-pick" else ("map_file:=" + str(yaml_path))
        child = subprocess.Popen(
            ["roslaunch", "team2_autonomous_mission", launch_name, launch_arg, "sim:=" + str(args.sim).lower()],
            start_new_session=True,
        )

        import actionlib
        import cv2
        import rosgraph
        import rospy
        import threading
        from actionlib_msgs.msg import GoalStatus
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
        from hiwonder_servo_msgs.msg import MultiRawIdPosDur
        from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
        from nav_msgs.msg import OccupancyGrid
        from nav_msgs.srv import GetPlan
        from sensor_msgs.msg import Image, LaserScan
        from tf2_msgs.msg import TFMessage

        deadline = time.monotonic() + 45.0
        while not rosgraph.is_master_online():
            if child.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("ROS master unavailable")
            time.sleep(0.5)

        rospy.init_node("team2_mission", disable_signals=True)
        cmd_pub = rospy.Publisher("/jetauto_controller/cmd_vel", Twist, queue_size=1)
        joints_pub = rospy.Publisher("/servo_controllers/port_id_1/multi_id_pos_dur", MultiRawIdPosDur, queue_size=1)
        debug_pub = rospy.Publisher("~image_result", Image, queue_size=1)
        client = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
        if not client.wait_for_server(rospy.Duration(45)):
            raise RuntimeError("move_base unavailable")

        latest = {}
        latest_lock = threading.Lock()
        state = {"near": 0, "scan_blocked": False, "scan_ts": 0.0}
        scan_time = [0.0]

        def img_cb(topic):
            def _cb(m):
                with latest_lock:
                    latest[topic] = m
            rospy.Subscriber(topic, Image, _cb, queue_size=1, buff_size=2 ** 24)

        if not args.no_pick:
            for t in (gp.ORB_RGB, gp.ORB_DEPTH, gp.WRIST):
                img_cb(t)

        def scan_cb(msg):
            scan_time[0] = time.monotonic()
            arr = np.asarray(msg.ranges, dtype=np.float32)
            if arr.size == 0:
                return
            angles = msg.angle_min + np.arange(arr.size, dtype=np.float32) * msg.angle_increment
            front = arr[np.abs(angles) <= math.radians(35)]
            valid = front[np.isfinite(front) & (front > msg.range_min)]
            state["scan_blocked"] = int(((valid >= gp.SCAN_MIN_M) & (valid <= gp.SCAN_MAX_M)).sum()) >= gp.SCAN_HITS
            state["scan_ts"] = time.time()

        rospy.Subscriber(gp.SCAN_TOPIC, LaserScan, scan_cb, queue_size=1)

        wrist_floor_lab = None
        if not args.no_pick:
            t_end = time.monotonic() + 15.0
            while len(latest) < 3 and time.monotonic() < t_end and not rospy.is_shutdown():
                time.sleep(0.1)
            if len(latest) < 3:
                raise RuntimeError("Missing cameras for garment pick: %s" % sorted({gp.ORB_RGB, gp.ORB_DEPTH, gp.WRIST} - set(latest)))
            gp.send_arm_pose(joints_pub, gmb.J1_CENTER, gmb.POSE_OBSERVE_WRIST, gmb.GRIPPER_MIN, 2)
            time.sleep(2.5)
            samples = []
            cal_mask = None
            for _ in range(8):
                with latest_lock:
                    w_m = latest.get(gp.WRIST)
                bgr = None if w_m is None else gp.ros_image_to_bgr(w_m)
                if bgr is not None:
                    if cal_mask is None:
                        cal_mask = gp.wrist_calibration_mask(bgr.shape[0], bgr.shape[1])
                    samples.append(gp.compute_floor_lab(bgr, cal_mask))
                time.sleep(0.08)
            if samples:
                wrist_floor_lab = np.median(np.stack(samples, axis=0), axis=0).astype(np.float32)
                print("[MISSION] Calibrated wrist floor LAB=%s" % [round(float(x), 1) for x in wrist_floor_lab], flush=True)

        def check_garment_interrupt(orb_hits, wri_hits):
            if args.no_pick:
                return 0, 0, False
            with latest_lock:
                orb_m = latest.get(gp.ORB_RGB)
                dep_m = latest.get(gp.ORB_DEPTH)
                wri_m = latest.get(gp.WRIST)
            if orb_m is None or dep_m is None or wri_m is None:
                return orb_hits, wri_hits, False
            orb = gp.ros_image_to_bgr(orb_m)
            wrist = gp.ros_image_to_bgr(wri_m)
            depth = gp.ros_depth_to_m(dep_m)
            if orb is None or wrist is None or depth is None:
                return orb_hits, wri_hits, False
            g_o = gp.find_orbbec(orb, depth)
            g_w = gp.find_wrist(wrist, floor_lab=wrist_floor_lab, min_y=gp.WRIST_MIN_Y)
            orb_hits = orb_hits + 1 if g_o is not None else 0
            wri_hits = wri_hits + 1 if g_w is not None else 0
            vis = np.hstack((gp.draw(orb, g_o, "Orbbec [nav]"), gp.draw(wrist, g_w, "wrist [nav]")))
            vis = cv2.resize(vis, (640, 240), interpolation=cv2.INTER_AREA)
            debug_pub.publish(Image(height=240, width=640, encoding="bgr8", step=640 * 3, data=vis.tobytes()))
            triggered = (orb_hits >= ORBBEC_INTERRUPT_HITS) or (wri_hits >= WRIST_INTERRUPT_HITS)
            return orb_hits, wri_hits, triggered

        if args.command == "explore-pick":
            print("[EXPLORE-PICK] Exploring & scanning for garments...", flush=True)
            orb_hits = 0
            wri_hits = 0
            exp_t0 = time.monotonic()
            while child.poll() is None and not rospy.is_shutdown():
                if (time.monotonic() - exp_t0) > 15.0 and (time.monotonic() - scan_time[0]) > 4.0:
                    raise RuntimeError("LiDAR data stale (/scan missing; check /dev/lidar and USB power/control)")
                if yaml_path.exists() and pgm_path.exists() and yaml_path.stat().st_size and pgm_path.stat().st_size:
                    time.sleep(1.5)
                    print("[EXPLORE-PICK] Exploration map saved:", yaml_path, flush=True)
                    return
                orb_hits, wri_hits, trig = check_garment_interrupt(orb_hits, wri_hits)
                if trig:
                    print("[EXPLORE-PICK] Garment spotted! Stopping explore & move_base...", flush=True)
                    subprocess.run(["rosnode", "kill", "/explore"], check=False)
                    client.cancel_all_goals()
                    client.wait_for_result(rospy.Duration(3.0))
                    picked = _run_approach_and_pick(
                        args, gp, gmb, rospy, latest, latest_lock, joints_pub, cmd_pub, debug_pub, state, wrist_floor_lab, Image, Twist
                    )
                    print("[EXPLORE-PICK] Pick result=%s; saving map to %s..." % (picked, prefix), flush=True)
                    _save_slam_map(prefix)
                    return
                time.sleep(0.2)
            raise RuntimeError("Exploration exited before map save or garment pick")

        # ---------------- patrol-pick ----------------
        m = rospy.wait_for_message("/map", OccupancyGrid, timeout=30)
        initial = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=1, latch=True)
        d0 = time.monotonic() + 15.0
        while initial.get_num_connections() == 0:
            if time.monotonic() > d0:
                raise RuntimeError("AMCL unavailable")
            time.sleep(0.1)
        imsg = PoseWithCovarianceStamped()
        imsg.header.frame_id = "map"
        imsg.header.stamp = rospy.Time.now()
        px, py, pyaw = args.pose
        imsg.pose.pose.position.x = px
        imsg.pose.pose.position.y = py
        imsg.pose.pose.orientation.z = math.sin(pyaw / 2.0)
        imsg.pose.pose.orientation.w = math.cos(pyaw / 2.0)
        imsg.pose.covariance[0] = imsg.pose.covariance[7] = 0.04
        imsg.pose.covariance[35] = 0.07
        initial.publish(imsg)
        time.sleep(2.0)

        pose = rospy.wait_for_message("/amcl_pose", PoseWithCovarianceStamped, timeout=20)
        if max(pose.pose.covariance[0], pose.pose.covariance[7]) > 0.25 or pose.pose.covariance[35] > 0.5:
            raise RuntimeError("AMCL uncertainty too high")

        origin = m.info.origin
        res = m.info.resolution
        if abs(origin.orientation.z) > 1e-6 or abs(origin.orientation.w - 1.0) > 1e-6:
            raise RuntimeError("Rotated maps not supported")
        x0, y0 = origin.position.x, origin.position.y
        pos = pose.pose.pose.position
        grid = np.array(m.data).reshape(m.info.height, m.info.width)
        points = route(grid, res, (math.floor((pos.y - y0) / res), math.floor((pos.x - x0) / res)), args.clearance, args.spacing)
        print("[PATROL-PICK] Generated %d patrol waypoints" % len(points), flush=True)

        tf_edges = {}
        tf_lock = threading.Lock()

        def tf_cb(msg):
            with tf_lock:
                for tr in msg.transforms:
                    key = (tr.header.frame_id.lstrip("/"), tr.child_frame_id.lstrip("/"))
                    t_v = tr.transform.translation
                    r_q = tr.transform.rotation
                    tf_edges[key] = (t_v.x, t_v.y, t_v.z, r_q.x, r_q.y, r_q.z, r_q.w)

        rospy.Subscriber("/tf", TFMessage, tf_cb, queue_size=50)
        rospy.Subscriber("/tf_static", TFMessage, tf_cb, queue_size=20)
        time.sleep(2.0)
        rospy.wait_for_service("/move_base/make_plan", timeout=20)
        plan = rospy.ServiceProxy("/move_base/make_plan", GetPlan)

        cycle = 0
        orb_hits = 0
        wri_hits = 0
        while not rospy.is_shutdown() and (args.loops == 0 or cycle < args.loops):
            reached = 0
            for iy, ix in points:
                if child.poll() is not None:
                    raise RuntimeError("Navigation launch exited")
                tf_res = None
                tf_end = time.monotonic() + 5.0
                while tf_res is None and time.monotonic() < tf_end and not rospy.is_shutdown():
                    with tf_lock:
                        tf_res = _resolve_tf_chain(tf_edges, "map", "base_footprint")
                    if tf_res is None:
                        time.sleep(0.05)
                if tf_res is None:
                    raise RuntimeError("Missing TF map->base_footprint")
                start = PoseStamped()
                start.header.frame_id = "map"
                start.header.stamp = rospy.Time.now()
                start.pose.position.x = tf_res[0]
                start.pose.position.y = tf_res[1]
                start.pose.position.z = tf_res[2]
                start.pose.orientation.x = tf_res[3]
                start.pose.orientation.y = tf_res[4]
                start.pose.orientation.z = tf_res[5]
                start.pose.orientation.w = tf_res[6]

                goal = MoveBaseGoal()
                goal.target_pose.header = start.header
                goal.target_pose.pose.position.x = x0 + (ix + 0.5) * res
                goal.target_pose.pose.position.y = y0 + (iy + 0.5) * res
                goal.target_pose.pose.orientation.w = 1.0
                if not plan(start, goal.target_pose, 0.0).plan.poses:
                    continue
                if time.monotonic() - scan_time[0] > 2.0:
                    raise RuntimeError("LiDAR data stale")

                client.send_goal(goal)
                g_deadline = time.monotonic() + args.timeout
                while not client.wait_for_result(rospy.Duration(0.2)):
                    if time.monotonic() - scan_time[0] > 2.0:
                        raise RuntimeError("LiDAR data stale")
                    orb_hits, wri_hits, trig = check_garment_interrupt(orb_hits, wri_hits)
                    if trig:
                        print("[PATROL-PICK] Garment spotted! Cancelling goal & grabbing...", flush=True)
                        client.cancel_goal()
                        if not client.wait_for_result(rospy.Duration(3.0)):
                            client.cancel_all_goals()
                        picked = _run_approach_and_pick(
                            args, gp, gmb, rospy, latest, latest_lock, joints_pub, cmd_pub, debug_pub, state, wrist_floor_lab, Image, Twist
                        )
                        print("[PATROL-PICK] Pick result=%s" % picked, flush=True)
                        if picked and not args.continue_after_pick:
                            return
                        orb_hits, wri_hits = 0, 0
                        break
                    if time.monotonic() > g_deadline:
                        client.cancel_goal()
                        break

                if client.get_state() == GoalStatus.SUCCEEDED:
                    reached += 1
                else:
                    client.cancel_goal()
                    client.wait_for_result(rospy.Duration(3.0))
            if not reached and not args.continue_after_pick:
                raise RuntimeError("No patrol goals reached")
            cycle += 1
            print("[PATROL-PICK] Cycle %d reached %d of %d" % (cycle, reached, len(points)), flush=True)

    except KeyboardInterrupt:
        print("Stopping mission", flush=True)
    finally:
        if client is not None:
            client.cancel_all_goals()
        if cmd_pub is not None:
            for _ in range(5):
                cmd_pub.publish(Twist())
                time.sleep(0.05)
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                child.wait(timeout=10)
        if (ROOT / "mission.pid").exists():
            (ROOT / "mission.pid").unlink()
        if (ROOT / "mission.mode").exists():
            (ROOT / "mission.mode").unlink()


if __name__ == "__main__":
    main()
