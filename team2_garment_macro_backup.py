#!/usr/bin/env python3
# encoding: utf-8
"""
Team 2 Backup Garment Detection + Verified Macro Pick Controller for Hiwonder JetAuto Pro.

Use when closed-loop `team2_garment_pick.py` wrist PID fails to seat the garment
or when human-verified 1-button macro pickup (`t` / `y`) is preferred:
  1. Interactive Assisted Mode (default, requires `ssh -t`):
     - Streams /team2_garment_macro_backup/image_result (640x240) with Orbbec +
       wrist detections, magenta target window, and `READY TO PRESS t` banner.
     - Safe manual WASD (`w/s/a/d`, `SPACE`/`x` instant stop), `g` auto-nudge
       to target pixel (aborts on any key/lost target), `t` TAKE & CARRY RIGHT,
       and `y` DROP & RESET macros matching `team2_manual_arm_wasd.py`.
  2. Autonomous Approach + Macro Pick (`--auto-approach`, optional `--no-drive`):
     - Drives Orbbec -> wrist closed-loop approach (`compute_wrist_approach_cmd`),
       settles inside (--tol-x, --tol-y), stops wheels, and runs `macro_take_and_carry_right`.

Live view: http://<robot-ip>:8080/stream_viewer?topic=/team2_garment_macro_backup/image_result
"""

import argparse
import math
import os
import signal
import sys
import threading
import time

import cv2
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import team2_garment_pick as gp  # noqa: E402

if os.name != "nt":
    import select
    import termios
    import tty

# Verified Team 2 macro poses matching team2_manual_arm_wasd.py
GRIPPER_MIN = 200
GRIPPER_MAX = 700
SERVO_MIN = 0
SERVO_MAX = 1000

J1_CENTER = 500
J1_RIGHT = 150  # Light / White basket side
J1_LEFT = 850   # Dark / Colored basket side

POSE_UP_JOINTS = {2: 375, 3: 435, 4: 575, 5: 500}         # High & forward carry
POSE_UP_CAM_JOINTS = {2: 700, 3: 15, 4: 315, 5: 500}      # Compact wide-view center (ID4=315)
POSE_OBSERVE_WRIST = {2: 700, 3: 15, 4: 315, 5: 500}      # Default observe wrist detection pose (ID4=315)
POSE_DOWN_JOINTS = {2: 173, 3: 307, 4: 395, 5: 500}       # Far floor pickup (x=0.320m, z=0.030m)
POSE_BASKET_DROP_JOINTS = {2: 160, 3: 500, 4: 500, 5: 500}  # Max-forward drop (+30.4cm ahead)

HELP_BANNER = """
====================================================================
  Team 2 Backup Garment Detector + Verified Macro Pick (`t` / `y`)
====================================================================
  WHEELS:
    w / s        : Forward / Backward (--linear, default 0.14 m/s)
    a / d        : Rotate Left / Right (--angular, default 0.40 rad/s)
    SPACE or x   : STOP WHEELS IMMEDIATELY (zero Twist)
    g            : Auto-nudge onto magenta stop pixel (any key aborts)

  VERIFIED MACROS & POSES:
    t            : TAKE & CARRY RIGHT (far pickup -> grip -> high -> J1=150)
    y            : DROP & RESET (center 500 -> max fwd +30.4cm -> open -> compact)
    0 or h       : Observe wrist pose (J1=500, ID4=315, open)
    o            : Compact wide-view pose (J1=500, ID4=315, open)
    b            : Recalibrate frozen wrist floor LAB (keep view empty)
    Ctrl+C       : Stop wheels cleanly and exit
====================================================================
"""


def clamp_duration(duration_sec):
    """Enforce integer seconds >= 1 for Hiwonder bus servo duration packets."""
    return max(1, int(round(duration_sec)))


def macro_take_and_carry_right(rospy, joints_pub, grip_pulse=700, dur_s=2):
    """Execute verified Team 2 TAKE & CARRY RIGHT macro using integer durations."""
    dur = clamp_duration(dur_s)
    gp_val = gp.clamp(grip_pulse, GRIPPER_MIN, GRIPPER_MAX)

    print("[MACRO TAKE] Stage 1/4: Far pickup pose (open gripper=%d)..." % GRIPPER_MIN, flush=True)
    gp.send_arm_pose(joints_pub, J1_CENTER, POSE_DOWN_JOINTS, GRIPPER_MIN, dur)
    rospy.sleep(dur + 0.35)
    if rospy.is_shutdown():
        return False

    print("[MACRO TAKE] Stage 2/4: Closing gripper (pulse=%d)..." % gp_val, flush=True)
    gp.send_servos(joints_pub, ((10, gp_val),), 1)
    rospy.sleep(1.45)
    if rospy.is_shutdown():
        return False

    print("[MACRO TAKE] Stage 3/4: Lifting to HIGH & FORWARD carry...", flush=True)
    gp.send_arm_pose(joints_pub, J1_CENTER, POSE_UP_JOINTS, gp_val, dur)
    rospy.sleep(dur + 0.35)
    if rospy.is_shutdown():
        return False

    print("[MACRO TAKE] Stage 4/4: Rotating base RIGHT (J1=%d)..." % J1_RIGHT, flush=True)
    gp.send_servos(joints_pub, ((1, J1_RIGHT),), dur)
    rospy.sleep(dur + 0.25)
    print("[MACRO TAKE] Complete.", flush=True)
    return True


def macro_drop_and_reset(rospy, joints_pub, grip_pulse=700, dur_s=2):
    """Execute verified Team 2 DROP & RESET macro using integer durations."""
    dur = clamp_duration(dur_s)
    gp_val = gp.clamp(grip_pulse, GRIPPER_MIN, GRIPPER_MAX)

    print("[MACRO DROP] Stage 1/4: Centering base (J1=500) in High & Forward...", flush=True)
    gp.send_arm_pose(joints_pub, J1_CENTER, POSE_UP_JOINTS, gp_val, dur)
    rospy.sleep(dur + 0.35)
    if rospy.is_shutdown():
        return False

    print("[MACRO DROP] Stage 2/4: Stretching forward over basket...", flush=True)
    gp.send_arm_pose(joints_pub, J1_CENTER, POSE_BASKET_DROP_JOINTS, gp_val, dur)
    rospy.sleep(dur + 0.35)
    if rospy.is_shutdown():
        return False

    print("[MACRO DROP] Stage 3/4: Opening gripper (pulse=%d)..." % GRIPPER_MIN, flush=True)
    gp.send_servos(joints_pub, ((10, GRIPPER_MIN),), 1)
    rospy.sleep(1.35)
    if rospy.is_shutdown():
        return False

    print("[MACRO DROP] Stage 4/4: Returning to compact wide-view center (ID4=315)...", flush=True)
    gp.send_arm_pose(joints_pub, J1_CENTER, POSE_UP_CAM_JOINTS, GRIPPER_MIN, dur)
    rospy.sleep(dur + 0.30)
    print("[MACRO DROP] Complete.", flush=True)
    return True


def get_key_linux(settings, timeout=0.1):
    tty.setraw(sys.stdin.fileno())
    try:
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            return sys.stdin.read(1)
        return ""
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


def key_pressed_nonblock(settings, timeout=0.01):
    tty.setraw(sys.stdin.fileno())
    try:
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            return sys.stdin.read(1)
        return ""
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


def self_check():
    # Assert exact pose alignment with team2_manual_arm_wasd.py
    assert POSE_UP_JOINTS == {2: 375, 3: 435, 4: 575, 5: 500}
    assert POSE_UP_CAM_JOINTS == {2: 700, 3: 15, 4: 315, 5: 500}
    assert POSE_OBSERVE_WRIST == {2: 700, 3: 15, 4: 315, 5: 500}
    assert POSE_DOWN_JOINTS == {2: 173, 3: 307, 4: 395, 5: 500}
    assert POSE_BASKET_DROP_JOINTS == {2: 160, 3: 500, 4: 500, 5: 500}
    assert (J1_CENTER, J1_RIGHT, J1_LEFT) == (500, 150, 850)
    assert (GRIPPER_MIN, GRIPPER_MAX) == (200, 700)

    # Assert integer duration clamping
    assert clamp_duration(0.2) == 1
    assert clamp_duration(0.5) == 1
    assert clamp_duration(1.6) == 2
    assert clamp_duration(2) == 2

    # Verify imported vision helpers on synthetic brown floor + garment
    floor = np.full((480, 640, 3), (60, 85, 125), np.uint8)
    assert gp.find_orbbec(floor) is None
    assert gp.find_wrist(floor) is None

    img = floor.copy()
    cv2.rectangle(img, (250, 250), (420, 370), (235, 235, 235), -1)
    g = gp.find_wrist(img)
    assert g is not None and g["color"] == "light", g
    vx, wz, settled = gp.compute_wrist_approach_cmd(g["cx"], g["cy"], 333, 310, 28, 24)
    assert settled and vx == 0.0 and wz == 0.0
    print("macro backup self-check ok")


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--self-check", action="store_true", help="Run offline unit checks and exit")
    p.add_argument("--auto-approach", action="store_true", help="Autonomous Orbbec -> wrist approach, then run TAKE & CARRY RIGHT macro")
    p.add_argument("--no-drive", action="store_true", help="Vision/debug only in --auto-approach: wheels never move, no macro grab")
    p.add_argument("--stop-pixel", default="333,310", help="Target wrist stop pixel x,y for far pickup (default: 333,310)")
    p.add_argument("--grip", type=int, default=700, help="Gripper close pulse [200..700] (default: 700)")
    p.add_argument("--tol-x", type=int, default=28, help="Wrist stop x tolerance px (default: 28)")
    p.add_argument("--tol-y", type=int, default=24, help="Wrist stop y tolerance px (default: 24)")
    p.add_argument("--wrist-min-y", type=int, default=gp.WRIST_MIN_Y, help="Min wrist centroid y (default: 70)")
    p.add_argument("--linear", type=float, default=0.14, help="Interactive forward/back speed m/s (default: 0.14)")
    p.add_argument("--angular", type=float, default=0.40, help="Interactive turn speed rad/s (default: 0.40)")
    p.add_argument("--duration", type=int, default=2, help="Macro move duration in integer seconds >= 1 (default: 2)")
    p.add_argument("--no-floor-cal", action="store_true", help="Disable startup frozen wrist floor calibration")
    return p.parse_args()


class MacroBackupRunner:
    def __init__(self, args, rospy, Twist, Image, LaserScan, MultiRawIdPosDur):
        self.args = args
        self.rospy = rospy
        self.Twist = Twist
        self.Image = Image
        self.stop_px = tuple(int(v.strip()) for v in args.stop_pixel.split(","))
        self.grip_pulse = gp.clamp(args.grip, GRIPPER_MIN, GRIPPER_MAX)
        self.dur_s = clamp_duration(args.duration)

        self.lock = threading.Lock()
        self.latest = {}
        self.near = 0
        self.scan_blocked = False
        self.scan_ts = 0.0
        self.wrist_floor_lab = None
        self.last_orb = None
        self.last_wrist = None
        self.ready_to_pick = False
        self.running = True

        self.cmd_pub = rospy.Publisher("/jetauto_controller/cmd_vel", Twist, queue_size=1)
        self.joints_pub = rospy.Publisher("/servo_controllers/port_id_1/multi_id_pos_dur", MultiRawIdPosDur, queue_size=1)
        self.debug_pub = rospy.Publisher("~image_result", Image, queue_size=1)

        for t in (gp.ORB_RGB, gp.ORB_DEPTH, gp.WRIST):
            self._subscribe_img(t)
        rospy.Subscriber(gp.SCAN_TOPIC, LaserScan, self._scan_cb, queue_size=1)

    def _subscribe_img(self, topic):
        def cb(msg):
            with self.lock:
                self.latest[topic] = msg
        self.rospy.Subscriber(topic, self.Image, cb, queue_size=1, buff_size=2 ** 24)

    def _scan_cb(self, msg):
        arr = np.asarray(msg.ranges, dtype=np.float32)
        if arr.size == 0:
            return
        angles = msg.angle_min + np.arange(arr.size, dtype=np.float32) * msg.angle_increment
        front = arr[np.abs(angles) <= math.radians(35)]
        valid = front[np.isfinite(front) & (front > msg.range_min)]
        self.scan_blocked = int(((valid >= gp.SCAN_MIN_M) & (valid <= gp.SCAN_MAX_M)).sum()) >= gp.SCAN_HITS
        self.scan_ts = time.time()

    def stop_wheels(self):
        for _ in range(5):
            self.cmd_pub.publish(self.Twist())
            time.sleep(0.03)

    def publish_twist(self, vx=0.0, wz=0.0):
        t = self.Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        self.cmd_pub.publish(t)

    def obstacle_active(self, vx):
        if self.near > gp.NEAR_PIXELS and vx > 0.0:
            return True
        if (time.time() - self.scan_ts) < gp.SCAN_STALE_S and self.scan_blocked and vx > 0.0:
            return True
        return False

    def calibrate_wrist_floor(self):
        samples = []
        cal_mask = None
        for _ in range(8):
            with self.lock:
                msg = self.latest.get(gp.WRIST)
            bgr = None if msg is None else gp.ros_image_to_bgr(msg)
            if bgr is not None:
                if cal_mask is None:
                    h, w = bgr.shape[:2]
                    cal_mask = gp.wrist_calibration_mask(h, w)
                samples.append(gp.compute_floor_lab(bgr, cal_mask))
            time.sleep(0.08)
        if samples:
            with self.lock:
                self.wrist_floor_lab = np.median(np.stack(samples, axis=0), axis=0).astype(np.float32)
            return [round(float(x), 1) for x in self.wrist_floor_lab]
        return None

    def process_vision_once(self):
        with self.lock:
            orb_m = self.latest.get(gp.ORB_RGB)
            dep_m = self.latest.get(gp.ORB_DEPTH)
            wri_m = self.latest.get(gp.WRIST)
            floor_lab = self.wrist_floor_lab
        if orb_m is None or dep_m is None or wri_m is None:
            return None, None, False

        orb = gp.ros_image_to_bgr(orb_m)
        wrist = gp.ros_image_to_bgr(wri_m)
        depth = gp.ros_depth_to_m(dep_m)
        if orb is None or wrist is None or depth is None:
            return None, None, False

        near_roi = depth[60:320]
        self.near = int(((near_roi > 0.2) & (near_roi < gp.NEAR_MM / 1000.0)).sum())
        g_o = gp.find_orbbec(orb, depth)
        g_w = gp.find_wrist(wrist, floor_lab=floor_lab, min_y=self.args.wrist_min_y)

        sx, sy = self.stop_px
        ready = False
        note = "search: no target"
        if g_w is not None:
            err_x = g_w["cx"] - sx
            err_y = g_w["cy"] - sy
            ready = abs(err_x) <= self.args.tol_x and abs(err_y) <= self.args.tol_y
            note = ("READY TO PRESS t | err=(%+.0f,%+.0f)" % (err_x, err_y)) if ready else ("wrist err=(%+.0f,%+.0f)" % (err_x, err_y))
        elif g_o is not None:
            note = "orbbec bearing=%+.0f deg" % math.degrees(g_o["bearing"])
            if g_o["ahead_m"] is not None:
                note += " ~%.2f m" % g_o["ahead_m"]

        w_vis = gp.draw(wrist, g_w, "wrist")
        box_col = (0, 255, 0) if ready else (255, 0, 255)
        cv2.rectangle(w_vis, (sx - self.args.tol_x, sy - self.args.tol_y), (sx + self.args.tol_x, sy + self.args.tol_y), box_col, 2)
        cv2.drawMarker(w_vis, (sx, sy), box_col, cv2.MARKER_CROSS, 16, 2)
        if ready:
            cv2.putText(w_vis, "READY TO PRESS t", (14, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 3)

        vis = np.hstack((gp.draw(orb, g_o, "Orbbec"), w_vis))
        cv2.putText(vis, note, (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0) if ready else (0, 255, 255), 2)
        vis = cv2.resize(vis, (640, 240), interpolation=cv2.INTER_AREA)
        self.debug_pub.publish(self.Image(height=240, width=640, encoding="bgr8", step=640 * 3, data=vis.tobytes()))

        with self.lock:
            self.last_orb = g_o
            self.last_wrist = g_w
            self.ready_to_pick = ready
        return g_o, g_w, ready

    def _vision_loop(self):
        while self.running and not self.rospy.is_shutdown():
            t0 = time.time()
            self.process_vision_once()
            time.sleep(max(0.0, 0.1 - (time.time() - t0)))

    def auto_nudge_to_stop_pixel(self, settings):
        print("[AUTO-NUDGE] Aligning wrist target to %s (press any key to abort)...\r\n" % (list(self.stop_px),), end="")
        settle = 0
        lost = 0
        deadline = time.time() + 15.0
        try:
            while self.running and not self.rospy.is_shutdown() and time.time() < deadline:
                if key_pressed_nonblock(settings, timeout=0.01):
                    print("[AUTO-NUDGE] Aborted by key.\r\n", end="")
                    return False
                with self.lock:
                    g_w = self.last_wrist
                if g_w is None:
                    self.stop_wheels()
                    settle = 0
                    lost += 1
                    if lost >= 12:
                        print("[AUTO-NUDGE] Wrist target lost; stopped.\r\n", end="")
                        return False
                else:
                    lost = 0
                    vx, wz, settled = gp.compute_wrist_approach_cmd(
                        g_w["cx"], g_w["cy"], self.stop_px[0], self.stop_px[1], self.args.tol_x, self.args.tol_y
                    )
                    if settled:
                        self.stop_wheels()
                        settle += 1
                        if settle >= gp.SETTLE_HITS:
                            print("[AUTO-NUDGE] READY TO PRESS t!\r\n", end="")
                            return True
                    else:
                        settle = 0
                        if self.obstacle_active(vx):
                            self.stop_wheels()
                        else:
                            self.publish_twist(vx, wz)
                time.sleep(0.09)
            print("[AUTO-NUDGE] Timed out.\r\n", end="")
            return False
        finally:
            self.stop_wheels()

    def run_interactive(self):
        if os.name == "nt":
            print("Interactive mode requires Linux/SSH PTY (`ssh -t`). Use --auto-approach on Windows.")
            return
        if not sys.stdin.isatty():
            print("ERROR: No TTY detected. Run with `ssh -t jetauto@<ROBOT_IP> ...`.", file=sys.stderr)
            sys.exit(1)

        vt = threading.Thread(target=self._vision_loop, daemon=True)
        vt.start()

        settings = termios.tcgetattr(sys.stdin)
        print(HELP_BANNER.replace("\n", "\r\n"), end="")
        last_cmd = (0.0, 0.0)
        last_ready_banner = 0.0
        try:
            while self.running and not self.rospy.is_shutdown():
                with self.lock:
                    ready = self.ready_to_pick
                if ready and (time.time() - last_ready_banner) > 1.5:
                    print("[VISION] READY TO PRESS t (wrist centered in stop box)\r\n", end="")
                    last_ready_banner = time.time()

                key = get_key_linux(settings, timeout=0.1)
                if key == "\x03":
                    break
                k = key.lower()

                if k == "w":
                    last_cmd = (self.args.linear, 0.0)
                    self.publish_twist(*last_cmd)
                    print("[BASE] Forward %+.2f m/s\r\n" % last_cmd[0], end="")
                elif k == "s":
                    last_cmd = (-self.args.linear, 0.0)
                    self.publish_twist(*last_cmd)
                    print("[BASE] Backward %+.2f m/s\r\n" % last_cmd[0], end="")
                elif k == "a":
                    last_cmd = (0.0, self.args.angular)
                    self.publish_twist(*last_cmd)
                    print("[BASE] Turn Left %+.2f rad/s\r\n" % last_cmd[1], end="")
                elif k == "d":
                    last_cmd = (0.0, -self.args.angular)
                    self.publish_twist(*last_cmd)
                    print("[BASE] Turn Right %+.2f rad/s\r\n" % last_cmd[1], end="")
                elif key == " " or k == "x":
                    last_cmd = (0.0, 0.0)
                    self.stop_wheels()
                    print("[BASE] STOP (0.0, 0.0)\r\n", end="")
                elif key == "" and last_cmd[1] != 0.0:
                    last_cmd = (last_cmd[0], 0.0)
                    self.publish_twist(*last_cmd)
                elif k == "g":
                    last_cmd = (0.0, 0.0)
                    self.auto_nudge_to_stop_pixel(settings)
                    termios.tcflush(sys.stdin, termios.TCIFLUSH)
                elif k == "t":
                    last_cmd = (0.0, 0.0)
                    self.stop_wheels()
                    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
                    macro_take_and_carry_right(self.rospy, self.joints_pub, self.grip_pulse, self.dur_s)
                    termios.tcflush(sys.stdin, termios.TCIFLUSH)
                elif k == "y":
                    last_cmd = (0.0, 0.0)
                    self.stop_wheels()
                    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
                    macro_drop_and_reset(self.rospy, self.joints_pub, self.grip_pulse, self.dur_s)
                    termios.tcflush(sys.stdin, termios.TCIFLUSH)
                elif k in ("0", "h"):
                    gp.send_arm_pose(self.joints_pub, J1_CENTER, POSE_OBSERVE_WRIST, GRIPPER_MIN, self.dur_s)
                    print("[ARM] Observe pose (J1=500, ID4=315)\r\n", end="")
                elif k == "o":
                    gp.send_arm_pose(self.joints_pub, J1_CENTER, POSE_UP_CAM_JOINTS, GRIPPER_MIN, self.dur_s)
                    print("[ARM] Compact wide-view pose (J1=500, ID4=315)\r\n", end="")
                elif k == "b":
                    lab = self.calibrate_wrist_floor()
                    print("[VISION] Recalibrated wrist floor LAB=%s\r\n" % lab, end="")
        finally:
            self.running = False
            self.stop_wheels()
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
            print("\r\nWheels stopped; exited cleanly.\r\n", end="")

    def run_auto_approach(self):
        phase = "search"
        t0 = time.time()
        last_log = 0.0
        last_orb = None
        wrist_hits = 0
        settle_hits = 0
        wrist_lost = 0

        try:
            while self.running and not self.rospy.is_shutdown():
                loop_t = time.time()
                g_o, g_w, _ = self.process_vision_once()
                if g_o is None and g_w is None and (self.latest.get(gp.ORB_RGB) is None):
                    time.sleep(0.05)
                    continue

                wrist_hits = wrist_hits + 1 if g_w is not None else 0
                note = ""

                if phase == "search":
                    if wrist_hits >= gp.WRIST_HITS:
                        if not self.args.no_drive:
                            self.stop_wheels()
                        phase = "grab"
                        t0 = time.time()
                        settle_hits = 0
                        wrist_lost = 0
                        print("wrist locked %s -> auto approach for macro_take" % g_w["color"], flush=True)
                    elif g_o is not None:
                        b = g_o["bearing"]
                        last_orb = (g_o, time.time())
                        if not self.args.no_drive:
                            if abs(b) > gp.TURN_FIRST:
                                wz = math.copysign(max(0.18, min(0.40, 1.5 * abs(b))), b)
                                self.publish_twist(0.0, wz)
                            elif not self.obstacle_active(gp.DRIVE_SPEED):
                                self.publish_twist(gp.DRIVE_SPEED, 1.5 * b)
                            else:
                                self.stop_wheels()
                        note = "orbbec bearing=%+.0f deg" % math.degrees(b)
                    elif (
                        last_orb
                        and (last_orb[0]["box"][1] + last_orb[0]["box"][3]) >= gp.ORB_ROBOT_BOX[1] - 5
                        and (time.time() - last_orb[1]) < gp.BLIND_S
                    ):
                        if not self.args.no_drive and not self.obstacle_active(gp.BLIND_SPEED):
                            self.publish_twist(gp.BLIND_SPEED, 0.0)
                        note = "garment below Orbbec view, creeping forward"
                    else:
                        if not self.args.no_drive:
                            self.publish_twist(0.0, 0.0)
                        note = "waiting for garment"
                    if (time.time() - t0) > gp.SEARCH_TIMEOUT_S and not self.args.no_drive:
                        raise RuntimeError("no garment reached within search timeout")
                else:
                    if g_w is None:
                        if not self.args.no_drive:
                            self.stop_wheels()
                        settle_hits = 0
                        wrist_lost += 1
                        note = "wrist lost (%d/%d)" % (wrist_lost, gp.WRIST_LOST_LIMIT)
                        if wrist_lost >= gp.WRIST_LOST_LIMIT:
                            phase = "search"
                            t0 = time.time()
                            wrist_hits = 0
                    else:
                        wrist_lost = 0
                        vx, wz, settled = gp.compute_wrist_approach_cmd(
                            g_w["cx"], g_w["cy"], self.stop_px[0], self.stop_px[1], self.args.tol_x, self.args.tol_y
                        )
                        err_x = g_w["cx"] - self.stop_px[0]
                        err_y = g_w["cy"] - self.stop_px[1]
                        if settled:
                            settle_hits += 1
                            if not self.args.no_drive:
                                self.stop_wheels()
                            note = "settled (%+.0f,%+.0f) %d/%d" % (err_x, err_y, settle_hits, gp.SETTLE_HITS)
                            if not self.args.no_drive and settle_hits >= gp.SETTLE_HITS:
                                self.stop_wheels()
                                macro_take_and_carry_right(self.rospy, self.joints_pub, self.grip_pulse, self.dur_s)
                                break
                        else:
                            settle_hits = 0
                            if not self.args.no_drive:
                                if self.obstacle_active(vx):
                                    self.stop_wheels()
                                else:
                                    self.publish_twist(vx, wz)
                            note = "approach err=(%+.0f,%+.0f)" % (err_x, err_y)
                    if (time.time() - t0) > gp.GRAB_TIMEOUT_S and not self.args.no_drive:
                        raise RuntimeError("grab approach timed out")

                if (time.time() - last_log) > 1.0:
                    print("[%s] %s" % (phase, note), flush=True)
                    last_log = time.time()
                time.sleep(max(0.0, 0.1 - (time.time() - loop_t)))
        finally:
            self.running = False
            if not self.args.no_drive:
                self.stop_wheels()


def main():
    args = parse_args()
    if args.self_check:
        self_check()
        return

    import rospy
    from geometry_msgs.msg import Twist
    from hiwonder_servo_msgs.msg import MultiRawIdPosDu
    from sensor_msgs.msg import Image, LaserScan

    rospy.init_node("team2_garment_macro_backup", disable_signals=True)
    runner = MacroBackupRunner(args, rospy, Twist, Image, LaserScan, MultiRawIdPosDur)

    def _sig(*_):
        runner.running = False
        raise KeyboardInterrupt

    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, _sig)

    end = time.time() + 15.0
    while len(runner.latest) < 3 and time.time() < end and not rospy.is_shutdown():
        time.sleep(0.1)
    if len(runner.latest) < 3:
        sys.exit("missing camera topics: %s" % sorted({gp.ORB_RGB, gp.ORB_DEPTH, gp.WRIST} - set(runner.latest)))

    print("Moving arm to observe pose (J1=500, ID4=215)...", flush=True)
    gp.send_arm_pose(runner.joints_pub, J1_CENTER, POSE_OBSERVE_WRIST, GRIPPER_MIN, runner.dur_s)
    time.sleep(runner.dur_s + 0.5)
    if not args.no_floor_cal:
        lab = runner.calibrate_wrist_floor()
        print("calibrated wrist floor LAB=%s" % lab, flush=True)

    try:
        if args.auto_approach:
            runner.run_auto_approach()
        else:
            runner.run_interactive()
    except KeyboardInterrupt:
        pass
    finally:
        runner.stop_wheels()


if __name__ == "__main__":
    main()
