#!/usr/bin/env python3
# encoding: utf-8
"""
Team 2 Manual Arm + Safe WASD + Dataset Snapshot Controller for Hiwonder JetAuto Pro.

Supports:
  1. Interactive keyboard control over `ssh -t`:
     - Base motion (`w`/`s`/`a`/`d`, `SPACE` or `x` to stop wheels immediately)
     - Arm up/down, gripper open/close, left/center/right rotation, grip strength tuning
     - On-demand dual-camera dataset snapshot (`p`)
  2. One-shot CLI actions (`--action home|down|grip|up|release|right_drop|left_drop|stop`)

Hardware limits enforced:
  - Integer seconds duration (`>= 1`) for `/servo_controllers/port_id_1/multi_id_pos_dur`
    because `hiwonder_servo_io.py` truncates `duration` with `int(duration)`.
  - Gripper servo ID 10 (`r_joint`) clamped to `[200, 700]`.
"""

import argparse
import os
import signal
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from hiwonder_servo_msgs.msg import MultiRawIdPosDur, RawIdPosDur
from sensor_msgs.msg import Image

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None

if os.name != "nt":
    import select
    import termios
    import tty

# Safe servo limits and calibrated Hiwonder JetAuto Pro pulse poses
GRIPPER_MIN = 200  # Open
GRIPPER_MAX = 700  # Mechanical closed limit
SERVO_MIN = 0
SERVO_MAX = 1000

POSE_UP_JOINTS = {2: 375, 3: 435, 4: 575, 5: 500}           # High & forward carry (x=0.238m, z=0.583m)
POSE_UP_MAX_JOINTS = {2: 420, 3: 470, 4: 530, 5: 500}       # Max vertical lift (x=0.157m, z=0.629m)
POSE_UP_CAM_JOINTS = {2: 700, 3: 15, 4: 290, 5: 500}        # Compact camera-look pose (wider wrist view, ID4=290)

POSE_DOWN_JOINTS = {2: 173, 3: 307, 4: 395, 5: 500}         # Stretched far-reach pickup (x=0.320m, z=0.030m, pitch=60)
POSE_DOWN_MAX_FAR_JOINTS = {2: 133, 3: 322, 4: 482, 5: 500} # Max far-reach pickup (x=0.350m, z=0.025m, pitch=45)
POSE_DOWN_CLOSE_JOINTS = {2: 228, 3: 289, 4: 273, 5: 500}   # Original close pickup (x=0.264m, z=0.055m)

POSE_BASKET_DROP_JOINTS = {2: 160, 3: 500, 4: 500, 5: 500}   # Max-forward basket drop (x=0.427m, +30.4cm ahead of bumper, z=0.290m)
POSE_MAX_FWD_HORIZ_JOINTS = {2: 125, 3: 500, 4: 500, 5: 500} # 100% horizontal boom (x=0.432m, +30.9cm ahead of bumper, z=0.227m)

J1_CENTER = 500
J1_LEFT = 850    # Dark / Colored basket
J1_RIGHT = 150   # Light / White basket

HELP_BANNER = """
====================================================================
  Team 2 JetAuto Pro — Manual Arm + Safe WASD + Snapshot Controller
====================================================================
  WHEELS (Base):
    w / s        : Forward (+lin) / Backward (-lin)
    a / d        : Rotate Left (+ang) / Rotate Right (-ang)
    SPACE or x   : STOP WHEELS IMMEDIATELY (zero Twist)

  ARM PRESETS:
    0 or h       : NORMAL / COMPACT camera-look center (z=23.7cm, J1=500)
    1            : HIGH & FORWARD carry (z=58.3cm, +11.4cm ahead of bumper)
    3            : MAX HEIGHT carry     (z=62.9cm, +3.4cm ahead of bumper)
    2            : STRETCHED FAR pickup (x=32.0cm, +19.7cm ahead of bumper)
    4            : MAX FAR pickup       (x=35.0cm, +22.7cm ahead of bumper)
    5            : ORIGINAL close pickup (x=26.4cm, +14.0cm ahead of bumper)
    6            : MAX FORWARD stretch  (x=43.2cm, +30.9cm ahead of bumper, z=22.7cm)

  1-BUTTON MACROS:
    t            : TAKE & CARRY RIGHT (center -> far pickup -> grip 700 -> high fwd -> right 150)
    y            : DROP & RESET       (center 500 -> stretch max fwd +30.4cm -> open 200 -> compact 0)

  FINE JOINT NUDGES (+/-25 pulse) & GRIPPER:
    u / j        : Shoulder ID 2 +/-25
    i / k        : Elbow    ID 3 +/-25
    o / l        : Wrist    ID 4 +/-25
    g / f (or r) : GRIP ON (grip_pulse, default 700) / GRIPPER OFF (200)
    [ / ]        : Decrease / Increase grip_pulse by 20 (range 200..700)
    q / c / e    : Rotate arm base ID 1 -> LEFT (850) / CENTER (500) / RIGHT (150)

  DATASET & EXIT:
    p            : Save snapshot trio (/usb_cam + /depth_cam RGB + /depth_view colorized depth)
    Ctrl+C       : Stop wheels cleanly and exit
====================================================================
"""


def clamp(val, lo, hi):
    return max(lo, min(hi, int(val)))


def ros_image_to_bgr(msg):
    """Convert ROS sensor_msgs/Image to a BGR uint8 NumPy array."""
    if cv2 is None or np is None or msg is None:
        return None
    enc = (msg.encoding or "").lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ("rgb8", "bgr8"):
        img = raw.reshape((msg.height, msg.width, 3))
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == "rgb8" else img.copy()
    if enc in ("rgba8", "bgra8"):
        img = raw.reshape((msg.height, msg.width, 4))
        code = cv2.COLOR_RGBA2BGR if enc == "rgba8" else cv2.COLOR_BGRA2BGR
        return cv2.cvtColor(img, code)
    if enc in ("mono8", "8uc1"):
        img = raw.reshape((msg.height, msg.width))
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return None


def ros_depth_to_uint16(msg):
    """Convert ROS depth sensor_msgs/Image (16UC1/mono16 mm or 32FC1 m) to uint16 mm."""
    if np is None or msg is None:
        return None
    enc = (msg.encoding or "").lower()
    h, w, step = msg.height, msg.width, msg.step
    raw = np.frombuffer(msg.data, dtype=np.uint8)

    def rows(nbytes_per_px, dtype):
        arr = np.ascontiguousarray(raw.reshape((h, step))[:, : w * nbytes_per_px]).view(dtype).reshape((h, w))
        if msg.is_bigendian and arr.dtype.itemsize > 1:
            arr = arr.byteswap()
        return arr

    if enc in ("16uc1", "mono16"):
        return rows(2, np.uint16).copy()
    if enc in ("32fc1",):
        arr_m = np.nan_to_num(rows(4, np.float32))
        return np.clip(arr_m * 1000.0, 0, 65535).astype(np.uint16)
    return None


def colorize_depth_mm(d, near_mm=500, far_mm=3000):
    """Render uint16 mm depth like /depth_view: red=near, blue=far, black=0, with center readout."""
    span = max(1, int(far_mm) - int(near_mm))
    v = np.uint8(255 * (np.clip(d, near_mm, far_mm).astype(np.float32) - near_mm) / span)
    img = cv2.applyColorMap(255 - v, cv2.COLORMAP_JET)
    img[d == 0] = 0
    h, w = d.shape
    mid = d[h // 2 - 2 : h // 2 + 3, w // 2 - 2 : w // 2 + 3]
    mid = mid[mid > 0]
    text = f"center {int(np.median(mid))} mm" if mid.size else "center: no depth"
    cv2.drawMarker(img, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 2)
    cv2.putText(img, f"{text} | {near_mm}-{far_mm} mm", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    return img


class ManualArmWasdController:
    def __init__(self, args):
        self.args = args
        self.linear_vel = args.linear
        self.angular_vel = args.angular
        self.duration_arm = max(1, int(round(args.duration)))
        self.duration_grip = 1
        self.grip_pulse = clamp(args.grip_pulse, GRIPPER_MIN, GRIPPER_MAX)

        self.current_j1 = J1_CENTER
        self.current_arm = dict(POSE_UP_CAM_JOINTS)
        self.current_grip = GRIPPER_MIN

        self.cmd_vel_pub = rospy.Publisher("/jetauto_controller/cmd_vel", Twist, queue_size=1)
        self.servo_pub = rospy.Publisher(
            "/servo_controllers/port_id_1/multi_id_pos_dur", MultiRawIdPosDur, queue_size=1
        )

        self._img_lock = threading.Lock()
        self._latest_usb = None
        self._latest_depth_rgb = None
        self._latest_depth_raw = None
        if not args.action:
            rospy.Subscriber("/usb_cam/image_raw", Image, self._usb_cb, queue_size=1, buff_size=2 ** 24)
            rospy.Subscriber("/depth_cam/rgb/image_raw", Image, self._depth_cb, queue_size=1, buff_size=2 ** 24)
            rospy.Subscriber("/depth_cam/depth/image_raw", Image, self._depth_raw_cb, queue_size=1, buff_size=2 ** 24)

        rospy.sleep(0.6)

    def _usb_cb(self, msg):
        with self._img_lock:
            self._latest_usb = msg

    def _depth_cb(self, msg):
        with self._img_lock:
            self._latest_depth_rgb = msg

    def _depth_raw_cb(self, msg):
        with self._img_lock:
            self._latest_depth_raw = msg

    def publish_twist(self, lin_x=0.0, ang_z=0.0):
        t = Twist()
        t.linear.x = float(lin_x)
        t.angular.z = float(ang_z)
        self.cmd_vel_pub.publish(t)

    def stop_wheels(self):
        self.publish_twist(0.0, 0.0)

    def send_servos(self, pairs, duration_sec):
        """Publish clamped servo pulses with integer duration >= 1s."""
        dur = max(1, int(round(duration_sec)))
        items = []
        for sid, pulse in pairs:
            sid_i = int(sid)
            if sid_i == 10:
                p = clamp(pulse, GRIPPER_MIN, GRIPPER_MAX)
            else:
                p = clamp(pulse, SERVO_MIN, SERVO_MAX)
            items.append(RawIdPosDur(id=sid_i, position=p, duration=dur))
        self.servo_pub.publish(MultiRawIdPosDur(id_pos_dur_list=items))

    def send_full_arm(self, duration_sec=None):
        dur = self.duration_arm if duration_sec is None else max(1, int(round(duration_sec)))
        pairs = [
            (1, self.current_j1),
            (2, self.current_arm[2]),
            (3, self.current_arm[3]),
            (4, self.current_arm[4]),
            (5, self.current_arm[5]),
            (10, self.current_grip),
        ]
        self.send_servos(pairs, dur)

    def apply_arm_pose(self, pose_dict, duration_sec=None):
        self.current_arm = dict(pose_dict)
        self.send_full_arm(duration_sec)

    def nudge_joint(self, joint_id, delta_pulse):
        self.current_arm[joint_id] = clamp(self.current_arm[joint_id] + delta_pulse, SERVO_MIN, SERVO_MAX)
        self.send_full_arm(1)

    def pose_summary(self):
        return [
            self.current_j1,
            self.current_arm[2],
            self.current_arm[3],
            self.current_arm[4],
            self.current_arm[5],
            self.current_grip,
        ]

    def arm_up(self):
        self.apply_arm_pose(POSE_UP_JOINTS, self.duration_arm)

    def arm_up_max(self):
        self.apply_arm_pose(POSE_UP_MAX_JOINTS, self.duration_arm)

    def arm_up_cam(self):
        self.apply_arm_pose(POSE_UP_CAM_JOINTS, self.duration_arm)

    def arm_normal_compact(self, open_gripper=False):
        self.current_j1 = J1_CENTER
        if open_gripper:
            self.current_grip = GRIPPER_MIN
        self.apply_arm_pose(POSE_UP_CAM_JOINTS, self.duration_arm)

    def arm_down(self):
        self.apply_arm_pose(POSE_DOWN_JOINTS, self.duration_arm)

    def arm_down_max_far(self):
        self.apply_arm_pose(POSE_DOWN_MAX_FAR_JOINTS, self.duration_arm)

    def arm_down_close(self):
        self.apply_arm_pose(POSE_DOWN_CLOSE_JOINTS, self.duration_arm)

    def arm_basket_down(self):
        self.apply_arm_pose(POSE_BASKET_DROP_JOINTS, self.duration_arm)

    def arm_max_fwd_horiz(self):
        self.apply_arm_pose(POSE_MAX_FWD_HORIZ_JOINTS, self.duration_arm)

    def grip_on(self):
        self.current_grip = self.grip_pulse
        self.send_servos([(10, self.current_grip)], self.duration_grip)

    def grip_off(self):
        self.current_grip = GRIPPER_MIN
        self.send_servos([(10, self.current_grip)], self.duration_grip)

    def rotate_base(self, j1_pulse):
        self.current_j1 = clamp(j1_pulse, SERVO_MIN, SERVO_MAX)
        self.send_servos([(1, self.current_j1)], self.duration_arm)

    def take_and_carry_right(self):
        """1-button macro: center -> stretched far pickup -> grip -> high forward -> rotate right."""
        if self.current_j1 != J1_CENTER:
            print(f"[MACRO TAKE] Centering base from {self.current_j1} in compact pose...\r\n", end="")
            self.arm_normal_compact(open_gripper=True)
            rospy.sleep(self.duration_arm + 0.3)
            if rospy.is_shutdown():
                return

        print("[MACRO TAKE] Stage 1/4: Stretched far pickup (open gripper)...\r\n", end="")
        self.current_j1 = J1_CENTER
        self.current_grip = GRIPPER_MIN
        self.current_arm = dict(POSE_DOWN_JOINTS)
        self.send_full_arm(self.duration_arm)
        rospy.sleep(self.duration_arm + 0.35)
        if rospy.is_shutdown():
            return

        print(f"[MACRO TAKE] Stage 2/4: Closing gripper (pulse={self.grip_pulse})...\r\n", end="")
        self.grip_on()
        rospy.sleep(self.duration_grip + 0.45)
        if rospy.is_shutdown():
            return

        print("[MACRO TAKE] Stage 3/4: Lifting to HIGH & FORWARD...\r\n", end="")
        self.arm_up()
        rospy.sleep(self.duration_arm + 0.35)
        if rospy.is_shutdown():
            return

        print(f"[MACRO TAKE] Stage 4/4: Rotating base RIGHT (ID 1={J1_RIGHT}) to clear Orbbec view...\r\n", end="")
        self.rotate_base(J1_RIGHT)
        rospy.sleep(self.duration_arm + 0.25)
        print(f"[MACRO TAKE] Complete. pulses={self.pose_summary()}\r\n", end="")

    def drop_and_return_compact(self):
        """1-button macro: base to center (high) -> stretch max forward -> open gripper -> compact center."""
        print(f"[MACRO DROP] Stage 1/4: Rotating base to CENTER (ID 1=500) in HIGH & FORWARD (grip={self.current_grip})...\r\n", end="")
        self.current_j1 = J1_CENTER
        self.current_arm = dict(POSE_UP_JOINTS)
        self.send_full_arm(self.duration_arm)
        rospy.sleep(self.duration_arm + 0.35)
        if rospy.is_shutdown():
            return

        print("[MACRO DROP] Stage 2/4: Stretching AS FAR FORWARD AS POSSIBLE (x=0.427m, +30.4cm ahead of bumper)...\r\n", end="")
        self.arm_basket_down()
        rospy.sleep(self.duration_arm + 0.35)
        if rospy.is_shutdown():
            return

        print("[MACRO DROP] Stage 3/4: Opening gripper (pulse=200)...\r\n", end="")
        self.grip_off()
        rospy.sleep(self.duration_grip + 0.35)
        if rospy.is_shutdown():
            return

        print("[MACRO DROP] Stage 4/4: Returning to NORMAL COMPACT CENTER pose...\r\n", end="")
        self.arm_normal_compact(open_gripper=True)
        rospy.sleep(self.duration_arm + 0.3)
        print(f"[MACRO DROP] Complete. pulses={self.pose_summary()}\r\n", end="")

    def save_snapshots(self):
        if cv2 is None:
            return "OpenCV (cv2) not available; use laptop_dataset_recorder.py for HTTP capture."
        out_dir = self.args.dataset_dir
        os.makedirs(out_dir, exist_ok=True)
        ts = time.strftime("%Y%m%d_%H%M%S") + f"_{int((time.time() % 1) * 1000):03d}"
        with self._img_lock:
            usb_msg = self._latest_usb
            depth_rgb_msg = self._latest_depth_rgb
            depth_raw_msg = self._latest_depth_raw

        saved = []
        for cam_name, msg in (("usb_cam", usb_msg), ("depth_cam_rgb", depth_rgb_msg)):
            bgr = ros_image_to_bgr(msg)
            if bgr is not None:
                path = os.path.join(out_dir, f"{cam_name}_{ts}.jpg")
                cv2.imwrite(path, bgr)
                saved.append(path)

        depth_mm = ros_depth_to_uint16(depth_raw_msg)
        if depth_mm is not None:
            depth_vis = colorize_depth_mm(depth_mm, self.args.depth_near, self.args.depth_far)
            path = os.path.join(out_dir, f"depth_cam_depth_{ts}.png")
            cv2.imwrite(path, depth_vis)
            saved.append(path)
            if self.args.save_raw_depth:
                raw_path = os.path.join(out_dir, f"depth_cam_raw_{ts}.png")
                cv2.imwrite(raw_path, depth_mm)
                saved.append(raw_path)

        if not saved:
            return "No frames received yet on /usb_cam/image_raw, /depth_cam/rgb/image_raw, or /depth_cam/depth/image_raw."
        return "Saved: " + ", ".join(saved)

    def run_cli_action(self, action):
        cli_pose_actions = {
            "up": (self.arm_up, "Arm moved HIGH & FORWARD UP (preserving J1 and gripper)."),
            "up_max": (self.arm_up_max, "Arm moved MAX HEIGHT UP."),
            "up_cam": (self.arm_up_cam, "Arm moved to COMPACT camera-look pose."),
            "down": (self.arm_down, "Arm moved to STRETCHED FAR pickup pose."),
            "down_far": (self.arm_down_max_far, "Arm moved to MAX FAR pickup pose."),
            "down_close": (self.arm_down_close, "Arm moved to ORIGINAL CLOSE pickup pose."),
        }
        if action == "stop":
            self.stop_wheels()
            print("Wheels stopped (zero Twist sent).")
        elif action == "home":
            self.arm_normal_compact(open_gripper=True)
            rospy.sleep(self.duration_arm + 0.3)
            print(f"Arm moved to NORMAL COMPACT / HOME (pulses={self.pose_summary()}).")
        elif action == "take":
            self.take_and_carry_right()
        elif action == "drop_reset":
            self.current_grip = self.grip_pulse
            self.drop_and_return_compact()
        elif action in cli_pose_actions:
            fn, msg = cli_pose_actions[action]
            fn()
            rospy.sleep(self.duration_arm + 0.3)
            print(f"{msg} pulses={self.pose_summary()}")
        elif action == "grip":
            self.grip_on()
            rospy.sleep(self.duration_grip + 0.3)
            print(f"Gripper closed to pulse {self.current_grip}.")
        elif action == "release":
            self.grip_off()
            rospy.sleep(self.duration_grip + 0.3)
            print("Gripper opened (pulse 200).")
        elif action in ("right_drop", "left_drop"):
            target_j1 = J1_RIGHT if action == "right_drop" else J1_LEFT
            side = "RIGHT" if action == "right_drop" else "LEFT"
            self.rotate_base(target_j1)
            rospy.sleep(self.duration_arm + 0.3)
            self.arm_basket_down()
            rospy.sleep(self.duration_arm + 0.3)
            self.grip_off()
            rospy.sleep(self.duration_grip + 0.3)
            self.arm_up()
            rospy.sleep(self.duration_arm + 0.3)
            self.rotate_base(J1_CENTER)
            rospy.sleep(self.duration_arm + 0.3)
            print(f"Completed {side} basket drop and returned to center HIGH UP.")


def get_key_linux(settings, timeout=0.1):
    tty.setraw(sys.stdin.fileno())
    try:
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            return sys.stdin.read(1)
        return ""
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


def run_interactive(ctrl):
    if os.name == "nt":
        print("Interactive raw-keyboard mode requires Linux/SSH PTY (`ssh -t`). Use --action on Windows.")
        return
    if not sys.stdin.isatty():
        print("ERROR: No TTY detected. Run with `ssh -t jetauto@<ROBOT_IP> ...`.", file=sys.stderr)
        sys.exit(1)

    settings = termios.tcgetattr(sys.stdin)
    print(HELP_BANNER.replace("\n", "\r\n"), end="")
    print(
        f"Ready. grip_pulse={ctrl.grip_pulse}, lin={ctrl.linear_vel:.2f} m/s, "
        f"ang={ctrl.angular_vel:.2f} rad/s\r\n",
        end="",
    )

    last_cmd = (0.0, 0.0)
    try:
        while not rospy.is_shutdown():
            key = get_key_linux(settings, timeout=0.1)
            if key == "\x03":  # Ctrl+C
                break
            k = key.lower()

            if k == "w":
                last_cmd = (ctrl.linear_vel, 0.0)
                ctrl.publish_twist(*last_cmd)
                print(f"[BASE] Forward  {last_cmd[0]:+.2f} m/s (press SPACE/x to stop)\r\n", end="")
            elif k == "s":
                last_cmd = (-ctrl.linear_vel, 0.0)
                ctrl.publish_twist(*last_cmd)
                print(f"[BASE] Backward {last_cmd[0]:+.2f} m/s (press SPACE/x to stop)\r\n", end="")
            elif k == "a":
                last_cmd = (0.0, ctrl.angular_vel)
                ctrl.publish_twist(*last_cmd)
                print(f"[BASE] Turn Left  {last_cmd[1]:+.2f} rad/s\r\n", end="")
            elif k == "d":
                last_cmd = (0.0, -ctrl.angular_vel)
                ctrl.publish_twist(*last_cmd)
                print(f"[BASE] Turn Right {last_cmd[1]:+.2f} rad/s\r\n", end="")
            elif key == " " or k == "x":
                last_cmd = (0.0, 0.0)
                ctrl.stop_wheels()
                print("[BASE] STOP (0.0, 0.0)\r\n", end="")
            elif key == "" and last_cmd[1] != 0.0:
                # Zero angular rotation when a/d is released, preserving linear state unless stopped
                last_cmd = (last_cmd[0], 0.0)
                ctrl.publish_twist(*last_cmd)
            elif k == "1":
                ctrl.arm_up()
                print(f"[ARM] HIGH_FWD UP pulses={ctrl.pose_summary()}\r\n", end="")
            elif k == "3":
                ctrl.arm_up_max()
                print(f"[ARM] MAX_HIGH UP pulses={ctrl.pose_summary()}\r\n", end="")
            elif k in ("0", "h"):
                ctrl.arm_normal_compact()
                print(f"[ARM] NORMAL COMPACT CENTER pulses={ctrl.pose_summary()}\r\n", end="")
            elif k == "t":
                ctrl.take_and_carry_right()
                termios.tcflush(sys.stdin, termios.TCIFLUSH)
            elif k == "y":
                ctrl.drop_and_return_compact()
                termios.tcflush(sys.stdin, termios.TCIFLUSH)
            elif k == "2":
                ctrl.arm_down()
                print(f"[ARM] STRETCHED FAR DOWN pulses={ctrl.pose_summary()}\r\n", end="")
            elif k == "4":
                ctrl.arm_down_max_far()
                print(f"[ARM] MAX FAR DOWN pulses={ctrl.pose_summary()}\r\n", end="")
            elif k == "5":
                ctrl.arm_down_close()
                print(f"[ARM] CLOSE DOWN pulses={ctrl.pose_summary()}\r\n", end="")
            elif k == "6":
                ctrl.arm_max_fwd_horiz()
                print(f"[ARM] MAX FWD HORIZONTAL pulses={ctrl.pose_summary()}\r\n", end="")
            elif k in ("u", "j", "i", "k", "o", "l"):
                joint_map = {
                    "u": (2, 25, "J2+"),
                    "j": (2, -25, "J2-"),
                    "i": (3, 25, "J3+"),
                    "k": (3, -25, "J3-"),
                    "o": (4, 25, "J4+"),
                    "l": (4, -25, "J4-"),
                }
                jid, delta, tag = joint_map[k]
                ctrl.nudge_joint(jid, delta)
                print(f"[NUDGE {tag}] pulses={ctrl.pose_summary()}\r\n", end="")
            elif k == "g":
                ctrl.grip_on()
                print(f"[GRIP] CLOSED pulses={ctrl.pose_summary()}\r\n", end="")
            elif k in ("f", "r"):
                ctrl.grip_off()
                print(f"[GRIP] OPEN / RELEASED pulses={ctrl.pose_summary()}\r\n", end="")
            elif key == "[":
                ctrl.grip_pulse = clamp(ctrl.grip_pulse - 20, GRIPPER_MIN, GRIPPER_MAX)
                ctrl.grip_on()
                print(f"[GRIP] Decreased grip_pulse -> {ctrl.grip_pulse} pulses={ctrl.pose_summary()}\r\n", end="")
            elif key == "]":
                ctrl.grip_pulse = clamp(ctrl.grip_pulse + 20, GRIPPER_MIN, GRIPPER_MAX)
                ctrl.grip_on()
                print(f"[GRIP] Increased grip_pulse -> {ctrl.grip_pulse} pulses={ctrl.pose_summary()}\r\n", end="")
            elif k == "q":
                ctrl.rotate_base(J1_LEFT)
                print(f"[ARM] Rotate LEFT (ID 1={J1_LEFT}) pulses={ctrl.pose_summary()}\r\n", end="")
            elif k == "c":
                ctrl.rotate_base(J1_CENTER)
                print(f"[ARM] Rotate CENTER (ID 1={J1_CENTER}) pulses={ctrl.pose_summary()}\r\n", end="")
            elif k == "e":
                ctrl.rotate_base(J1_RIGHT)
                print(f"[ARM] Rotate RIGHT (ID 1={J1_RIGHT}) pulses={ctrl.pose_summary()}\r\n", end="")
            elif k == "p":
                msg = ctrl.save_snapshots()
                print(f"[DATASET] {msg}\r\n", end="")
    finally:
        ctrl.stop_wheels()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print("\r\nWheels stopped; exited cleanly.\r\n", end="")


def parse_args():
    p = argparse.ArgumentParser(description="Team 2 JetAuto Pro Manual Arm + WASD + Dataset Controller")
    p.add_argument(
        "--action",
        choices=[
            "take",
            "drop_reset",
            "home",
            "up",
            "up_max",
            "up_cam",
            "down",
            "down_far",
            "down_close",
            "grip",
            "release",
            "right_drop",
            "left_drop",
            "stop",
        ],
        default=None,
        help="Optional single CLI action instead of interactive keyboard mode.",
    )
    p.add_argument("--linear", type=float, default=0.18, help="Base linear speed m/s (default: 0.18)")
    p.add_argument("--angular", type=float, default=0.45, help="Base angular speed rad/s (default: 0.45)")
    p.add_argument("--duration", type=int, default=2, help="Arm move duration in integer seconds (default: 2)")
    p.add_argument("--grip-pulse", type=int, default=700, help="Gripper close pulse [200..700] (default: 700)")
    p.add_argument(
        "--dataset-dir",
        default="/home/jetauto/team2_ws/dataset/manual",
        help="Directory on Jetson for 'p' snapshots",
    )
    p.add_argument("--depth-near", type=int, default=500, help="Near depth clip in mm for /depth_view palette (default: 500)")
    p.add_argument("--depth-far", type=int, default=3000, help="Far depth clip in mm for /depth_view palette (default: 3000)")
    p.add_argument(
        "--save-raw-depth",
        action="store_true",
        help="Also save raw uint16 millimeter PNG (depth_cam_raw_*.png) alongside colorized depth",
    )
    return p.parse_args()


def main():
    args = parse_args()
    rospy.init_node("team2_manual_arm_wasd", anonymous=True)
    ctrl = ManualArmWasdController(args)

    def sigint_handler(_sig, _frame):
        ctrl.stop_wheels()
        rospy.signal_shutdown("SIGINT")

    signal.signal(signal.SIGINT, sigint_handler)

    if args.action:
        ctrl.run_cli_action(args.action)
    else:
        run_interactive(ctrl)


if __name__ == "__main__":
    main()
