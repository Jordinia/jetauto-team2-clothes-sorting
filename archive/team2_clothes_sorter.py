#!/usr/bin/env python3
# encoding: utf-8
"""
Team 2 Autonomous Light vs. Dark/Colored Clothes Sorter for Hiwonder JetAuto Pro.

Sorting behavior:
  - LIGHT (White / light fabric):
      Lower arm -> Grip -> Lift -> Rotate RIGHT (ID 1 = 150) -> Drop -> Return Home
  - DARK_COLORED (Black / dark / bright colored fabric):
      Lower arm -> Grip -> Lift -> Rotate LEFT  (ID 1 = 850) -> Drop -> Return Home

Vision pipeline:
  - Uses CIE LAB lightness (L*) + HSV value (V) & saturation (S) with Gaussian blur
    and empty-floor background Delta-E subtraction so shadows on white fabric or
    bright colored garments (which risk color bleeding) are classified reliably.
  - Publishes annotated live stream to `/team2_clothes_sorter/image_result` for
    viewing via `web_video_server` (`:8080`).
"""

import argparse
import os
import signal
import sys
import threading
import time

import cv2
import numpy as np
import rospy
from hiwonder_servo_msgs.msg import MultiRawIdPosDur, RawIdPosDur
from sensor_msgs.msg import Image
from std_msgs.msg import Header

GRIPPER_MIN = 200
GRIPPER_MAX = 700
SERVO_MIN = 0
SERVO_MAX = 1000

J1_CENTER = 500
J1_RIGHT = 150  # Light / White basket
J1_LEFT = 850   # Dark / Colored basket

POSE_OBSERVE_ARM = {2: 700, 3: 15, 4: 290, 5: 500}      # Compact folded wrist-cam observe/home pose (wider view, ID4=290)
POSE_CARRY_HIGH_ARM = {2: 375, 3: 435, 4: 575, 5: 500}  # High & forward carry (x=0.238m, z=0.583m)
POSE_PICK_FAR_ARM = {2: 173, 3: 307, 4: 395, 5: 500}    # Far-reach floor pickup (x=0.320m, z=0.030m, pitch=60)
POSE_PICK_MAX_FAR_ARM = {2: 133, 3: 322, 4: 482, 5: 500}  # Extra-far pickup (x=0.350m, z=0.025m, pitch=45)
POSE_PICK_CLOSE_ARM = {2: 228, 3: 289, 4: 273, 5: 500}  # Original close pickup (x=0.264m, z=0.055m)
POSE_DROP_ARM = {2: 350, 3: 360, 4: 480, 5: 500}        # Elevated basket drop (reach=0.364m, z=0.424m)

PICK_POSES = {
    "far": POSE_PICK_FAR_ARM,
    "max-far": POSE_PICK_MAX_FAR_ARM,
    "close": POSE_PICK_CLOSE_ARM,
}


def clamp(val, lo, hi):
    return max(lo, min(hi, int(val)))


def ros_image_to_bgr(msg):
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


def bgr_to_ros_image(bgr, frame_id="team2_clothes_sorter"):
    h, w = bgr.shape[:2]
    msg = Image()
    msg.header = Header(stamp=rospy.Time.now(), frame_id=frame_id)
    msg.height = h
    msg.width = w
    msg.encoding = "bgr8"
    msg.step = w * 3
    msg.data = np.ascontiguousarray(bgr, dtype=np.uint8).tobytes()
    return msg


def parse_pair(text):
    a, b = text.split(",")
    return int(a.strip()), int(b.strip())


class Team2ClothesSorter:
    def __init__(self, args):
        self.args = args
        self.roi_x1, self.roi_x2 = parse_pair(args.roi_x)
        self.roi_y1, self.roi_y2 = parse_pair(args.roi_y)
        self.grip_pulse = clamp(args.grip_pulse, GRIPPER_MIN, GRIPPER_MAX)
        self.right_pulse = clamp(args.right_pulse, SERVO_MIN, SERVO_MAX)
        self.left_pulse = clamp(args.left_pulse, SERVO_MIN, SERVO_MAX)
        self.pick_arm = PICK_POSES[args.pick_reach]
        self.move_dur = max(1, int(round(args.duration)))
        self.grip_dur = 1

        self.running = True
        self.busy = False
        self.lock = threading.Lock()
        self.latest_bgr = None
        self.bg_lab_mean = None
        self.bg_samples = []
        self.need_bg_calibration = not args.no_bg_cal

        self.stable_label = None
        self.stable_count = 0
        self.last_cycle_done_ts = 0.0
        self.waiting_clear = False
        self.enter_requested = False

        self.servo_pub = rospy.Publisher(
            "/servo_controllers/port_id_1/multi_id_pos_dur", MultiRawIdPosDur, queue_size=1
        )
        self.debug_pub = rospy.Publisher("~image_result", Image, queue_size=1)
        rospy.Subscriber(args.camera_topic, Image, self._image_cb, queue_size=1)

        rospy.sleep(0.8)
        if not args.dry_run:
            self.move_home(open_gripper=True)

    def _image_cb(self, msg):
        bgr = ros_image_to_bgr(msg)
        if bgr is not None:
            with self.lock:
                self.latest_bgr = bgr

    def send_servos(self, pairs, duration_sec):
        dur = max(1, int(round(duration_sec)))
        items = []
        for sid, pulse in pairs:
            sid_i = int(sid)
            p = clamp(pulse, GRIPPER_MIN, GRIPPER_MAX) if sid_i == 10 else clamp(pulse, SERVO_MIN, SERVO_MAX)
            items.append(RawIdPosDur(id=sid_i, position=p, duration=dur))
        self.servo_pub.publish(MultiRawIdPosDur(id_pos_dur_list=items))

    def move_pose(self, j1_pulse, arm_dict, grip_pulse, duration_sec):
        pairs = [
            (1, j1_pulse),
            (2, arm_dict[2]),
            (3, arm_dict[3]),
            (4, arm_dict[4]),
            (5, arm_dict[5]),
            (10, grip_pulse),
        ]
        self.send_servos(pairs, duration_sec)
        rospy.sleep(duration_sec + 0.35)

    def move_home(self, open_gripper=True):
        grip = GRIPPER_MIN if open_gripper else self.grip_pulse
        self.move_pose(J1_CENTER, POSE_OBSERVE_ARM, grip, self.move_dur)

    def _pickup_and_lift_high(self):
        """Lower to configured floor reach, close gripper, and lift to high carry pose."""
        self.move_pose(J1_CENTER, self.pick_arm, GRIPPER_MIN, self.move_dur)
        if not self.running:
            return False
        self.send_servos([(10, self.grip_pulse)], self.grip_dur)
        rospy.sleep(self.grip_dur + 0.35)
        self.move_pose(J1_CENTER, POSE_CARRY_HIGH_ARM, self.grip_pulse, self.move_dur)
        return self.running

    def _rotate_drop_and_return(self, category):
        """Rotate to designated basket while carried high, drop cleanly, and return to observe pose."""
        target_j1 = self.right_pulse if category == "LIGHT" else self.left_pulse
        self.send_servos([(1, target_j1)], self.move_dur)
        rospy.sleep(self.move_dur + 0.35)
        self.move_pose(target_j1, POSE_DROP_ARM, self.grip_pulse, self.move_dur)
        self.send_servos([(10, GRIPPER_MIN)], self.grip_dur)
        rospy.sleep(self.grip_dur + 0.35)
        self.move_pose(target_j1, POSE_CARRY_HIGH_ARM, GRIPPER_MIN, self.move_dur)
        self.move_home(open_gripper=True)

    def execute_sort_sequence(self, category):
        """
        Execute physical pickup and bin placement:
          - LIGHT        -> grip -> lift high -> rotate RIGHT -> drop -> home
          - DARK_COLORED -> grip -> lift high -> rotate LEFT  -> drop -> home
        """
        if self.args.dry_run:
            target = "RIGHT" if category == "LIGHT" else "LEFT"
            rospy.loginfo(f"[DRY-RUN] Detected {category} -> would grip, lift high, rotate {target}, and drop.")
            rospy.sleep(1.0)
            return

        target_j1 = self.right_pulse if category == "LIGHT" else self.left_pulse
        direction_name = "RIGHT" if category == "LIGHT" else "LEFT"
        rospy.loginfo(f"[ACTION] Executing {category} sort (reach={self.args.pick_reach}) -> rotate {direction_name} (ID 1={target_j1})")

        if not self._pickup_and_lift_high():
            return
        self._rotate_drop_and_return(category)

    def execute_pick_first_sequence(self):
        """Grip and lift garment high first, classify while held, then rotate and drop."""
        if self.args.dry_run:
            rospy.loginfo("[DRY-RUN] pick-first mode: classifying live frame directly.")
            return

        if not self._pickup_and_lift_high():
            return

        rospy.sleep(0.4)
        with self.lock:
            bgr = None if self.latest_bgr is None else self.latest_bgr.copy()
        if bgr is None:
            self.move_home(open_gripper=True)
            return

        category, metrics, vis = self.classify_frame(bgr)
        self.debug_pub.publish(bgr_to_ros_image(vis))
        if category is None:
            category = "DARK_COLORED"
        rospy.loginfo(f"[PICK-FIRST] Classified held garment as {category}: {metrics}")
        self._rotate_drop_and_return(category)

    def classify_frame(self, bgr):
        """Classify central ROI into LIGHT vs DARK_COLORED using LAB + HSV + optional background Delta-E."""
        h, w = bgr.shape[:2]
        x1 = clamp(self.roi_x1, 0, w - 2)
        x2 = clamp(self.roi_x2, x1 + 1, w)
        y1 = clamp(self.roi_y1, 0, h - 2)
        y2 = clamp(self.roi_y2, y1 + 1, h)

        roi_bgr = bgr[y1:y2, x1:x2]
        blur_bgr = cv2.GaussianBlur(roi_bgr, (5, 5), 0)
        roi_lab = cv2.cvtColor(blur_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
        roi_hsv = cv2.cvtColor(blur_bgr, cv2.COLOR_BGR2HSV).astype(np.float32)

        # Collect empty-floor baseline if requested
        if self.need_bg_calibration:
            self.bg_samples.append(roi_lab)
            vis = bgr.copy()
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 255), 2)
            cv2.putText(
                vis,
                f"Calibrating empty ROI ({len(self.bg_samples)}/15)...",
                (15, 32),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 255),
                2,
            )
            if len(self.bg_samples) >= 15:
                self.bg_lab_mean = np.mean(self.bg_samples, axis=0)
                self.need_bg_calibration = False
                self.bg_samples = []
                rospy.loginfo("Empty-floor LAB baseline calibration complete.")
            return None, {"mode": "CALIBRATING"}, vis

        mask_mode = "FULL_ROI"
        fg_ratio = 1.0
        if self.bg_lab_mean is not None:
            delta_e = np.linalg.norm(roi_lab - self.bg_lab_mean, axis=2)
            fg_mask = delta_e > self.args.bg_thresh
            fg_ratio = float(np.mean(fg_mask))
            if fg_ratio >= self.args.fg_ratio:
                mask_mode = "FG"
                l_vals = roi_lab[:, :, 0][fg_mask]
                s_vals = roi_hsv[:, :, 1][fg_mask]
                v_vals = roi_hsv[:, :, 2][fg_mask]
            else:
                l_vals = roi_lab[:, :, 0].ravel()
                s_vals = roi_hsv[:, :, 1].ravel()
                v_vals = roi_hsv[:, :, 2].ravel()
        else:
            l_vals = roi_lab[:, :, 0].ravel()
            s_vals = roi_hsv[:, :, 1].ravel()
            v_vals = roi_hsv[:, :, 2].ravel()

        mean_l = float(np.mean(l_vals))
        mean_s = float(np.mean(s_vals))
        mean_v = float(np.mean(v_vals))

        present = (self.bg_lab_mean is None) or (fg_ratio >= self.args.fg_ratio)
        is_light = (mean_l >= self.args.l_min) and (mean_v >= self.args.v_min) and (mean_s <= self.args.s_max)
        category = ("LIGHT" if is_light else "DARK_COLORED") if present else None

        vis = bgr.copy()
        if category == "LIGHT":
            box_color = (255, 255, 255)
            banner = f"LIGHT -> RIGHT | L={mean_l:.0f} S={mean_s:.0f} V={mean_v:.0f}"
        elif category == "DARK_COLORED":
            box_color = (0, 140, 255)
            banner = f"DARK/COLOR -> LEFT | L={mean_l:.0f} S={mean_s:.0f} V={mean_v:.0f}"
        else:
            box_color = (160, 160, 160)
            banner = f"EMPTY (FG={fg_ratio*100:.0f}%) | L={mean_l:.0f} S={mean_s:.0f} V={mean_v:.0f}"

        cv2.rectangle(vis, (x1, y1), (x2, y2), box_color, 2)
        cv2.rectangle(vis, (0, 0), (w, 42), (25, 25, 25), -1)
        cv2.putText(vis, banner, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, box_color, 2)
        cv2.putText(
            vis,
            f"Mode:{self.args.trigger} Mask:{mask_mode} FG:{fg_ratio*100:.0f}%",
            (10, h - 14),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (220, 220, 220),
            1,
        )

        metrics = {"L": round(mean_l, 1), "S": round(mean_s, 1), "V": round(mean_v, 1), "fg_ratio": round(fg_ratio, 3)}
        return category, metrics, vis

    def save_labeled_sample(self, bgr, category):
        if not self.args.save_dataset or category is None:
            return
        folder = "light" if category == "LIGHT" else "dark_colored"
        out_dir = os.path.join(self.args.dataset_dir, folder)
        os.makedirs(out_dir, exist_ok=True)
        ts = time.strftime("%Y%m%d_%H%M%S") + f"_{int((time.time() % 1) * 1000):03d}"
        path = os.path.join(out_dir, f"sorter_{ts}.jpg")
        cv2.imwrite(path, bgr)
        rospy.loginfo(f"[DATASET] Saved {path}")

    def _stdin_listener(self):
        print("\nControls: press [ENTER] to sort current garment, [b]+ENTER to recalibrate empty floor, [q]+ENTER to quit.\n")
        while self.running and not rospy.is_shutdown():
            try:
                line = sys.stdin.readline()
                if not line:
                    break
                cmd = line.strip().lower()
                if cmd == "q":
                    self.running = False
                    rospy.signal_shutdown("User quit")
                    break
                elif cmd == "b":
                    self.bg_samples = []
                    self.need_bg_calibration = True
                    print("Recalibrating empty-floor baseline (keep pickup zone clear)...")
                else:
                    self.enter_requested = True
            except Exception:
                break

    def spin(self):
        if self.args.trigger in ("enter", "pick-first") and sys.stdin.isatty():
            threading.Thread(target=self._stdin_listener, daemon=True).start()

        rate = rospy.Rate(15)
        while self.running and not rospy.is_shutdown():
            with self.lock:
                bgr = None if self.latest_bgr is None else self.latest_bgr.copy()

            if bgr is None:
                rate.sleep()
                continue

            category, metrics, vis = self.classify_frame(bgr)
            self.debug_pub.publish(bgr_to_ros_image(vis))

            if self.need_bg_calibration:
                rate.sleep()
                continue

            if self.args.trigger == "auto":
                if category is None:
                    self.waiting_clear = False
                    self.stable_label = None
                    self.stable_count = 0
                elif not self.waiting_clear and (time.time() - self.last_cycle_done_ts) >= self.args.cooldown:
                    if category == self.stable_label:
                        self.stable_count += 1
                    else:
                        self.stable_label = category
                        self.stable_count = 1
                    if self.stable_count >= self.args.stable_frames:
                        rospy.loginfo(f"[AUTO] Locked {category} ({metrics})")
                        self.save_labeled_sample(bgr, category)
                        self.execute_sort_sequence(category)
                        self.last_cycle_done_ts = time.time()
                        self.waiting_clear = True
                        self.stable_label = None
                        self.stable_count = 0
                        if self.args.once:
                            break

            elif self.args.trigger == "enter" and self.enter_requested:
                self.enter_requested = False
                # In manual ENTER trigger mode, classify full ROI even if background delta is below fg_ratio
                if category is None:
                    saved_bg = self.bg_lab_mean
                    self.bg_lab_mean = None
                    category, metrics, vis = self.classify_frame(bgr)
                    self.bg_lab_mean = saved_bg
                rospy.loginfo(f"[ENTER] Decision={category} ({metrics})")
                self.save_labeled_sample(bgr, category)
                self.execute_sort_sequence(category)
                if self.args.once:
                    break

            elif self.args.trigger == "pick-first" and self.enter_requested:
                self.enter_requested = False
                self.execute_pick_first_sequence()
                if self.args.once:
                    break

            rate.sleep()


def parse_args():
    p = argparse.ArgumentParser(description="Team 2 JetAuto Pro Light vs. Dark/Colored Clothes Sorter")
    p.add_argument("--camera-topic", default="/usb_cam/image_raw", help="Input RGB image topic")
    p.add_argument(
        "--trigger",
        choices=["enter", "auto", "pick-first"],
        default="enter",
        help="Trigger mode: enter (press Enter per garment), auto (continuous), or pick-first (grip then classify)",
    )
    p.add_argument("--roi-x", default="200,440", help="ROI x_min,x_max pixels (default: 200,440)")
    p.add_argument("--roi-y", default="160,360", help="ROI y_min,y_max pixels (default: 160,360)")
    p.add_argument("--l-min", type=float, default=145.0, help="Min CIE LAB L* [0..255] for LIGHT (default: 145)")
    p.add_argument("--v-min", type=float, default=140.0, help="Min HSV V [0..255] for LIGHT (default: 140)")
    p.add_argument("--s-max", type=float, default=65.0, help="Max HSV S [0..255] for LIGHT (default: 65)")
    p.add_argument("--bg-thresh", type=float, default=18.0, help="LAB Delta-E threshold vs empty floor (default: 18)")
    p.add_argument("--fg-ratio", type=float, default=0.18, help="Min foreground ratio in ROI (default: 0.18)")
    p.add_argument("--stable-frames", type=int, default=12, help="Consecutive frames in auto mode (default: 12)")
    p.add_argument("--cooldown", type=float, default=3.0, help="Seconds between auto cycles (default: 3.0)")
    p.add_argument("--no-bg-cal", action="store_true", help="Skip startup empty-floor calibration")
    p.add_argument(
        "--pick-reach",
        choices=["far", "max-far", "close"],
        default="far",
        help="Pickup forward reach preset: far (x=0.32m), max-far (x=0.35m), or close (x=0.26m) (default: far)",
    )
    p.add_argument("--grip-pulse", type=int, default=700, help="Gripper closed pulse [200..700] (default: 700)")
    p.add_argument("--right-pulse", type=int, default=J1_RIGHT, help="ID 1 pulse for LIGHT/RIGHT bin (default: 150)")
    p.add_argument("--left-pulse", type=int, default=J1_LEFT, help="ID 1 pulse for DARK_COLORED/LEFT bin (default: 850)")
    p.add_argument("--duration", type=int, default=2, help="Arm servo duration in integer seconds (default: 2)")
    p.add_argument("--dry-run", action="store_true", help="Classify and publish overlay stream without moving arm")
    p.add_argument("--once", action="store_true", help="Run one sort cycle and exit")
    p.add_argument("--save-dataset", action="store_true", help="Save classified garment images to --dataset-dir")
    p.add_argument("--dataset-dir", default="/home/jetauto/team2_ws/dataset", help="Dataset directory on Jetson")
    return p.parse_args()


def main():
    args = parse_args()
    rospy.init_node("team2_clothes_sorter", anonymous=False)
    sorter = Team2ClothesSorter(args)

    def sigint_handler(_sig, _frame):
        sorter.running = False
        rospy.signal_shutdown("SIGINT")

    signal.signal(signal.SIGINT, sigint_handler)
    sorter.spin()


if __name__ == "__main__":
    main()
