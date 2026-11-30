#!/usr/bin/env python3
# encoding: utf-8
"""
Team 2 9-Point Floor Touch & Tape-Mark Calibration Helper for Hiwonder JetAuto Pro.

Guides the user through touching 6-9 floor points with the closed gripper tip
(ID 10 = 680), placing numbered tape marks at each contact point, logging the
exact arm Forward-Kinematics (x, y, z) coordinates in meters relative to the arm
base frame, and moving the arm out of the Orbbec camera view for capture_frames.py.

Hardware rules enforced:
  - Integer seconds duration (>= 1) on /servo_controllers/port_id_1/multi_id_pos_dur
  - Gripper servo ID 10 clamped to [200, 700]
"""

import argparse
import csv
import glob
import json
import os
import signal
import sys
import time

import rospy
from hiwonder_servo_msgs.msg import MultiRawIdPosDur, RawIdPosDur
from hiwonder_servo_msgs.msg import ServoStateList

try:
    import jetauto_kinematics.transform as transform
    from jetauto_kinematics.forward_kinematics import ForwardKinematics
    from jetauto_kinematics.inverse_kinematics import get_ik
    HAS_KINEMATICS = True
except Exception as exc:
    HAS_KINEMATICS = False
    KIN_ERR = str(exc)

if os.name != "nt":
    import select
    import termios
    import tty

GRIPPER_MIN = 200
GRIPPER_MAX = 700
TIP_CLOSED_PULSE = 680  # Pointed closed gripper tip for precise floor contact

# Out-of-view pose: rotate base +90 deg left (875) and fold arm back so Orbbec RGB sees the floor clearly
POSE_OUT_OF_VIEW = [875, 750, 15, 200, 500, GRIPPER_MIN]
POSE_HOME = [500, 700, 15, 215, 500, TIP_CLOSED_PULSE]

# 3x3 reachable floor grid in arm-base coordinates (meters)
GRID_TARGETS = [
    ("P1", 0.18, -0.09),
    ("P2", 0.18,  0.00),
    ("P3", 0.18,  0.09),
    ("P4", 0.23, -0.09),
    ("P5", 0.23,  0.00),
    ("P6", 0.23,  0.09),
    ("P7", 0.28, -0.09),
    ("P8", 0.28,  0.00),
    ("P9", 0.28,  0.09),
]

# Verified IK pulses at z=0.04 m, pitch=+75 deg as boundary fallbacks
FALLBACK_GRID_PULSES = [
    [389, 312, 62, 439, 500],
    [500, 330, 15, 467, 500],
    [611, 312, 62, 439, 500],
    [411, 260, 179, 373, 500],
    [500, 282, 132, 398, 500],
    [589, 260, 179, 373, 500],
    [426, 170, 370, 273, 500],
    [500, 206, 295, 311, 500],
    [574, 170, 370, 273, 500],
]

CONTROLS_HELP = """
====================================================================
  Team 2 9-Point Floor Tape-Mark Calibration Helper
====================================================================
  Cartesian / Joint Fine-Tuning (before sticking tape):
    i / k  : Reach forward (+x) / pull back (-x) by 1 cm (or J2/J3 nudge)
    j / l  : Shift left (+y) / right (-y) by 1 cm (or J1 nudge)
    w / s  : Raise (+z) / lower (-z) by 0.5 cm until gripper touches floor
    q / e  : Fine pitch wrist up / down (Joint 4 ±15 pulse)
    ENTER  : Log current (x, y, z) + pulses for this tape mark & advance
    n      : Skip to next grid target without logging
    o      : Move arm OUT OF VIEW (for capture_frames.py --tag tape_marks)
    h      : Move arm to centered HOME pose
    Ctrl+C : Exit and print final (x, y) table
====================================================================
"""


def clamp(val, lo, hi):
    return max(lo, min(hi, int(round(val))))


def default_out_dir():
    for c in sorted(glob.glob("/media/jetauto/*")):
        if os.path.isdir(c) and os.access(c, os.W_OK):
            return os.path.join(c, "garment_dataset")
    return os.path.expanduser("~/garment_dataset")


def get_key_linux(settings, timeout=0.1):
    tty.setraw(sys.stdin.fileno())
    try:
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            return sys.stdin.read(1)
        return ""
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


class FloorGridCalibrator:
    def __init__(self, args):
        self.args = args
        self.dur = max(1, int(round(args.duration)))
        self.fk = ForwardKinematics(debug=False) if HAS_KINEMATICS else None
        self.current_pulses = [500, 700, 15, 215, 500]
        self.measured_pulses = None
        self.grip_pulse = clamp(args.grip_pulse, GRIPPER_MIN, GRIPPER_MAX)

        self.servo_pub = rospy.Publisher(
            "/servo_controllers/port_id_1/multi_id_pos_dur", MultiRawIdPosDur, queue_size=1
        )
        rospy.Subscriber("/servo_controllers/port_id_1/servo_states", ServoStateList, self._servo_cb, queue_size=1)

        self.target_z = float(args.init_z)
        self.target_x = GRID_TARGETS[0][1]
        self.target_y = GRID_TARGETS[0][2]
        self.records = []

        os.makedirs(args.out_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.csv_path = os.path.join(args.out_dir, f"tape_marks_xy_{stamp}.csv")
        self.json_path = os.path.join(args.out_dir, f"tape_marks_xy_{stamp}.json")

        rospy.sleep(0.6)

    def _servo_cb(self, msg):
        by_id = {s.id: int(s.position) for s in msg.servo_states}
        if all(sid in by_id for sid in (1, 2, 3, 4, 5)):
            self.measured_pulses = [by_id[1], by_id[2], by_id[3], by_id[4], by_id[5]]

    def send_arm(self, pulses5, grip_pulse=None, duration_sec=None):
        dur = self.dur if duration_sec is None else max(1, int(round(duration_sec)))
        gp = self.grip_pulse if grip_pulse is None else clamp(grip_pulse, GRIPPER_MIN, GRIPPER_MAX)
        p = [clamp(v, 0, 1000) for v in pulses5]
        self.current_pulses = list(p)
        items = [
            RawIdPosDur(id=1, position=p[0], duration=dur),
            RawIdPosDur(id=2, position=p[1], duration=dur),
            RawIdPosDur(id=3, position=p[2], duration=dur),
            RawIdPosDur(id=4, position=p[3], duration=dur),
            RawIdPosDur(id=5, position=p[4], duration=dur),
            RawIdPosDur(id=10, position=gp, duration=dur),
        ]
        self.servo_pub.publish(MultiRawIdPosDur(id_pos_dur_list=items))

    def compute_fk(self, pulses5):
        if not HAS_KINEMATICS or self.fk is None:
            return None
        try:
            rad = transform.pulse2angle(pulses5)
            pos, _quat = self.fk.get_fk(rad)
            return [round(float(pos[0]), 4), round(float(pos[1]), 4), round(float(pos[2]), 4)]
        except Exception:
            return None

    def solve_ik_nearest(self, x, y, z):
        if not HAS_KINEMATICS:
            return None
        try:
            # Downward gripper pitch convention in jetauto_kinematics is positive (~75..85 deg)
            sols = get_ik([x, y, z], 75, [45, 95], 2)
            if not sols:
                return None
            best = None
            best_dist = 1e9
            for s in sols:
                for p in transform.angle2pulse(s[0]):
                    cand = [clamp(v, 0, 1000) for v in p]
                    dist = sum(abs(a - b) for a, b in zip(cand, self.current_pulses))
                    if dist < best_dist:
                        best_dist = dist
                        best = cand
            return best
        except Exception:
            return None

    def move_to_grid_point(self, idx):
        label, x, y = GRID_TARGETS[idx]
        self.target_x, self.target_y = x, y
        z = self.target_z
        sol = self.solve_ik_nearest(x, y, z)
        if sol is None:
            sol = list(FALLBACK_GRID_PULSES[idx])
            mode = "fallback-pulse"
        else:
            mode = "IK"
        self.send_arm(sol, self.grip_pulse, self.dur)
        fk_xyz = self.compute_fk(sol)
        print(
            f"\r\n[{label}] ({mode}) target=({x:.3f}, {y:.3f}, {z:.3f}) "
            f"pulses={sol} FK={fk_xyz}\r\n",
            end="",
        )

    def nudge_cartesian_or_joint(self, dx=0.0, dy=0.0, dz=0.0, dj4=0):
        if dj4 != 0:
            p = list(self.current_pulses)
            p[3] = clamp(p[3] + dj4, 0, 1000)
            self.send_arm(p, self.grip_pulse, 1)
            fk_xyz = self.compute_fk(p)
            print(f"[J4 nudge] pulses={p} FK={fk_xyz}\r\n", end="")
            return

        nx = self.target_x + dx
        ny = self.target_y + dy
        nz = self.target_z + dz
        sol = self.solve_ik_nearest(nx, ny, nz)
        if sol is not None:
            self.target_x, self.target_y, self.target_z = nx, ny, nz
            self.send_arm(sol, self.grip_pulse, 1)
            fk_xyz = self.compute_fk(sol)
            print(f"[IK nudge] target=({nx:.3f}, {ny:.3f}, {nz:.3f}) pulses={sol} FK={fk_xyz}\r\n", end="")
            return

        # Fallback to small safe joint nudges if IK cannot solve
        p = list(self.current_pulses)
        if dx != 0.0:
            p[1] = clamp(p[1] - int(round(dx * 1500)), 0, 1000)
        if dy != 0.0:
            p[0] = clamp(p[0] + int(round(dy * 1500)), 0, 1000)
        if dz != 0.0:
            p[2] = clamp(p[2] - int(round(dz * 2000)), 0, 1000)
            p[3] = clamp(p[3] + int(round(dz * 1000)), 0, 1000)
        self.send_arm(p, self.grip_pulse, 1)
        fk_xyz = self.compute_fk(p)
        print(f"[Joint nudge] pulses={p} FK={fk_xyz}\r\n", end="")

    def log_point(self, label):
        pulses_to_use = self.current_pulses
        fk_xyz = self.compute_fk(pulses_to_use)
        if fk_xyz is None:
            fk_xyz = [round(self.target_x, 4), round(self.target_y, 4), round(self.target_z, 4)]
        rec = {
            "point": label,
            "x_m": fk_xyz[0],
            "y_m": fk_xyz[1],
            "z_m": fk_xyz[2],
            "pulses": list(pulses_to_use),
            "grip_pulse": self.grip_pulse,
            "measured_pulses": self.measured_pulses,
        }
        self.records.append(rec)
        self._flush_files()
        print(f"[LOGGED {label}] x={rec['x_m']:.4f} m, y={rec['y_m']:.4f} m, z={rec['z_m']:.4f} m | pulses={pulses_to_use}\r\n", end="")

    def _flush_files(self):
        with open(self.csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["point", "x_m", "y_m", "z_m", "id1", "id2", "id3", "id4", "id5", "grip_pulse"])
            for r in self.records:
                w.writerow([r["point"], r["x_m"], r["y_m"], r["z_m"], *r["pulses"], r["grip_pulse"]])
        with open(self.json_path, "w") as f:
            json.dump(self.records, f, indent=2)

    def move_out_of_view(self):
        self.send_arm(POSE_OUT_OF_VIEW[:5], POSE_OUT_OF_VIEW[5], self.dur)
        print("[ARM] Moved OUT OF CAMERA VIEW for capture_frames.py (--tag tape_marks).\r\n", end="")

    def print_summary(self):
        print("\n=== Tape-Mark Coordinates Summary (Send to JC) ===")
        if not self.records:
            print("No points logged.")
            return
        print("| Point | x (m) | y (m) | z (m) | Servo Pulses [1..5] |")
        print("| :--- | ---: | ---: | ---: | :--- |")
        for r in self.records:
            print(f"| {r['point']} | {r['x_m']:.4f} | {r['y_m']:.4f} | {r['z_m']:.4f} | {r['pulses']} |")
        print(f"Saved CSV : {self.csv_path}")
        print(f"Saved JSON: {self.json_path}")


def run_interactive(cal):
    if os.name == "nt":
        print("Run this calibration script on the Jetson Nano with `ssh -t`.")
        return
    if not sys.stdin.isatty():
        print("ERROR: No TTY detected. Run with `ssh -t jetauto@<ROBOT_IP> ...`.", file=sys.stderr)
        sys.exit(1)

    settings = termios.tcgetattr(sys.stdin)
    print(CONTROLS_HELP.replace("\n", "\r\n"), end="")
    if not HAS_KINEMATICS:
        print(f"[WARN] jetauto_kinematics unavailable ({KIN_ERR}); using joint-nudge fallback.\r\n", end="")

    idx = 0
    cal.send_arm(POSE_HOME[:5], cal.grip_pulse, cal.dur)
    rospy.sleep(cal.dur + 0.3)
    cal.move_to_grid_point(idx)

    try:
        while not rospy.is_shutdown():
            key = get_key_linux(settings, timeout=0.1)
            if key == "\x03":
                break
            k = key.lower()
            if k == "w":
                cal.nudge_cartesian_or_joint(dz=0.005)
            elif k == "s":
                cal.nudge_cartesian_or_joint(dz=-0.005)
            elif k == "i":
                cal.nudge_cartesian_or_joint(dx=0.01)
            elif k == "k":
                cal.nudge_cartesian_or_joint(dx=-0.01)
            elif k == "j":
                cal.nudge_cartesian_or_joint(dy=0.01)
            elif k == "l":
                cal.nudge_cartesian_or_joint(dy=-0.01)
            elif k == "q":
                cal.nudge_cartesian_or_joint(dj4=15)
            elif k == "e":
                cal.nudge_cartesian_or_joint(dj4=-15)
            elif key in ("\r", "\n"):
                label = GRID_TARGETS[idx][0] if idx < len(GRID_TARGETS) else f"P{len(cal.records) + 1}"
                cal.log_point(label)
                idx += 1
                if idx < len(GRID_TARGETS):
                    cal.move_to_grid_point(idx)
                else:
                    print("\r\nAll 9 grid points logged! Moving arm OUT OF VIEW...\r\n", end="")
                    cal.move_out_of_view()
            elif k == "n":
                idx = (idx + 1) % len(GRID_TARGETS)
                cal.move_to_grid_point(idx)
            elif k == "o":
                cal.move_out_of_view()
            elif k == "h":
                cal.send_arm(POSE_HOME[:5], cal.grip_pulse, cal.dur)
                print("[ARM] Moved to HOME pose.\r\n", end="")
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        cal.print_summary()


def parse_args():
    p = argparse.ArgumentParser(description="Team 2 9-point floor tape-mark calibration helper")
    p.add_argument("--out-view", action="store_true", help="Immediately swing arm out of Orbbec view and exit")
    p.add_argument("--init-z", type=float, default=0.04, help="Initial IK height z (m) in arm base frame (default: 0.04)")
    p.add_argument("--duration", type=int, default=2, help="Servo move duration in integer seconds (default: 2)")
    p.add_argument("--grip-pulse", type=int, default=TIP_CLOSED_PULSE, help="Closed tip pulse [200..700] (default: 680)")
    p.add_argument("--out-dir", default=default_out_dir(), help="Output directory for tape_marks_xy.csv/.json")
    return p.parse_args()


def main():
    args = parse_args()
    rospy.init_node("team2_floor_grid_calibration", anonymous=True)
    cal = FloorGridCalibrator(args)

    def sigint_handler(_sig, _frame):
        rospy.signal_shutdown("SIGINT")

    signal.signal(signal.SIGINT, sigint_handler)

    if args.out_view:
        cal.move_out_of_view()
        rospy.sleep(cal.dur + 0.3)
        return
    run_interactive(cal)


if __name__ == "__main__":
    main()
