#!/usr/bin/env python3
# encoding: utf-8
"""
Team 2 Return-and-Drop Basket Simulation Script for Hiwonder JetAuto Pro.

Simulates driving up to a front basket (optional) from the right-carry pose
and executing the 4-stage return-and-drop sequence:
  1. Rotate arm base to CENTER (ID 1 = 500) in High & Forward pose holding grip_pulse
  2. Stretch arm AS FAR FORWARD AS POSSIBLE over the basket
  3. Open gripper (ID 10 = 200) to release the garment
  4. Return arm to Normal Compact Center ([500, 700, 15, 215, 500, 200])

Hardware rules enforced:
  - Integer seconds duration (>= 1) on /servo_controllers/port_id_1/multi_id_pos_dur
  - Gripper servo ID 10 clamped to [200, 700]
"""

import argparse
import math
import signal
import time

import rospy
from geometry_msgs.msg import Twist
from hiwonder_servo_msgs.msg import MultiRawIdPosDur, RawIdPosDur

GRIPPER_MIN = 200
GRIPPER_MAX = 700
SERVO_MIN = 0
SERVO_MAX = 1000
J1_CENTER = 500

POSE_CARRY_HIGH = {2: 375, 3: 435, 4: 575, 5: 500}
POSE_COMPACT_NORMAL = {2: 700, 3: 15, 4: 290, 5: 500}

STRETCH_PRESETS = {
    "basket": {
        "joints": {2: 160, 3: 500, 4: 500, 5: 500},
        "desc": "x=0.427m (+30.4cm ahead of bumper), z=0.290m, pitch=-8.4 deg",
    },
    "full-horiz": {
        "joints": {2: 125, 3: 500, 4: 500, 5: 500},
        "desc": "x=0.432m (+30.9cm ahead of bumper), z=0.227m, pitch=0.0 deg",
    },
    "high-basket": {
        "joints": {2: 210, 3: 490, 4: 500, 5: 500},
        "desc": "x=0.409m (+28.6cm ahead of bumper), z=0.366m, pitch=-18.0 deg",
    },
    "low": {
        "joints": {2: 130, 3: 450, 4: 480, 5: 500},
        "desc": "x=0.423m (+30.0cm ahead of bumper), z=0.159m, pitch=+15.6 deg",
    },
}


def clamp(val, lo, hi):
    return max(lo, min(hi, int(val)))


class ReturnAndDropBasket:
    def __init__(self, args):
        self.args = args
        self.dur = max(1, int(round(args.duration)))
        self.grip_dur = 1
        self.grip_pulse = clamp(args.grip_pulse, GRIPPER_MIN, GRIPPER_MAX)

        self.cmd_vel_pub = rospy.Publisher("/jetauto_controller/cmd_vel", Twist, queue_size=1)
        self.servo_pub = rospy.Publisher(
            "/servo_controllers/port_id_1/multi_id_pos_dur", MultiRawIdPosDur, queue_size=1
        )
        rospy.sleep(0.6)

    def publish_twist(self, lin_x=0.0, ang_z=0.0):
        t = Twist()
        t.linear.x = float(lin_x)
        t.angular.z = float(ang_z)
        self.cmd_vel_pub.publish(t)

    def stop_wheels(self):
        self.publish_twist(0.0, 0.0)

    def drive_timed(self, lin_x, ang_z, duration_sec):
        if duration_sec <= 0.0:
            return
        rate = rospy.Rate(20)
        end_t = time.time() + duration_sec
        try:
            while not rospy.is_shutdown() and time.time() < end_t:
                self.publish_twist(lin_x, ang_z)
                rate.sleep()
        finally:
            self.stop_wheels()

    def send_pose(self, j1_pulse, joints_dict, grip_pulse, duration_sec):
        dur = max(1, int(round(duration_sec)))
        gp = clamp(grip_pulse, GRIPPER_MIN, GRIPPER_MAX)
        items = [
            RawIdPosDur(id=1, position=clamp(j1_pulse, SERVO_MIN, SERVO_MAX), duration=dur),
            RawIdPosDur(id=2, position=clamp(joints_dict[2], SERVO_MIN, SERVO_MAX), duration=dur),
            RawIdPosDur(id=3, position=clamp(joints_dict[3], SERVO_MIN, SERVO_MAX), duration=dur),
            RawIdPosDur(id=4, position=clamp(joints_dict[4], SERVO_MIN, SERVO_MAX), duration=dur),
            RawIdPosDur(id=5, position=clamp(joints_dict[5], SERVO_MIN, SERVO_MAX), duration=dur),
            RawIdPosDur(id=10, position=gp, duration=dur),
        ]
        self.servo_pub.publish(MultiRawIdPosDur(id_pos_dur_list=items))

    def send_gripper(self, grip_pulse):
        gp = clamp(grip_pulse, GRIPPER_MIN, GRIPPER_MAX)
        self.servo_pub.publish(
            MultiRawIdPosDur(id_pos_dur_list=[RawIdPosDur(id=10, position=gp, duration=self.grip_dur)])
        )

    def run(self):
        try:
            if abs(self.args.turn_deg) > 1e-3:
                ang_mag = max(abs(self.args.angular_speed), 1e-3)
                ang_z = math.copysign(ang_mag, self.args.turn_deg)
                turn_sec = abs(math.radians(self.args.turn_deg)) / ang_mag
                print(f"[DRIVE] Turning {self.args.turn_deg:+.1f} deg for {turn_sec:.2f}s (ang_z={ang_z:+.2f} rad/s)...")
                self.drive_timed(0.0, ang_z, turn_sec)
                rospy.sleep(0.3)
                if rospy.is_shutdown():
                    return

            if self.args.drive_forward_sec > 0.0:
                print(
                    f"[DRIVE] Driving forward {self.args.drive_forward_sec:.2f}s at "
                    f"{self.args.linear_speed:.2f} m/s toward basket..."
                )
                self.drive_timed(self.args.linear_speed, 0.0, self.args.drive_forward_sec)
                rospy.sleep(0.3)
                if rospy.is_shutdown():
                    return

            self.stop_wheels()

            print(f"[STAGE 1/4] Rotating base to CENTER (ID 1=500) in High & Forward holding grip={self.grip_pulse}...")
            self.send_pose(J1_CENTER, POSE_CARRY_HIGH, self.grip_pulse, self.dur)
            rospy.sleep(self.dur + 0.35)
            if rospy.is_shutdown():
                return

            preset = STRETCH_PRESETS[self.args.stretch_preset]
            j = preset["joints"]
            print(
                f"[STAGE 2/4] Stretching forward ({self.args.stretch_preset}: {preset['desc']}) -> "
                f"[500, {j[2]}, {j[3]}, {j[4]}, {j[5]}, {self.grip_pulse}]..."
            )
            self.send_pose(J1_CENTER, j, self.grip_pulse, self.dur)
            rospy.sleep(self.dur + 0.35)
            if rospy.is_shutdown():
                return

            print("[STAGE 3/4] Opening gripper (ID 10=200) to release garment into basket...")
            self.send_gripper(GRIPPER_MIN)
            rospy.sleep(self.grip_dur + 0.35)
            if rospy.is_shutdown():
                return

            print("[STAGE 4/4] Returning arm to NORMAL COMPACT CENTER ([500, 700, 15, 290, 500, 200])...")
            self.send_pose(J1_CENTER, POSE_COMPACT_NORMAL, GRIPPER_MIN, self.dur)
            rospy.sleep(self.dur + 0.3)
            print("Return and basket drop complete.")
        finally:
            self.stop_wheels()


def parse_args():
    p = argparse.ArgumentParser(
        description="Team 2 Return-and-Drop Basket simulator (optional drive -> center -> stretch forward -> open -> compact)"
    )
    p.add_argument("--drive-forward-sec", type=float, default=0.0, help="Seconds to drive forward toward basket (default: 0.0)")
    p.add_argument("--turn-deg", type=float, default=0.0, help="Degrees to turn before driving forward (+left/-right, default: 0.0)")
    p.add_argument("--linear-speed", type=float, default=0.18, help="Forward drive speed m/s (default: 0.18)")
    p.add_argument("--angular-speed", type=float, default=0.45, help="Turn angular speed rad/s (default: 0.45)")
    p.add_argument(
        "--stretch-preset",
        choices=["basket", "full-horiz", "high-basket", "low"],
        default="basket",
        help="Max-forward drop pose preset (default: basket)",
    )
    p.add_argument("--grip-pulse", type=int, default=700, help="Closed gripper pulse to preserve before drop [200..700] (default: 700)")
    p.add_argument("--duration", type=int, default=2, help="Arm move duration in integer seconds >= 1 (default: 2)")
    return p.parse_args()


def main():
    args = parse_args()
    rospy.init_node("team2_return_and_drop_basket", anonymous=True)
    runner = ReturnAndDropBasket(args)

    def sigint_handler(_sig, _frame):
        runner.stop_wheels()
        rospy.signal_shutdown("SIGINT")

    signal.signal(signal.SIGINT, sigint_handler)
    runner.run()


if __name__ == "__main__":
    main()
