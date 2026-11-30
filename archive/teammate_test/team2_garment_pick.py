#!/usr/bin/env python3
# encoding: utf-8
"""
Team 2: find a garment with the Orbbec camera, drive toward it until the wrist camera sees it,
then hand its pixel to the factory automatic_pick grab (PID approach to the stop pixel + arm sequence).

Assumption: only garments lie on the floor. A garment = a floor-level blob whose colour differs a lot from the floor.

Run on the JetAuto. Do NOT run the factory automatic_pick node at the same time.
  python3 team2_garment_pick.py --no-drive   # arm goes to the factory observe pose; wheels never move, no grab
  python3 team2_garment_pick.py              # full run
Live view: http://<robot-ip>:8080/stream_viewer?topic=/team2_garment_pick/image_result
Stop: Ctrl+C. Any motion command from another node (WASD, joystick) also stops it.
"""
import argparse
import math
import signal
import sys
import time

import cv2
import numpy as np

# ---------------- tuning knobs ----------------
# Lab values are OpenCV 8-bit (L 0-255). Measured on this floor: black cloth is ~85 darker than the floor, white cloth
# ~120 lighter; floor glare is 35-90 lighter but fades out gradually, while cloth has a crisp outline.
DARK_DL, DARK_MAX_L = -45, 70   # dark cloth: much darker than the floor AND truly dark (a shadow on wood is not)
LIGHT_DL = 45                   # light cloth: much lighter than the floor ...
EDGE_MIN = 60                   # ... and a sharp outline (mean Sobel of L on the rim): cloth measured 86-269, glare <= 48
COLOR_DC = 22                   # chroma distance from the floor: a coloured garment (counts as dark/coloured)
ORB_K = (543.42, 543.42, 315.35, 240.66)        # /depth_cam/rgb/camera_info  fx fy cx cy
ORB_DEPTH_K = (577.24, 577.24, 315.21, 236.74)  # /depth_cam/depth/camera_info
ORB_HEIGHT = 0.437      # tf base_footprint -> depth_cam_color_optical_frame z (camera is level)
ORB_X = -0.131          # same tf, x: camera sits behind the robot centre
ORB_SEARCH_TOP = 300    # Orbbec rows above this are walls and furniture (horizon is row 241, ~3.6 m)
ORB_FLOOR_ROWS = (380, 445)              # floor colour sample, ~1.1-1.7 m ahead
ORB_ROBOT_BOX = (290, 445, 410, 480)     # x0 y0 x1 y1: the robot's own body at the bottom of the Orbbec view
MAX_GARMENT_HEIGHT = 0.12                # m; blobs whose depth says taller than this are furniture or legs
NEAR_MM, NEAR_PIXELS = 350, 400          # this many depth pixels closer than NEAR_MM = something in the way: pause
TURN_FIRST = math.radians(9)             # turn in place until the garment is within this bearing, then drive
DRIVE_SPEED, BLIND_SPEED, BLIND_S = 0.10, 0.08, 8.0   # m/s; after the garment slides under the Orbbec view
WRIST_HITS = 3                           # consecutive wrist detections before handing over to the factory grab
SEARCH_TIMEOUT_S, GRAB_TIMEOUT_S = 90, 60

FACTORY_DIR = "/home/jetauto/jetauto_ws/src/jetauto_example/scripts/navigation_transport"
OBSERVE = ((1, 500), (2, 700), (3, 15), (4, 215), (5, 500), (10, 200))   # factory observe pose
ORB_RGB, ORB_DEPTH, WRIST = "/depth_cam/rgb/image_raw", "/depth_cam/depth/image_raw", "/usb_cam/image_raw"


# ---------------- vision (no ROS) ----------------
def _candidates(bgr, floor_px, keep):
    """Blobs that are not floor, inside `keep`: [(mask, (x, y, w, h, area), (cx, cy), color, edge)].
    Dark and light pixels are grouped separately so floor glare can never merge into a dark garment."""
    lab = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    d = lab - np.median(lab[floor_px], axis=0)
    light = d[..., 0] > LIGHT_DL  # white on a brown floor also differs in chroma, so lightness decides first
    dark = ~light & (((d[..., 0] < DARK_DL) & (lab[..., 0] < DARK_MAX_L)) | (np.hypot(d[..., 1], d[..., 2]) > COLOR_DC))
    grad = np.hypot(cv2.Sobel(lab[..., 0], cv2.CV_32F, 1, 0), cv2.Sobel(lab[..., 0], cv2.CV_32F, 0, 1))
    out = []
    for color, mask in (("dark", dark), ("light", light)):
        fg = np.uint8(mask & keep) * 255
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
        n, labels, stats, cents = cv2.connectedComponentsWithStats(fg, connectivity=8)
        for i in range(1, n):
            if stats[i, cv2.CC_STAT_AREA] < 0.002 * fg.size:
                continue  # below every caller's minimum; skip the rim work
            m = labels == i
            rim = cv2.morphologyEx(np.uint8(m), cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8)) > 0
            edge = float(grad[rim].mean())
            if color == "light" and edge < EDGE_MIN:
                continue  # soft outline: floor glare
            out.append((m, tuple(int(v) for v in stats[i]), tuple(float(v) for v in cents[i]), color, edge))
    return lab, out


def _describe(lab, cand):
    m, (x, y, w, h, area), (cx, cy), color, edge = cand
    core = cv2.erode(np.uint8(m), np.ones((7, 7), np.uint8)) > 0  # skip the blended edge pixels
    L = float(np.median(lab[..., 0][core if core.any() else m]))
    return {"cx": cx, "cy": cy, "area": area, "box": (x, y, w, h), "L": L, "color": color, "edge": edge}


def _depth_maps(w=640, h=480):
    """Where each Orbbec RGB pixel lands in the depth image (same optical centre, ~1 cm baseline ignored)."""
    fx, fy, cx, cy = ORB_K
    dfx, dfy, dcx, dcy = ORB_DEPTH_K
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    return (u - cx) * dfx / fx + dcx, (v - cy) * dfy / fy + dcy


_MAPS = _depth_maps()


def find_orbbec(bgr, depth_m=None):
    """Garment on the floor in the Orbbec RGB view, or None. Black cloth has no depth, so depth only vetoes tall things."""
    h, w = bgr.shape[:2]
    floor = np.zeros((h, w), bool)
    floor[ORB_FLOOR_ROWS[0]:ORB_FLOOR_ROWS[1]] = True
    keep = np.zeros((h, w), bool)
    keep[ORB_SEARCH_TOP + 1:] = True
    x0, y0, x1, y1 = ORB_ROBOT_BOX
    keep[y0:y1, x0:x1] = False
    lab, cands = _candidates(bgr, floor, keep)
    heights = None
    if depth_m is not None:
        z = cv2.remap(depth_m, _MAPS[0], _MAPS[1], cv2.INTER_NEAREST)
        heights = np.where(z > 0.2, ORB_HEIGHT - (np.arange(h)[:, None] - ORB_K[3]) * z / ORB_K[1], np.nan)
    best = None
    for c in cands:
        m, (_, y, _, _, area) = c[0], c[1]
        if area < 0.002 * h * w or y <= ORB_SEARCH_TOP + 1:
            continue  # too small, or it continues up into walls and furniture
        if heights is not None:
            hv = heights[m]
            hv = hv[np.isfinite(hv)]
            if hv.size > 0.3 * area and np.percentile(hv, 90) > MAX_GARMENT_HEIGHT:
                continue  # stands up off the floor
        if best is None or area > best[1][4]:
            best = c
    if best is None:
        return None
    g = _describe(lab, best)
    g["bearing"] = math.atan2(ORB_K[2] - g["cx"], ORB_K[0])  # rad, + = left
    g["ahead_m"] = ORB_X + ORB_K[1] * ORB_HEIGHT / (g["cy"] - ORB_K[3]) if g["cy"] > ORB_K[3] + 5 else None
    return g


def find_wrist(bgr):
    """Garment in the wrist-camera view, or None. Floor colour comes from the bottom and lower-side edges."""
    h, w = bgr.shape[:2]
    ring = np.zeros((h, w), bool)
    ring[int(0.9 * h):] = True
    ring[int(0.4 * h):, :int(0.08 * w)] = True
    ring[int(0.4 * h):, int(0.92 * w):] = True
    # ponytail: fails if a garment covers most of that ring; learn the floor once at start if that happens
    lab, cands = _candidates(bgr, ring, np.ones((h, w), bool))
    best = None
    for c in cands:
        x, y, bw, _, area = c[1]
        if area < 0.01 * h * w or (y == 0 and (x == 0 or x + bw == w)):
            continue  # too small, or a top-corner blob (table legs, walls)
        if best is None or area > best[1][4]:
            best = c
    return None if best is None else _describe(lab, best)


def draw(bgr, g, label):
    out = bgr.copy()
    if g:
        x, y, w, h = g["box"]
        cv2.rectangle(out, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.circle(out, (int(g["cx"]), int(g["cy"])), 6, (0, 0, 255), -1)
        label += f" {g['color']} L={g['L']:.0f} e={g['edge']:.0f}"
    cv2.rectangle(out, (0, 0), (out.shape[1], 30), (0, 0, 0), -1)
    cv2.putText(out, label, (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return out


def self_check():
    floor = np.full((480, 640, 3), (60, 85, 125), np.uint8)  # brown floor
    assert find_orbbec(floor) is None and find_wrist(floor) is None
    for color, want in (((235, 235, 235), "light"), ((15, 15, 15), "dark")):
        img = floor.copy()
        cv2.rectangle(img, (100, 340), (220, 400), color, -1)
        g = find_orbbec(img)
        assert g and g["color"] == want and g["bearing"] > 0, g  # left of centre = positive bearing
        img = floor.copy()
        cv2.rectangle(img, (250, 250), (420, 380), color, -1)
        g = find_wrist(img)
        assert g and g["color"] == want and abs(g["cx"] - 335) < 3, g
    glare = cv2.GaussianBlur(cv2.ellipse(floor.copy(), (320, 300), (60, 150), 0, 0, 360, (200, 200, 220), -1), (0, 0), 25)
    assert find_wrist(glare) is None  # bright but soft-edged
    wall = floor.copy()
    cv2.rectangle(wall, (500, 0), (640, 420), (220, 220, 220), -1)  # light cabinet reaching above the horizon
    assert find_orbbec(wall) is None
    tall = floor.copy()
    cv2.rectangle(tall, (300, 330), (420, 390), (230, 230, 230), -1)
    depth = np.zeros((480, 640), np.float32)
    depth[300:420, 280:450] = 1.6  # a vertical face 1.6 m away: rows above the horizon line reach 0.2 m height
    assert find_orbbec(tall, depth) is None
    print("self-check ok")


# ---------------- ROS node ----------------
def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--no-drive", action="store_true", help="detect and show only: wheels never move, no grab")
    p.add_argument("--grip", type=int, default=700, help="gripper close pulse; factory uses 560 for blocks (default 700)")
    p.add_argument("--stop-pixel", help="x,y override for the factory pick stop pixel (default: factory yaml)")
    args = p.parse_args()

    import rospy
    from geometry_msgs.msg import Twist
    from hiwonder_servo_msgs.msg import MultiRawIdPosDur
    from sensor_msgs.msg import Image
    from hiwonder_servo_controllers import bus_servo_control
    sys.path.insert(0, FACTORY_DIR)
    import automatic_pick as ap  # factory: pick_handle (PID to the stop pixel) + action_thread (arm sequence)

    def _raise(*_):
        raise KeyboardInterrupt
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, _raise)
    rospy.init_node("team2_garment_pick", disable_signals=True)

    latest, state = {}, {"foreign": None, "near": 0}

    def store(topic):
        def cb(m):
            latest[topic] = m
        rospy.Subscriber(topic, Image, cb, queue_size=1, buff_size=2 ** 24)

    for t in (ORB_RGB, ORB_DEPTH, WRIST):
        store(t)

    def watch(m):  # a motion command from any other node means a human took over
        who = m._connection_header.get("callerid", "")
        if who != rospy.get_name():
            state["foreign"] = who

    rospy.Subscriber("/jetauto_controller/cmd_vel", Twist, watch, queue_size=5)
    rospy.Subscriber("/servo_controllers/port_id_1/multi_id_pos_dur", MultiRawIdPosDur, watch, queue_size=5)
    cmd_pub = rospy.Publisher("/jetauto_controller/cmd_vel", Twist, queue_size=1)
    joints_pub = rospy.Publisher("/servo_controllers/port_id_1/multi_id_pos_dur", MultiRawIdPosDur, queue_size=1)
    debug_pub = rospy.Publisher("~image_result", Image, queue_size=1)

    class SafeCmd:
        """cmd_vel that never moves in --no-drive and sends zero while something is too close."""
        def publish(self, t):
            if args.no_drive:
                return
            cmd_pub.publish(t if state["near"] <= NEAR_PIXELS else Twist())

    safe_cmd = SafeCmd()

    def drive(vx=0.0, wz=0.0):
        t = Twist()
        t.linear.x, t.angular.z = float(vx), float(wz)
        safe_cmd.publish(t)

    class GripShim:
        """The factory sequence closes the gripper to 560 (blocks); cloth needs a firmer pinch."""
        @staticmethod
        def set_servos(pub, dur, pos):
            bus_servo_control.set_servos(pub, dur, tuple((i, args.grip if i == 10 and v == 560 else v) for i, v in pos))

    ap.broadcast = False          # only defined inside the factory __main__
    ap.mecnum_pub = safe_cmd
    ap.joints_pub = joints_pub
    ap.bus_servo_control = GripShim
    ap.colorDetect = lambda img: (state["wrist"]["cx"], state["wrist"]["cy"], 90) if state.get("wrist") else (-1, -1, -1)
    stop_px = [int(v) for v in args.stop_pixel.split(",")] if args.stop_pixel else \
        ap.common.get_yaml_data(ap.config_path)["pick_stop_pixel_coordinate"]
    rospy.set_param("/automatic_pick/pick_stop_pixel_coordinate", stop_px)  # read by ap.start_pick_callback

    def bgr(m):
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a.copy()

    end = time.time() + 15
    while len(latest) < 3 and time.time() < end:
        time.sleep(0.1)
    if len(latest) < 3:
        sys.exit(f"missing camera topics: {sorted({ORB_RGB, ORB_DEPTH, WRIST} - set(latest))}")
    time.sleep(0.5)
    print(f"stop pixel {stop_px}, grip {args.grip}, {'NO-DRIVE' if args.no_drive else 'FULL RUN'}; arm -> factory observe pose", flush=True)
    bus_servo_control.set_servos(joints_pub, 2, OBSERVE)
    time.sleep(2.5)
    if not args.no_drive:
        import threading
        threading.Thread(target=ap.action_thread, daemon=True).start()

    phase, t0, last_log = "search", time.time(), 0.0
    last_orb, wrist_hits, grabbing = None, 0, False
    try:
        while True:
            loop_t = time.time()
            if state["foreign"]:
                raise RuntimeError(f"human takeover from {state['foreign']}")
            orb, wrist = bgr(latest[ORB_RGB]), bgr(latest[WRIST])
            dm = latest[ORB_DEPTH]
            depth = np.frombuffer(dm.data, np.uint16).reshape(dm.height, dm.width).astype(np.float32) / 1000
            near = depth[60:400]  # lower rows show the robot itself
            state["near"] = int(((near > 0) & (near < NEAR_MM / 1000)).sum())
            g_w = find_wrist(wrist)
            state["wrist"] = g_w
            wrist_hits = wrist_hits + 1 if g_w else 0
            g_o, note = None, ""

            if phase == "search":
                if wrist_hits >= WRIST_HITS:
                    drive()
                    phase, t0 = "grab", time.time()
                    print(f"wrist camera sees a {g_w['color']} garment at ({g_w['cx']:.0f},{g_w['cy']:.0f}) -> factory grab", flush=True)
                    if not args.no_drive:
                        ap.start_pick_callback(None)
                else:
                    g_o = find_orbbec(orb, depth)
                    if g_o:
                        b = g_o["bearing"]
                        last_orb = (g_o, time.time())
                        if abs(b) > TURN_FIRST:
                            drive(0.0, math.copysign(max(0.16, min(0.4, 1.5 * abs(b))), b))
                            note = f"turn {math.degrees(b):+.0f} deg"
                        else:
                            drive(DRIVE_SPEED, 1.5 * b)
                            note = f"drive, bearing {math.degrees(b):+.0f} deg" + (f", ~{g_o['ahead_m']:.2f} m" if g_o["ahead_m"] else "")
                    elif last_orb and sum(last_orb[0]["box"][1::2]) >= ORB_ROBOT_BOX[1] - 5 and time.time() - last_orb[1] < BLIND_S:
                        drive(BLIND_SPEED, 0.0)  # it slid under the Orbbec view; keep going until the wrist camera sees it
                        note = "garment below Orbbec view, creeping forward"
                    else:
                        drive()
                        note = "no garment in view, waiting"
                    if time.time() - t0 > SEARCH_TIMEOUT_S and not args.no_drive:
                        raise RuntimeError("no garment reached within the search timeout")
            else:  # grab: the factory code drives to the stop pixel and runs the arm sequence
                if args.no_drive:  # just show how far the garment is from the stop pixel; never times out
                    note = f"pixel error to stop pixel: {g_w['cx'] - stop_px[0]:+.0f},{g_w['cy'] - stop_px[1]:+.0f}" if g_w else "wrist lost garment"
                    if not g_w:
                        phase = "search"
                else:
                    ap.pick_handle(wrist)
                    grabbing = grabbing or ap.pick
                    if grabbing and not ap.start_pick:
                        print(f"grab finished ({g_w['color'] if g_w else 'unknown'} garment)", flush=True)
                        break
                    note = "factory grab running" if grabbing else f"factory approach to stop pixel {stop_px}"
                if time.time() - t0 > GRAB_TIMEOUT_S and not args.no_drive:
                    raise RuntimeError("grab did not finish within the timeout")
            if state["near"] > NEAR_PIXELS:
                note += " | PAUSED: obstacle"

            vis = np.hstack((draw(orb, g_o, f"Orbbec [{phase}]"), draw(wrist, g_w, "wrist")))
            cv2.circle(vis, (640 + stop_px[0], stop_px[1]), 8, (255, 0, 255), 2)
            cv2.putText(vis, note, (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            vis = cv2.resize(vis, (640, 240), interpolation=cv2.INTER_AREA)
            debug_pub.publish(Image(height=240, width=640, encoding="bgr8", step=640 * 3, data=vis.tobytes()))
            if time.time() - last_log > 1.0:
                print(f"[{phase}] {note}", flush=True)
                last_log = time.time()
            time.sleep(max(0.0, 0.1 - (time.time() - loop_t)))
    except (RuntimeError, KeyboardInterrupt) as e:
        print(f"STOPPED: {e!r}", flush=True)
    finally:
        if not args.no_drive:
            for _ in range(5):
                cmd_pub.publish(Twist())
                time.sleep(0.03)
        print("wheels zero", flush=True)


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--self-check":
        self_check()
    else:
        main()
