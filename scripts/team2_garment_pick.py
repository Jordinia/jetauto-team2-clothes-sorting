#!/usr/bin/env python3
# encoding: utf-8
"""
Team 2 Autonomous Garment Approach, Grab, and Lift Controller for Hiwonder JetAuto Pro.

Self-contained ROS 1 (Python 3) node that replaces the monkey-patched factory
`automatic_pick.py` handoff with:
  1. Calibrated floor-skimming pickup poses (z=3.0 cm default) and integer-second
     servo durations (>= 1 s) so `hiwonder_servo_io.py` never truncates to 0 ms.
  2. Startup-frozen wrist floor LAB calibration so close garments filling the
     bottom/side border still segment reliably.
  3. Top-border wrist rejection (y <= 5 px or cy < 70 px) to prevent premature
     handoff on distant objects.
  4. Stiction-aware wrist visual approach (min 0.06 m/s linear, 0.18 rad/s turn)
     with configurable settle box (--tol-x 28, --tol-y 24) and lost-target
     search recovery.
  5. Obstacle pause using Orbbec depth >= 680 mm (outside Astra's 600 mm blind
     zone) plus optional /scan front-sector laser guard when LiDAR is active.

Live view: http://<robot-ip>:8080/stream_viewer?topic=/team2_garment_pick/image_result
Stop: Ctrl+C or any wheel/arm command from another ROS node (human takeover).
"""

import argparse
import math
import signal
import sys
import time

import cv2
import numpy as np

# ---------------- hardware limits & calibrated arm poses ----------------
GRIPPER_MIN = 200
GRIPPER_MAX = 700
SERVO_MIN = 0
SERVO_MAX = 1000

J1_CENTER = 500
J1_RIGHT = 150  # Dark garment carry (arm right up)
J1_LEFT = 850   # Light garment carry (arm left up)

POSE_OBSERVE = {2: 700, 3: 15, 4: 215, 5: 500}

PICK_POSES = {
    "far": {2: 173, 3: 307, 4: 395, 5: 500},      # x=0.320m, z=0.030m (floor-skimming cloth reach)
    "close": {2: 228, 3: 289, 4: 273, 5: 500},    # x=0.264m, z=0.055m (factory block height)
    "max-far": {2: 133, 3: 322, 4: 482, 5: 500},  # x=0.350m, z=0.025m (max floor reach)
}

DEFAULT_STOP_PIXELS = {
    "far": (333, 310),
    "close": (333, 387),
    "max-far": (333, 270),
}

CARRY_POSES = {
    "high": {2: 375, 3: 435, 4: 575, 5: 500},     # z=0.583m high & forward carry
    "compact": {2: 700, 3: 15, 4: 290, 5: 500},   # Compact folded pose (wider ID4=290)
}

DROP_POSES = {
    "basket": {2: 160, 3: 500, 4: 500, 5: 500},      # x=0.427m (+30.4cm ahead of bumper), z=0.290m
    "low": {2: 130, 3: 450, 4: 480, 5: 500},         # x=0.423m (+30.0cm ahead of bumper), z=0.159m
    "full-horiz": {2: 125, 3: 500, 4: 500, 5: 500},  # x=0.432m (+30.9cm ahead of bumper), z=0.227m
    "high-basket": {2: 210, 3: 490, 4: 500, 5: 500}, # x=0.409m (+28.6cm ahead of bumper), z=0.366m
}

# ---------------- vision & control tuning ----------------
DARK_DL = -48
DARK_MAX_L = 65
LIGHT_DL = 45
EDGE_MIN = 45
DARK_EDGE_MIN = 32
COLOR_DC = 24

ORB_K = (543.42, 543.42, 315.35, 240.66)        # /depth_cam/rgb/camera_info fx, fy, cx, cy
ORB_DEPTH_K = (577.24, 577.24, 315.21, 236.74)  # /depth_cam/depth/camera_info
ORB_HEIGHT = 0.437      # base_footprint -> depth_cam_color_optical_frame height (m)
ORB_X = -0.131          # camera sits behind robot center (m)
ORB_SEARCH_TOP = 320
ORB_FLOOR_ROWS = (380, 445)
ORB_ROBOT_BOX = (290, 445, 410, 480)
MAX_GARMENT_HEIGHT = 0.12
MAX_SEARCH_AHEAD_M = 2.4
WRIST_MIN_Y = 70
GRASP_BRIDGE = 31       # px: closes zipper/seam gaps in the wrist mask so a garment stays one blob
LIFT_FRACTION = 0.3     # grip-and-reverse arm pose: 30% of the way from the pick pose to the carry pose
BACK_OFF_SPEED = 0.08   # m/s reverse after gripping
WRIST_DEV = "/dev/usb_cam"
WRIST_EXPOSURE = 90     # v4l2 exposure_absolute; 2026-12-03 room: floor L~103, white p95 L~232, no clipping. 0 = keep auto
WRIST_EXPOSURE_MIN = 20
WRIST_EXPOSURE_MAX = 400
WRIST_FLOOR_L_TARGET = 110.0
WRIST_FLOOR_L_BAND = (95.0, 125.0)
WRIST_POWER_LINE_HZ = 2  # 60 Hz AC mains (Taiwan classrooms)
_WRIST_EXP_ATEXIT_REGISTERED = False

NEAR_MM = 520           # close depth guard during search
NEAR_PIXELS = 400
SCAN_MIN_M = 0.12
SCAN_MAX_M = 0.24
SCAN_HITS = 5
SCAN_STALE_S = 2.0

TURN_FIRST = math.radians(9)
DRIVE_SPEED = 0.10
BLIND_SPEED = 0.08
BLIND_S = 8.0
WRIST_HITS = 3
SETTLE_HITS = 4
WRIST_NUDGE_S = 0.2   # field knob: left/right fix moves this long, then stops; raise if the base doesn't budge, lower if it still overshoots
WRIST_LOOK_S = 0.45   # field knob: wait after each nudge so the next wrist frame is taken after the base has stopped (must exceed camera+detection lag)
WRIST_LOST_LIMIT = 15
SEARCH_TIMEOUT_S = 90.0
GRAB_TIMEOUT_S = 60.0

ORB_RGB = "/depth_cam/rgb/image_raw"
ORB_DEPTH = "/depth_cam/depth/image_raw"
ORB_CAM_INFO = "/depth_cam/rgb/camera_info"
WRIST = "/usb_cam/image_raw"
SCAN_TOPIC = "/scan"

BASKET_ID_MAP = {"light": 0, "dark": 1}
BASKET_COLOR_MAP = {0: "light", 1: "dark"}
ARUCO_DICT_NAME = "DICT_4X4_50"
ARUCO_DEFAULT_SIZE_M = 0.10
ARUCO_DEPTH_MIN_M = 0.45
BASKET_STOP_DIST_M = 0.75
BASKET_STOP_TOL_M = 0.05
BASKET_STOP_TOL_X_PX = 28
BASKET_FRONT_SCAN_STOP_M = 0.22
BASKET_SETTLE_HITS = 3
BASKET_MAX_YAW_RAD = math.radians(35.0)
_ARUCO_CACHE = {}


def clamp(val, lo, hi):
    return max(lo, min(hi, int(round(val))))


def _depth_maps(w=640, h=480):
    """Map Orbbec RGB pixels into Orbbec depth pixels (small baseline ignored)."""
    fx, fy, cx, cy = ORB_K
    dfx, dfy, dcx, dcy = ORB_DEPTH_K
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    return (u - cx) * dfx / fx + dcx, (v - cy) * dfy / fy + dcy


_MAPS = _depth_maps()


# ---------------- vision (no ROS) ----------------
# Optional YOLO gate: callable bgr -> [(x1, y1, x2, y2, conf), ...] from the one-class garment model.
# When set, colour blobs only count inside garment boxes (baskets, cardboard, shadows are dropped);
# colour, grasp point and depth checks stay as before. None = colour-only detection.
GARMENT_DETECTOR = None
YOLO_CONF = 0.4   # field knob: raise if false boxes appear, lower if garments flicker out
YOLO_PAD = 12     # px: YOLO boxes are tight, keep the whole colour blob inside


def _yolo_keep(bgr, keep):
    if GARMENT_DETECTOR is None:
        return keep
    h, w = keep.shape
    m = np.zeros((h, w), bool)
    for x1, y1, x2, y2, conf in GARMENT_DETECTOR(bgr):
        if conf >= YOLO_CONF:
            m[max(0, int(y1) - YOLO_PAD):int(y2) + YOLO_PAD, max(0, int(x1) - YOLO_PAD):int(x2) + YOLO_PAD] = True
    return keep & m


def _letterbox(bgr, hw):
    """YOLOv5 letterbox to (H, W) (gray 114, centred) -> (1x3xHxW float32 RGB 0..1, scale, pad_x, pad_y)."""
    h, w = bgr.shape[:2]
    r = min(hw[0] / float(h), hw[1] / float(w))
    nw, nh = int(round(w * r)), int(round(h * r))
    dx, dy = (hw[1] - nw) // 2, (hw[0] - nh) // 2
    img = np.full((hw[0], hw[1], 3), 114, np.uint8)
    img[dy:dy + nh, dx:dx + nw] = bgr if (nw, nh) == (w, h) else cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    x = img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
    return np.ascontiguousarray(x), r, dx, dy


def _decode_yolo(pred, r, dx, dy, conf=0.25, iou=0.45):
    """Raw YOLOv5 rows (cx, cy, w, h, obj, cls) in letterbox px -> NMS'd [(x1, y1, x2, y2, score)] in image px."""
    score = pred[:, 4] * pred[:, 5]
    pred, score = pred[score >= conf], score[score >= conf]
    if not len(pred):
        return []
    xywh = np.stack([(pred[:, 0] - pred[:, 2] / 2 - dx) / r, (pred[:, 1] - pred[:, 3] / 2 - dy) / r,
                     pred[:, 2] / r, pred[:, 3] / r], 1)
    keep = np.array(cv2.dnn.NMSBoxes(np.round(xywh).astype(int).tolist(), score.tolist(), conf, iou), int).reshape(-1)
    return [(x, y, x + bw, y + bh, s) for (x, y, bw, bh), s in zip(xywh[keep].tolist(), score[keep].tolist())]


class TrtGarmentDetector(object):
    """TensorRT runner for the garment model; engine from `trtexec --onnx=garment_v2.onnx --saveEngine=garment.engine --fp16`."""

    def __init__(self, engine_path):
        import pycuda.driver as cuda
        import tensorrt as trt
        cuda.init()
        self.cuda = cuda
        self.ctx = cuda.Device(0).make_context()  # own context, pushed per call: safe from any thread
        try:
            self.runtime = trt.Runtime(trt.Logger(trt.Logger.WARNING))
            with open(engine_path, "rb") as f:
                self.engine = self.runtime.deserialize_cuda_engine(f.read())
            assert self.engine is not None and self.engine.num_bindings == 2 and self.engine.binding_is_input(0), engine_path
            self.context = self.engine.create_execution_context()
            self.hw = tuple(int(v) for v in self.engine.get_binding_shape(0)[2:4])  # garment_v2.onnx: 480x640, no padding
            self.host = [cuda.pagelocked_empty(trt.volume(self.engine.get_binding_shape(i)), np.float32) for i in range(2)]
            self.dev = [cuda.mem_alloc(h.nbytes) for h in self.host]
        finally:
            self.ctx.pop()

    def __call__(self, bgr):
        x, r, dx, dy = _letterbox(bgr, self.hw)
        np.copyto(self.host[0], x.ravel())
        self.ctx.push()
        try:
            self.cuda.memcpy_htod(self.dev[0], self.host[0])
            self.context.execute_v2([int(d) for d in self.dev])
            self.cuda.memcpy_dtoh(self.host[1], self.dev[1])
        finally:
            self.ctx.pop()
        return _decode_yolo(self.host[1].reshape(-1, 6), r, dx, dy)


def _candidates(bgr, floor_px_or_lab, keep):
    """Find non-floor blobs inside `keep` using a pixel mask or frozen LAB median."""
    lab = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    ref = np.asarray(floor_px_or_lab, dtype=np.float32)
    if ref.ndim == 1 and ref.shape[0] == 3:
        floor_med = ref
    else:
        floor_med = np.median(lab[floor_px_or_lab], axis=0)
    d = lab - floor_med
    light = d[..., 0] > LIGHT_DL
    dc = np.hypot(d[..., 1], d[..., 2])
    fa, fb = float(floor_med[1]) - 128.0, float(floor_med[2]) - 128.0
    fnorm = math.hypot(fa, fb)
    if fnorm > 4.0:
        proj = (d[..., 1] * fa + d[..., 2] * fb) / fnorm
        perp = np.abs(d[..., 1] * fb - d[..., 2] * fa) / fnorm
        same_wood_hue = (
            (proj > 0.0) & (perp < 16.0) & (lab[..., 0] >= DARK_MAX_L)
            & (np.abs(d[..., 0]) < 45.0) & (lab[..., 1] <= 152.0) & (dc <= 38.0)
        )
        color_fg = (dc > COLOR_DC) & (~same_wood_hue)
    else:
        color_fg = dc > COLOR_DC
    dark = (~light) & (((d[..., 0] < DARK_DL) & (lab[..., 0] < DARK_MAX_L)) | color_fg)
    grad = np.hypot(cv2.Sobel(lab[..., 0], cv2.CV_32F, 1, 0), cv2.Sobel(lab[..., 0], cv2.CV_32F, 0, 1))
    out = []
    for color, mask in (("dark", dark), ("light", light)):
        fg = np.uint8(mask & keep) * 255
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
        n, labels, stats, cents = cv2.connectedComponentsWithStats(fg, connectivity=8)
        for i in range(1, n):
            if stats[i, cv2.CC_STAT_AREA] < 0.002 * fg.size:
                continue
            m = labels == i
            rim = cv2.morphologyEx(np.uint8(m), cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8)) > 0
            edge = float(grad[rim].mean()) if rim.any() else 0.0
            min_edge = EDGE_MIN if color == "light" else DARK_EDGE_MIN
            if edge < min_edge:
                continue
            out.append((m, tuple(int(v) for v in stats[i]), tuple(float(v) for v in cents[i]), color, edge))
    return lab, out


def _describe(lab, cand):
    m, (x, y, w, h, area), (cx, cy), color, edge = cand
    core = cv2.erode(np.uint8(m), np.ones((7, 7), np.uint8)) > 0
    l_med = float(np.median(lab[..., 0][core if core.any() else m]))
    return {"cx": cx, "cy": cy, "area": area, "box": (x, y, w, h), "L": l_med, "color": color, "edge": edge}


def parse_wrist_exposure(val):
    """Parse `--wrist-exposure`: `'auto'` (autotune once & lock) or non-negative integer."""
    s = str(val).strip().lower()
    if s == "auto":
        return "auto"
    n = int(val)
    if n < 0:
        raise ValueError("wrist exposure must be >= 0 or 'auto'")
    return n


def compute_next_wrist_exposure(
    cur_exp,
    floor_l,
    target_l=WRIST_FLOOR_L_TARGET,
    band=WRIST_FLOOR_L_BAND,
    lo_exp=WRIST_EXPOSURE_MIN,
    hi_exp=WRIST_EXPOSURE_MAX,
):
    """Compute next manual `exposure_absolute` toward empty-floor L* target; return `(next_exp, settled)`."""
    cur = int(cur_exp)
    if float(band[0]) <= float(floor_l) <= float(band[1]):
        return cur, True
    ratio = float(target_l) / max(float(floor_l), 12.0)
    scale = max(0.40, min(2.5, ratio ** 1.15))
    nxt = clamp(cur * scale, lo_exp, hi_exp)
    return nxt, abs(nxt - cur) <= 3


def lock_wrist_exposure(value=WRIST_EXPOSURE, settle_s=0.45):
    """Fix wrist exposure so the frozen floor LAB stays valid; auto is restored at exit.

    With auto exposure a white garment filling the view darkens the floor (L 148 -> 85 measured), so
    shaded cloth stops looking 'light' and floor shadows start looking like 'dark' garments.
    White balance stays auto: this camera's manual WB turns the whole image green.
    """
    global _WRIST_EXP_ATEXIT_REGISTERED
    if value is None or int(value) == 0:
        return 0
    import atexit
    import subprocess
    exp = int(value)
    ctl = ["v4l2-ctl", "-d", WRIST_DEV, "-c"]
    subprocess.call(ctl + ["power_line_frequency=%d,exposure_auto=1" % WRIST_POWER_LINE_HZ])
    subprocess.call(ctl + ["exposure_absolute=%d" % exp])
    if not _WRIST_EXP_ATEXIT_REGISTERED:
        atexit.register(subprocess.call, ctl + ["exposure_auto=3"])
        _WRIST_EXP_ATEXIT_REGISTERED = True
    time.sleep(max(0.0, float(settle_s)))
    return exp


def autotune_wrist_exposure(
    get_bgr,
    initial=WRIST_EXPOSURE,
    max_steps=4,
    settle_s=0.35,
    first_settle_s=0.55,
    set_exposure_fn=None,
    cal_mask=None,
    target_l=WRIST_FLOOR_L_TARGET,
    band=WRIST_FLOOR_L_BAND,
):
    """Tune manual wrist `exposure_absolute` toward target floor L* band, then keep locked."""
    cur = clamp(initial, WRIST_EXPOSURE_MIN, WRIST_EXPOSURE_MAX)
    mask = cal_mask
    floor_l = None
    for step in range(1, int(max_steps) + 1):
        if set_exposure_fn is not None:
            set_exposure_fn(cur)
        else:
            lock_wrist_exposure(cur, settle_s=(first_settle_s if step == 1 else settle_s))
        bgr = get_bgr()
        if bgr is None and step == 1:
            t_wait = time.monotonic() + 1.2
            while bgr is None and time.monotonic() < t_wait:
                time.sleep(0.08)
                bgr = get_bgr()
        if bgr is None:
            print("[EXPOSURE] WARNING: no wrist frame for autotune; keeping exposure_absolute=%d" % cur, flush=True)
            return cur
        if mask is None or mask.shape[:2] != bgr.shape[:2]:
            mask = wrist_calibration_mask(bgr.shape[0], bgr.shape[1])
        floor_l = float(compute_floor_lab(bgr, mask)[0])
        nxt, done = compute_next_wrist_exposure(cur, floor_l, target_l=target_l, band=band)
        if done or step >= int(max_steps):
            print(
                "[EXPOSURE] Locked wrist exposure_absolute=%d (floor L*=%.1f, steps=%d)" % (cur, floor_l, step),
                flush=True,
            )
            return cur
        cur = nxt
    return cur


def classify_garment_light_dark(cloth_l, cloth_chroma, floor_l):
    """Classify settled garment as `light` or `dark` using relative floor reflectance ratio + L*."""
    cl = float(cloth_l)
    cc = float(cloth_chroma)
    fl = float(floor_l)
    ratio = cl / max(fl, 25.0)
    dl = cl - fl
    if cl <= 72.0 or ratio <= 0.62:
        return "dark"
    if cl >= 165.0 or dl >= 28.0 or (ratio >= 0.80 and cl >= 88.0):
        return "light"
    if cl >= 120.0 and cc <= 32.0:
        return "light"
    return "dark"


def verify_garment_color_pre_pick(bgr, g_w, current_exp=WRIST_EXPOSURE, get_bgr=None, set_exposure_fn=None):
    """Re-check garment light/dark against local floor border (nudging exposure in dim/glare spots)."""
    if bgr is None or g_w is None:
        return None if g_w is None else g_w.get("color")
    h, w = bgr.shape[:2]
    bx, by, bw, bh = [int(v) for v in g_w["box"]]
    local_floor_mask = np.zeros((h, w), bool)
    local_floor_mask[int(0.15 * h):] = True
    pad = 20
    local_floor_mask[max(0, by - pad):min(h, by + bh + pad), max(0, bx - pad):min(w, bx + bw + pad)] = False
    if local_floor_mask.sum() < 0.05 * h * w:
        return g_w.get("color")

    local_floor_lab = compute_floor_lab(bgr, local_floor_mask)
    base_exp = int(current_exp) if current_exp else 0
    used_exp = base_exp
    if get_bgr is not None and base_exp > 0 and (local_floor_lab[0] < 115.0 or local_floor_lab[0] > 165.0):
        used_exp = autotune_wrist_exposure(
            get_bgr, initial=base_exp, max_steps=2, settle_s=0.30, first_settle_s=0.35,
            set_exposure_fn=set_exposure_fn, cal_mask=local_floor_mask,
            target_l=140.0, band=(120.0, 160.0),
        )
        bgr2 = get_bgr()
        if bgr2 is not None and bgr2.shape[:2] == (h, w):
            bgr = bgr2
            local_floor_lab = compute_floor_lab(bgr, local_floor_mask)

    lab = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    x0, y0 = max(0, bx), max(0, by)
    x1, y1 = min(w, bx + bw), min(h, by + bh)
    crop = lab[y0:y1, x0:x1]
    d_crop = crop - local_floor_lab
    fg = (np.abs(d_crop[..., 0]) > 20.0) | (np.hypot(d_crop[..., 1], d_crop[..., 2]) > 18.0)
    if fg.sum() >= 16:
        px_lab = crop[fg]
        # Exclude underside cast-shadow sliver (L<35) when brighter cloth makes up >=35% of fg
        bright_cloth = px_lab[px_lab[:, 0] >= 65.0]
        if bright_cloth.shape[0] >= 0.35 * px_lab.shape[0]:
            no_shadow = px_lab[px_lab[:, 0] >= 35.0]
            if no_shadow.shape[0] >= 16:
                px_lab = no_shadow
    else:
        rx, ry = max(4, bw // 5), max(4, bh // 5)
        cx_i, cy_i = int(round(g_w["cx"])), int(round(g_w["cy"]))
        sub = lab[max(0, cy_i - ry):min(h, cy_i + ry + 1), max(0, cx_i - rx):min(w, cx_i + rx + 1)]
        px_lab = sub.reshape(-1, 3) if sub.size else crop.reshape(-1, 3)
    if px_lab.size == 0:
        verified = g_w.get("color")
    else:
        med = np.median(px_lab, axis=0)
        cloth_l = float(med[0])
        cloth_chroma = math.hypot(float(med[1]) - 128.0, float(med[2]) - 128.0)
        verified = classify_garment_light_dark(cloth_l, cloth_chroma, float(local_floor_lab[0]))
        print(
            "[PICK:color-check] init=%s -> verified=%s (cloth_L=%.0f, floor_L=%.0f, C=%.0f, exp=%d->%d)"
            % (g_w.get("color"), verified, cloth_l, float(local_floor_lab[0]), cloth_chroma, base_exp, used_exp),
            flush=True,
        )

    if used_exp != base_exp and base_exp > 0:
        if set_exposure_fn is not None:
            set_exposure_fn(base_exp)
        else:
            lock_wrist_exposure(base_exp, settle_s=0.25)
    return verified


def compute_floor_lab(bgr, mask):
    """Compute median CIE LAB color of `mask` in `bgr`."""
    lab = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    return np.median(lab[mask], axis=0).astype(np.float32)


def wrist_calibration_mask(h, w):
    """Lower-center + lower-border region used to learn an empty-floor LAB baseline."""
    mask = np.zeros((h, w), bool)
    mask[int(0.55 * h):, int(0.08 * w):int(0.92 * w)] = True
    mask[int(0.90 * h):] = True
    return mask


def orbbec_calibration_mask(h, w):
    """Lower-floor rows excluding the robot gripper box for startup Orbbec floor LAB calibration."""
    mask = np.zeros((h, w), bool)
    mask[ORB_FLOOR_ROWS[0]:ORB_FLOOR_ROWS[1]] = True
    x0, y0, x1, y1 = ORB_ROBOT_BOX
    mask[y0:y1, x0:x1] = False
    return mask


def _orbbec_reject_reason(c, h, w, z, heights, edge_margin):
    """Return rejection reason string for an Orbbec candidate, or None if valid."""
    m, (x, y, bw, bh, area), (_, cy), _, _ = c
    if area < 0.002 * h * w or y <= ORB_SEARCH_TOP + 1:
        return "small"
    if edge_margin > 0 and (x <= edge_margin or (x + bw) >= (w - edge_margin)):
        return "edge"

    z_exp = ORB_K[1] * ORB_HEIGHT / max(1.0, cy - ORB_K[3]) if cy > ORB_K[3] + 5 else None
    if z_exp is not None and (ORB_X + z_exp) > MAX_SEARCH_AHEAD_M:
        return "far"
    if heights is None or z is None:
        return None

    hv = heights[m]
    hv = hv[np.isfinite(hv)]
    zv = z[m]
    zv = zv[zv > 0.2]
    cov = hv.size / float(area)
    if z_exp is not None and z_exp >= 0.78 and cov < 0.20:
        return "no-depth"
    if cov < 0.20:
        return None

    h90 = float(np.percentile(hv, 90))
    h10 = float(np.percentile(hv, 10))
    z_med = float(np.median(zv))
    if h90 > MAX_GARMENT_HEIGHT:
        return "tall"
    if h10 < -0.10:
        return "below"
    if z_exp is not None and abs(z_med - z_exp) > max(0.35, 0.25 * z_exp):
        return "z-err"

    ya0, ya1 = max(0, y - 36), max(0, y - 6)
    if ya1 > ya0:
        above_area = max(1, (ya1 - ya0) * bw)
        z_ab = z[ya0:ya1, x : x + bw]
        h_ab = heights[ya0:ya1, x : x + bw]
        valid_ab = (z_ab > 0.2) & np.isfinite(h_ab)
        if valid_ab.sum() >= 0.20 * above_area:
            z_ab_med = float(np.median(z_ab[valid_ab]))
            h_ab_90 = float(np.percentile(h_ab[valid_ab], 90))
            if abs(z_ab_med - z_med) <= 0.16 and h_ab_90 > 0.15:
                return "attached"
    return None


def find_orbbec(bgr, depth_m=None, floor_lab=None, edge_margin=0, return_debug=False):
    """Detect floor garment in Orbbec RGB view, rejecting tall, attached, or no-depth false blobs."""
    h, w = bgr.shape[:2]
    z = None
    heights = None
    if depth_m is not None:
        z = cv2.remap(depth_m, _MAPS[0], _MAPS[1], cv2.INTER_NEAREST)
        heights = np.where(z > 0.2, ORB_HEIGHT - (np.arange(h)[:, None] - ORB_K[3]) * z / ORB_K[1], np.nan)

    floor_rows = orbbec_calibration_mask(h, w)
    if heights is not None:
        dyn_floor = floor_rows & np.isfinite(heights) & (np.abs(heights) <= 0.08)
        if dyn_floor.sum() >= 0.10 * floor_rows.sum():
            floor_ref = dyn_floor
        else:
            floor_ref = floor_lab if floor_lab is not None else floor_rows
    else:
        floor_ref = floor_lab if floor_lab is not None else floor_rows

    keep = np.zeros((h, w), bool)
    keep[ORB_SEARCH_TOP + 1:] = True
    x0, y0, x1, y1 = ORB_ROBOT_BOX
    keep[y0:y1, x0:x1] = False

    lab, cands = _candidates(bgr, floor_ref, _yolo_keep(bgr, keep))
    best = None
    rejected = []
    for c in cands:
        reason = _orbbec_reject_reason(c, h, w, z, heights, edge_margin)
        if reason is not None:
            if return_debug and reason != "small":
                rejected.append((c[1][:4], reason))
            continue
        if best is None or c[1][4] > best[1][4]:
            best = c

    if best is None:
        return (None, rejected) if return_debug else None

    g = _describe(lab, best)
    g["bearing"] = math.atan2(ORB_K[2] - g["cx"], ORB_K[0])
    g["ahead_m"] = ORB_X + ORB_K[1] * ORB_HEIGHT / (g["cy"] - ORB_K[3]) if g["cy"] > ORB_K[3] + 5 else None
    if z is not None:
        zv = z[best[0]]
        zv = zv[zv > 0.2]
        if zv.size:
            g["z_med"] = float(np.median(zv))
    if g["ahead_m"] is not None and g["ahead_m"] > MAX_SEARCH_AHEAD_M:
        if return_debug:
            rejected.append((g["box"], "far"))
        return (None, rejected) if return_debug else None
    return (g, rejected) if return_debug else g


def _select_top_garment_color(groups, h, w, lab=None):
    """Return `(color, group)` picking the top overlapping garment when light and dark are stacked."""
    if len(groups) == 1:
        return next(iter(groups.items()))
    masks = {}
    for col, grp in groups.items():
        masks[col] = np.uint8(np.logical_or.reduce([c[0] for c in grp]))
    cols = list(masks.keys())
    k_touch = np.ones((9, 9), np.uint8)
    k_rim = np.ones((3, 3), np.uint8)
    touching = False
    for i in range(len(cols)):
        d_i = cv2.dilate(masks[cols[i]], k_touch) > 0
        for j in range(i + 1, len(cols)):
            if (d_i & (masks[cols[j]] > 0)).any():
                touching = True
                break
        if touching:
            break
    if not touching:
        return max(groups.items(), key=lambda kv: sum(c[1][4] for c in kv[1]))
    if "light" in masks and "dark" in masks:
        m_dark = masks["dark"] > 0
        m_light = masks["light"] > 0
        dark_dist = float(cv2.distanceTransform(np.uint8(m_dark), cv2.DIST_L2, 5).max())
        dark_area = int(m_dark.sum())
        light_area = int(m_light.sum())
        ys_d, xs_d = np.nonzero(m_dark)
        if xs_d.size:
            dw = int(xs_d.max() - xs_d.min() + 1)
            dh = int(ys_d.max() - ys_d.min() + 1)
            aspect_d = float(max(dw, dh)) / float(max(1, min(dw, dh)))
            if dark_dist < 18.0 or (aspect_d >= 3.5 and dark_dist < 24.0 and dark_area < 0.25 * light_area):
                return "light", groups["light"]
        if lab is not None:
            light_l = float(np.median(lab[..., 0][m_light]))
            if light_l < 185.0:
                grad = np.hypot(cv2.Sobel(lab[..., 0], cv2.CV_32F, 1, 0), cv2.Sobel(lab[..., 0], cv2.CV_32F, 0, 1))
                rim_l = (cv2.dilate(np.uint8(m_light), k_rim) > 0) & (~m_light)
                floor_rim_l = rim_l & (~(cv2.dilate(masks["dark"], k_touch) > 0))
                if floor_rim_l.any() and int(floor_rim_l.sum()) >= 0.35 * max(1, int(rim_l.sum())):
                    floor_edge = float(grad[floor_rim_l].mean())
                    if floor_edge < 38.0:
                        return "dark", groups["dark"]
    best_col = None
    best_score = -1.0
    for col in cols:
        m = masks[col] > 0
        rim = (cv2.dilate(np.uint8(m), k_rim) > 0) & (~m)
        rim_n = int(rim.sum())
        if rim_n == 0:
            ratio = 1.0
        else:
            other = np.zeros((h, w), dtype=bool)
            for ocol in cols:
                if ocol != col:
                    other |= (cv2.dilate(masks[ocol], k_touch) > 0)
            ratio = float((rim & other).sum()) / float(rim_n)
        if ratio > best_score:
            best_score = ratio
            best_col = col
    return best_col, groups[best_col]


def find_wrist(bgr, floor_lab=None, min_y=WRIST_MIN_Y, lock_color=None, allow_yolo_fallback=False):
    """Detect garment in wrist RGB view and return its thickest point; lock_color = colour already locked on."""
    h, w = bgr.shape[:2]
    if floor_lab is not None:
        floor_ref = floor_lab
    else:
        ring = np.zeros((h, w), bool)
        ring[int(0.9 * h):] = True
        ring[int(0.4 * h):, :int(0.08 * w)] = True
        ring[int(0.4 * h):, int(0.92 * w):] = True
        floor_ref = ring

    def _collect_wrist_groups(cand_list):
        out_groups = {}
        for c in cand_list:
            x, y, bw, _, area = c[1]
            if area < 0.01 * h * w:
                continue
            if lock_color is None:
                # Searching: distant objects and glare-lit floor patches reach the top edge, so only lock on blobs below it.
                if y <= 5 or c[2][1] < min_y or (y == 0 and (x == 0 or x + bw == w)):
                    continue
            elif c[3] != lock_color:
                # Locked on: follow that colour only (it may now fill the frame), so floor shadows cannot steal the target.
                continue
            out_groups.setdefault(c[3], []).append(c)
        return out_groups

    lab, cands = _candidates(bgr, floor_ref, _yolo_keep(bgr, np.ones((h, w), bool)))
    groups = _collect_wrist_groups(cands)
    if not groups and allow_yolo_fallback and lock_color is not None and GARMENT_DETECTOR is not None:
        lab, cands = _candidates(bgr, floor_ref, np.ones((h, w), bool))
        groups = _collect_wrist_groups(cands)
    if not groups:
        return None
    # Pick the top item when light/dark overlap in a pile; otherwise largest exposed area.
    color, group = _select_top_garment_color(groups, h, w, lab=lab)
    m_raw = np.logical_or.reduce([c[0] for c in group])
    m = cv2.morphologyEx(np.uint8(m_raw), cv2.MORPH_CLOSE, np.ones((GRASP_BRIDGE, GRASP_BRIDGE), np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(m)
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    m_comp = labels == k
    m_cloth = m_comp & m_raw
    if not m_cloth.any():
        m_cloth = m_comp
    # Grasp the thickest point on actual cloth pixels (never an empty concavity bridge).
    dist = cv2.distanceTransform(np.pad(np.uint8(m_cloth), 1), cv2.DIST_L2, 5)[1:-1, 1:-1]
    ys, xs = np.nonzero(dist >= dist.max() - 1.0)  # thick parts give a ridge of maxima: take its middle point
    i = int(np.argmin((xs - xs.mean()) ** 2 + (ys - ys.mean()) ** 2))
    gx, gy = float(xs[i]), float(ys[i])
    if gy < min_y:  # distant object hugging the top edge
        return None
    ys_c, xs_c = np.nonzero(m_cloth)
    x0, y0 = int(xs_c.min()), int(ys_c.min())
    bbox = (x0, y0, int(xs_c.max() - x0 + 1), int(ys_c.max() - y0 + 1), int(m_cloth.sum()))
    return _describe(lab, (m_cloth, bbox, (gx, gy), color, max(c[4] for c in group)))


def compute_orbbec_approach_cmd(bearing_rad, prev_bearing=None):
    """Compute smooth, oscillation-damped `(vx, wz)` from Orbbec target bearing (rad)."""
    b = float(bearing_rad)
    if abs(b) <= math.radians(4.0):
        return float(DRIVE_SPEED), 0.0
    k_w = 0.85
    if prev_bearing is not None and (float(prev_bearing) * b < 0.0) and abs(float(prev_bearing)) > math.radians(4.0):
        k_w *= 0.55
    if abs(b) > math.radians(16.0):
        return 0.0, math.copysign(max(0.15, min(0.22, k_w * abs(b))), b)
    wz = max(-0.18, min(0.18, k_w * b))
    return float(DRIVE_SPEED), float(wz)


def compute_wrist_approach_cmd(cx, cy, stop_x, stop_y, tol_x, tol_y):
    """Compute stiction-aware (vx, wz, settled) base command from wrist pixel error."""
    err_x = float(stop_x - cx)
    err_y = float(stop_y - cy)
    if abs(err_x) <= tol_x and abs(err_y) <= tol_y:
        return 0.0, 0.0, True

    wz = math.copysign(max(0.18, min(0.40, 0.0022 * abs(err_x))), err_x) if abs(err_x) > tol_x else 0.0
    vx = math.copysign(max(0.06, min(0.12, 0.0009 * abs(err_y))), err_y) if abs(err_y) > tol_y else 0.0
    if abs(err_x) > 80.0:
        vx = 0.0
    return vx, wz, False


def compute_wrist_approach_mecanum_vy(err_x, tol_x):
    """Compute gentle mecanum lateral strafe `vy` (m/s, +left) for small wrist offsets."""
    ex = float(err_x)
    if abs(ex) <= float(tol_x) or abs(ex) > 75.0:
        return 0.0
    return math.copysign(max(0.07, min(0.10, 0.0014 * abs(ex))), ex)


def compute_wrist_fine_pulse(err_x, err_y, tol_x, tol_y, flip_scale=1.0, fine_x=75.0, fine_y=60.0):
    """Return `(use_pulse, pulse_s, settle_s)` for fine-zone pulse-and-settle visual servoing."""
    ax, ay = abs(float(err_x)), abs(float(err_y))
    if ax <= float(tol_x) and ay <= float(tol_y):
        return False, 0.0, 0.0
    if ax <= float(fine_x) and ay <= float(fine_y):
        norm = max(ax / max(1.0, float(fine_x)), ay / max(1.0, float(fine_y)))
        pulse_s = max(0.14, min(0.34, (0.16 + 0.16 * norm) * float(flip_scale)))
        return True, float(pulse_s), 0.22
    return False, 0.0, 0.0


def compute_basket_strafe_vy(marker_yaw, align_yaw_rad=math.radians(12.0)):
    """Compute mecanum orbit strafe `vy` (m/s, +left per REP-103) to square robot facing ArUco normal."""
    if marker_yaw is None or abs(float(marker_yaw)) <= float(align_yaw_rad):
        return 0.0
    return -math.copysign(max(0.05, min(0.09, 0.14 * abs(float(marker_yaw)))), float(marker_yaw))


def draw(bgr, g, label):
    out = bgr.copy()
    if g:
        x, y, w, h = g["box"]
        cv2.rectangle(out, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.circle(out, (int(g["cx"]), int(g["cy"])), 6, (0, 0, 255), -1)
        label += " %s L=%.0f e=%.0f" % (g["color"], g["L"], g["edge"])
    cv2.rectangle(out, (0, 0), (out.shape[1], 30), (0, 0, 0), -1)
    cv2.putText(out, label, (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return out


def draw_rejects(bgr, rejected):
    """Overlay rejected candidates in orange with short veto tags for field debugging."""
    for (x, y, w, h), reason in rejected or ():
        cv2.rectangle(bgr, (x, y), (x + w, y + h), (0, 140, 255), 1)
        cv2.putText(bgr, reason, (x, max(44, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 140, 255), 1)
    return bgr


def _tune_aruco_params(params):
    """Relax OpenCV ArUco detector thresholds for foreshortened/angled corner baskets."""
    tweaks = {
        "minMarkerPerimeterRate": 0.015,
        "polygonalApproxAccuracyRate": 0.05,
        "adaptiveThreshWinSizeMin": 3,
        "adaptiveThreshWinSizeMax": 35,
        "adaptiveThreshWinSizeStep": 4,
        "perspectiveRemoveIgnoredMarginPerCell": 0.2,
        "minMarkerDistanceRate": 0.03,
        "errorCorrectionRate": 0.8,
    }
    for attr, val in tweaks.items():
        if hasattr(params, attr):
            setattr(params, attr, val)
    if hasattr(params, "cornerRefinementMethod") and hasattr(cv2.aruco, "CORNER_REFINE_SUBPIX"):
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return params


def _get_aruco_detector(dict_name=ARUCO_DICT_NAME):
    """Return cached `(aruco_dict, params, detector_or_None)` supporting OpenCV 3.x through 4.x."""
    if dict_name in _ARUCO_CACHE:
        return _ARUCO_CACHE[dict_name]
    if not hasattr(cv2, "aruco") or not hasattr(cv2.aruco, dict_name):
        return None, None, None
    dict_id = getattr(cv2.aruco, dict_name)
    if hasattr(cv2.aruco, "ArucoDetector"):
        adict = cv2.aruco.getPredefinedDictionary(dict_id)
        params = _tune_aruco_params(cv2.aruco.DetectorParameters())
        detector = cv2.aruco.ArucoDetector(adict, params)
    else:
        adict = cv2.aruco.Dictionary_get(dict_id) if hasattr(cv2.aruco, "Dictionary_get") else cv2.aruco.getPredefinedDictionary(dict_id)
        params = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, "DetectorParameters_create") else cv2.aruco.DetectorParameters()
        params = _tune_aruco_params(params)
        detector = None
    _ARUCO_CACHE[dict_name] = (adict, params, detector)
    return _ARUCO_CACHE[dict_name]


def _camera_k_matrix(camera_k=None):
    """Convert `(fx, fy, cx, cy)` or 3x3 array into float64 intrinsic matrix."""
    if camera_k is None:
        fx, fy, cx, cy = ORB_K
        return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    arr = np.asarray(camera_k, dtype=np.float64)
    if arr.shape == (3, 3):
        return arr
    if arr.size == 9:
        return arr.reshape((3, 3))
    fx, fy, cx, cy = [float(v) for v in arr.ravel()[:4]]
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)


def is_valid_camera_k(camera_k, img_w=None, img_h=None):
    """Return True if `camera_k` has finite positive focal lengths and valid principal point."""
    if camera_k is None:
        return False
    try:
        mat = _camera_k_matrix(camera_k)
    except (TypeError, ValueError):
        return False
    if mat.shape != (3, 3) or not np.isfinite(mat).all():
        return False
    fx, fy = float(mat[0, 0]), float(mat[1, 1])
    cx, cy = float(mat[0, 2]), float(mat[1, 2])
    if fx <= 50.0 or fy <= 50.0 or cx <= 0.0 or cy <= 0.0 or abs(float(mat[2, 2]) - 1.0) > 1e-3:
        return False
    if img_w is not None and img_w > 0 and cx >= float(img_w):
        return False
    if img_h is not None and img_h > 0 and cy >= float(img_h):
        return False
    return True


def detect_aruco_markers(
    bgr,
    depth_m=None,
    camera_k=None,
    dist_coeffs=None,
    marker_size_m=ARUCO_DEFAULT_SIZE_M,
    target_ids=(0, 1),
    dict_name=ARUCO_DICT_NAME,
):
    """Detect raised ArUco markers in full RGB frame, cross-check depth vs PnP, and extract yaw."""
    if bgr is None or bgr.size == 0:
        return []
    h_img, w_img = bgr.shape[:2]
    if camera_k is not None and not is_valid_camera_k(camera_k, w_img, h_img):
        return []
    adict, params, detector = _get_aruco_detector(dict_name)
    if adict is None:
        return []

    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
    if detector is not None:
        corners, ids, _ = detector.detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, adict, parameters=params)
    if ids is None or len(ids) == 0:
        return []

    k_mat = _camera_k_matrix(camera_k)
    if not is_valid_camera_k(k_mat, w_img, h_img):
        return []
    d_vec = np.zeros((5, 1), dtype=np.float64) if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64).reshape((-1, 1))
    s = float(marker_size_m)
    hs = 0.5 * s
    obj_pts = np.array(
        [[-hs, hs, 0.0], [hs, hs, 0.0], [hs, -hs, 0.0], [-hs, -hs, 0.0]],
        dtype=np.float64,
    )
    pnp_flags = []
    for attr in ("SOLVEPNP_IPPE_SQUARE", "SOLVEPNP_IPPE", "SOLVEPNP_ITERATIVE"):
        val = getattr(cv2, attr, None)
        if val is not None and val not in pnp_flags:
            pnp_flags.append(val)

    z_aligned = None
    if depth_m is not None and depth_m.size > 0 and (w_img, h_img) == (640, 480) and depth_m.shape[:2] == (480, 640):
        z_aligned = cv2.remap(depth_m, _MAPS[0], _MAPS[1], cv2.INTER_NEAREST)

    allow = None if target_ids is None else set(int(i) for i in target_ids)
    out = []
    for raw_c, raw_id in zip(corners, ids.ravel()):
        mid = int(raw_id)
        if allow is not None and mid not in allow:
            continue
        pts = np.asarray(raw_c, dtype=np.float32).reshape((4, 2))
        cx = float(pts[:, 0].mean())
        cy = float(pts[:, 1].mean())
        edges = [float(np.linalg.norm(pts[(i + 1) % 4] - pts[i])) for i in range(4)]
        side_px = sum(edges) / 4.0
        if side_px < 10.0:
            continue

        pnp_z = None
        best_rvec = None
        marker_yaw = None
        img_pts = pts.astype(np.float64)
        for flag in pnp_flags:
            try:
                ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, k_mat, d_vec, flags=flag)
            except cv2.error:
                ok, rvec, tvec = False, None, None
            if ok and tvec is not None and np.isfinite(tvec).all():
                tz = float(tvec.ravel()[2])
                if 0.10 <= tz <= 6.0:
                    pnp_z = tz
                    if rvec is not None and np.isfinite(rvec).all():
                        best_rvec = rvec
                        rot_m, _ = cv2.Rodrigues(rvec)
                        if abs(float(rot_m[1, 1])) >= 0.65:
                            n = rot_m[:, 2].copy()
                            if float(n[2]) > 0.0:
                                n = -n
                            marker_yaw = math.atan2(float(n[0]), float(-n[2]))
                    break

        depth_z = None
        if z_aligned is not None:
            inner = (0.70 * (pts - np.array([cx, cy], dtype=np.float32)) + np.array([cx, cy], dtype=np.float32))
            poly = np.round(inner).astype(np.int32)
            poly[:, 0] = np.clip(poly[:, 0], 0, w_img - 1)
            poly[:, 1] = np.clip(poly[:, 1], 0, h_img - 1)
            mask = np.zeros((h_img, w_img), dtype=np.uint8)
            cv2.fillConvexPoly(mask, poly, 1)
            n_mask = int(mask.sum())
            if n_mask > 0:
                zv = z_aligned[mask > 0]
                zv = zv[np.isfinite(zv) & (zv >= ARUCO_DEPTH_MIN_M) & (zv <= 4.0)]
                if zv.size >= 12 and zv.size >= 0.20 * n_mask:
                    depth_z = float(np.median(zv))

        depth_mismatch = False
        if depth_z is not None and pnp_z is not None:
            tol_diff = max(0.15, 0.20 * min(depth_z, pnp_z))
            if abs(depth_z - pnp_z) <= tol_diff:
                dist_z = 0.5 * (depth_z + pnp_z)
                range_src = "depth+pnp"
            else:
                # Reject background depth bleed across stick/card borders
                dist_z = pnp_z
                range_src = "pnp(dmis)"
                depth_mismatch = True
        elif pnp_z is not None:
            dist_z = pnp_z
            range_src = "pnp"
        elif depth_z is not None:
            dist_z = depth_z
            range_src = "depth"
        else:
            dist_z = (float(k_mat[0, 0]) * s) / max(1.0, side_px)
            range_src = "px"

        bearing = math.atan2(float(k_mat[0, 2]) - cx, float(k_mat[0, 0]))
        x_opt = (cx - float(k_mat[0, 2])) * dist_z / float(k_mat[0, 0])
        out.append({
            "id": mid,
            "color": BASKET_COLOR_MAP.get(mid),
            "cx": cx,
            "cy": cy,
            "corners": pts,
            "side_px": float(side_px),
            "bearing": float(bearing),
            "dist_z": float(dist_z),
            "pnp_z": pnp_z,
            "depth_z": depth_z,
            "range_src": range_src,
            "depth_mismatch": depth_mismatch,
            "rvec": (best_rvec.ravel().tolist() if best_rvec is not None else None),
            "marker_yaw": marker_yaw,
            "x_base": float(ORB_X + dist_z),
            "y_base": float(-x_opt),
        })

    out.sort(key=lambda item: item["dist_z"])
    return out


def draw_aruco_markers(bgr, markers):
    """Draw detected ArUco basket markers (ID 0 light, ID 1 dark) onto RGB image."""
    for m in markers or ():
        pts = np.round(m["corners"]).astype(np.int32).reshape((-1, 1, 2))
        col = (255, 220, 0) if m["id"] == 0 else (255, 80, 220)
        cv2.polylines(bgr, [pts], True, col, 2)
        cx, cy = int(round(m["cx"])), int(round(m["cy"]))
        cv2.circle(bgr, (cx, cy), 5, col, -1)
        tag = "ID%d %s %.2fm" % (m["id"], (m.get("color") or "?"), m["dist_z"])
        tx = max(6, min(bgr.shape[1] - 180, cx - 45))
        ty = max(46, cy - 12)
        cv2.putText(bgr, tag, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.52, col, 2)
    return bgr


def compute_basket_approach_cmd(
    cx,
    dist_z,
    stop_dist_m=BASKET_STOP_DIST_M,
    img_cx=320.0,
    tol_x=BASKET_STOP_TOL_X_PX,
    tol_z=BASKET_STOP_TOL_M,
    marker_yaw=None,
    max_yaw_rad=BASKET_MAX_YAW_RAD,
):
    """Compute stiction-aware `(vx, wz, settled)` verifying image center, range, and yaw."""
    err_x = float(img_cx - cx)
    err_z = float(dist_z - stop_dist_m)
    yaw_ok = marker_yaw is None or abs(float(marker_yaw)) <= float(max_yaw_rad)
    if abs(err_x) <= tol_x and abs(err_z) <= tol_z:
        return 0.0, 0.0, bool(yaw_ok)

    wz = math.copysign(max(0.18, min(0.38, 0.0022 * abs(err_x))), err_x) if abs(err_x) > tol_x else 0.0
    if abs(err_x) > 75.0:
        vx = 0.0
    else:
        vx = math.copysign(max(0.06, min(0.12, 0.25 * abs(err_z))), err_z) if abs(err_z) > tol_z else 0.0
    return vx, wz, False


def self_check():
    floor = np.full((480, 640, 3), (60, 85, 125), np.uint8)
    assert find_orbbec(floor) is None and find_wrist(floor) is None

    for color, want in (((235, 235, 235), "light"), ((15, 15, 15), "dark")):
        img = floor.copy()
        cv2.rectangle(img, (100, 340), (220, 400), color, -1)
        g = find_orbbec(img)
        assert g and g["color"] == want and g["bearing"] > 0, g

        img = floor.copy()
        cv2.rectangle(img, (250, 250), (420, 380), color, -1)
        g = find_wrist(img)
        assert g and g["color"] == want and abs(g["cx"] - 335) < 3, g

    # YOLO gate: a blob counts only inside a confident garment box
    global GARMENT_DETECTOR
    try:
        for boxes, found in (([(250, 250, 420, 380, 0.9)], True), ([(0, 0, 100, 100, 0.9)], False), ([(250, 250, 420, 380, 0.1)], False)):
            GARMENT_DETECTOR = lambda _bgr, b=boxes: b
            assert (find_wrist(img) is not None) == found, boxes
    finally:
        GARMENT_DETECTOR = None
    x, r, dx, dy = _letterbox(img, (640, 640))
    assert x.shape == (1, 3, 640, 640) and (r, dx, dy) == (1.0, 0, 80)
    rows = np.array([[100, 180, 40, 40, 0.9, 0.9], [102, 182, 40, 40, 0.8, 0.9], [300, 300, 40, 40, 0.1, 0.9]], np.float32)
    dets = _decode_yolo(rows, r, dx, dy)  # overlap suppressed, low score dropped, pad removed
    assert len(dets) == 1 and np.allclose(dets[0], (80, 80, 120, 120, 0.81), atol=1e-3), dets

    glare = cv2.GaussianBlur(
        cv2.ellipse(floor.copy(), (320, 300), (60, 150), 0, 0, 360, (200, 200, 220), -1), (0, 0), 25
    )
    assert find_wrist(glare) is None

    wall = floor.copy()
    cv2.rectangle(wall, (500, 0), (640, 420), (220, 220, 220), -1)
    assert find_orbbec(wall) is None

    tall = floor.copy()
    cv2.rectangle(tall, (300, 330), (420, 390), (230, 230, 230), -1)
    depth = np.zeros((480, 640), np.float32)
    depth[300:420, 280:450] = 1.6
    assert find_orbbec(tall, depth) is None

    # Realistic floor depth map: attached vertical structure above blob must be vetoed, real garment passes
    v_rows = np.arange(480, dtype=np.float32)[:, None]
    floor_depth = np.where(
        v_rows > ORB_K[3] + 5.0,
        ORB_K[1] * ORB_HEIGHT / np.maximum(1.0, v_rows - ORB_K[3]),
        3.5,
    ).astype(np.float32)
    floor_depth = np.broadcast_to(floor_depth, (480, 640)).copy()

    # Specular glare / zero-depth far region must be rejected when z_exp >= 0.78m
    glare_far = floor.copy()
    cv2.rectangle(glare_far, (250, 355), (370, 395), (235, 235, 235), -1)
    bad_depth = floor_depth.copy()
    bad_depth[340:420, 230:400] = 0.0
    g_nd, rej_nd = find_orbbec(glare_far, bad_depth, return_debug=True)
    assert g_nd is None and any(r == "no-depth" for _, r in rej_nd), (g_nd, rej_nd)

    # Low bright foot/base attached to vertical wall/leg at same depth must be rejected as "attached"
    sock_img = floor.copy()
    cv2.rectangle(sock_img, (260, 360), (350, 395), (235, 235, 235), -1)
    sock_depth = floor_depth.copy()
    sock_depth[320:395, 255:355] = 1.60
    g_att, rej_att = find_orbbec(sock_img, sock_depth, return_debug=True)
    assert g_att is None and any(r == "attached" for _, r in rej_att), (g_att, rej_att)

    # Real garment on floor (z_med ~ floor depth, background above is farther floor) must pass
    cloth_depth = floor_depth.copy()
    cloth_depth[360:395, 260:350] = 1.58
    g_ok, _ = find_orbbec(sock_img, cloth_depth, edge_margin=6, return_debug=True)
    assert g_ok is not None and g_ok["color"] == "light", g_ok

    # Top-edge distant object on wrist (cy < WRIST_MIN_Y / y <= 5) must be rejected
    top_blob = floor.copy()
    cv2.rectangle(top_blob, (240, 0), (380, 42), (235, 235, 235), -1)
    assert find_wrist(top_blob) is None, find_wrist(top_blob)

    # Large close garment covering border ring must still be detected with frozen floor_lab
    frozen_lab = compute_floor_lab(floor, wrist_calibration_mask(480, 640))
    huge_cloth = floor.copy()
    cv2.rectangle(huge_cloth, (10, 80), (630, 479), (20, 20, 20), -1)
    assert find_wrist(huge_cloth, floor_lab=None) is None
    g_huge = find_wrist(huge_cloth, floor_lab=frozen_lab)
    assert g_huge is not None and g_huge["color"] == "dark", g_huge

    # Jacket: body past the top/right edges split by a zipper, plus a loose sleeve -> grasp the body, not the sleeve
    jacket = floor.copy()
    cv2.rectangle(jacket, (300, 0), (640, 480), (235, 235, 235), -1)
    cv2.line(jacket, (470, 0), (470, 480), (15, 15, 15), 8)
    cv2.rectangle(jacket, (60, 150), (250, 230), (235, 235, 235), -1)
    g_j = find_wrist(jacket, floor_lab=frozen_lab, lock_color="light")
    assert g_j and g_j["color"] == "light" and g_j["cx"] > 380 and g_j["cy"] > 150, g_j

    # Glare-lit glossy floor: its darker far part reaches the top edge -> never locked while searching
    dark_floor = floor.copy()
    cv2.rectangle(dark_floor, (0, 0), (640, 260), (20, 25, 35), -1)
    assert find_wrist(dark_floor, floor_lab=frozen_lab) is None, find_wrist(dark_floor, floor_lab=frozen_lab)
    # ...and once locked on a light towel, a dark floor patch bigger than the towel cannot steal the target
    cv2.rectangle(dark_floor, (380, 300), (520, 400), (235, 235, 235), -1)
    g_t = find_wrist(dark_floor, floor_lab=frozen_lab, lock_color="light")
    assert g_t and g_t["color"] == "light" and abs(g_t["cx"] - 450) < 5, g_t

    # Approach command signs, stiction floor, heading-first gate, and settle window
    vx, wz, settled = compute_wrist_approach_cmd(333, 310, 333, 310, 28, 24)
    assert not settled is False and vx == 0.0 and wz == 0.0
    vx, wz, settled = compute_wrist_approach_cmd(350, 320, 333, 310, 28, 24)
    assert settled and vx == 0.0 and wz == 0.0
    vx, wz, settled = compute_wrist_approach_cmd(280, 200, 333, 310, 28, 24)
    assert (not settled) and vx >= 0.06 and wz >= 0.18
    vx, wz, settled = compute_wrist_approach_cmd(450, 200, 333, 310, 28, 24)
    assert (not settled) and vx == 0.0 and wz <= -0.18
    vx, wz, settled = compute_wrist_approach_cmd(333, 380, 333, 310, 28, 24)
    assert (not settled) and vx <= -0.06 and wz == 0.0

    # Post-lift carry rotation: light -> LEFT (850), dark/default -> RIGHT (150)
    assert resolve_carry_j1() == J1_RIGHT
    assert resolve_carry_j1(sort_color="light") == J1_LEFT
    assert resolve_carry_j1(sort_color="dark") == J1_RIGHT
    assert resolve_carry_j1(keep_center=True) is None

    # ArUco detection (ID 0=light, ID 1=dark) with depth+PnP range and basket centering control
    if hasattr(cv2, "aruco"):
        adict, _, _ = _get_aruco_detector()
        aruco_scene = np.full((480, 640, 3), (180, 180, 180), np.uint8)
        if hasattr(cv2.aruco, "generateImageMarker"):
            mk0 = cv2.aruco.generateImageMarker(adict, 0, 80)
        else:
            mk0 = cv2.aruco.drawMarker(adict, 0, 80)
        aruco_scene[140:220, 280:360] = cv2.cvtColor(mk0, cv2.COLOR_GRAY2BGR)
        d_aruco = np.zeros((480, 640), dtype=np.float32)
        d_aruco[140:220, 280:360] = 0.70
        found_ar = detect_aruco_markers(aruco_scene, d_aruco, marker_size_m=0.10)
        assert len(found_ar) == 1 and found_ar[0]["id"] == 0 and found_ar[0]["color"] == "light", found_ar
        assert 0.65 <= found_ar[0]["dist_z"] <= 0.75 and not found_ar[0]["depth_mismatch"], found_ar
        assert detect_aruco_markers(aruco_scene, d_aruco, camera_k=np.zeros((3, 3)), marker_size_m=0.10) == []
        assert compute_basket_approach_cmd(320.0, 0.75) == (0.0, 0.0, True)
        assert compute_basket_approach_cmd(320.0, 0.75, marker_yaw=math.radians(25.0)) == (0.0, 0.0, True)
        assert compute_basket_approach_cmd(320.0, 0.75, marker_yaw=math.radians(45.0)) == (0.0, 0.0, False)
        b_vx, b_wz, b_set = compute_basket_approach_cmd(260.0, 1.10)
        assert (not b_set) and b_vx >= 0.06 and b_wz >= 0.18, (b_vx, b_wz, b_set)

    # Grip-and-reverse pose sits between the floor pick pose and the carry pose on every joint
    mid = back_off_lift_pose(PICK_POSES["far"], CARRY_POSES["high"])
    assert all(min(PICK_POSES["far"][j], CARRY_POSES["high"][j]) <= mid[j] <= max(PICK_POSES["far"][j], CARRY_POSES["high"][j]) for j in mid), mid

    assert parse_wrist_exposure("auto") == "auto" and parse_wrist_exposure("AUTO") == "auto"
    assert parse_wrist_exposure("150") == 150 and parse_wrist_exposure(0) == 0
    assert compute_next_wrist_exposure(90, 108.0) == (90, True)
    nxt_dark, done_dark = compute_next_wrist_exposure(90, 45.0)
    assert (not done_dark) and nxt_dark > 200 and nxt_dark <= WRIST_EXPOSURE_MAX, (nxt_dark, done_dark)
    nxt_bright, done_bright = compute_next_wrist_exposure(90, 185.0)
    assert (not done_bright) and WRIST_EXPOSURE_MIN <= nxt_bright < 90, (nxt_bright, done_bright)

    # Stacked garments: small dark sock on top of large white towel must pick TOP (dark)
    pile = floor.copy()
    cv2.rectangle(pile, (180, 160), (480, 380), (235, 235, 235), -1)  # large white towel on bottom
    cv2.rectangle(pile, (270, 220), (390, 310), (15, 15, 15), -1)     # smaller dark sock on top
    g_pile = find_wrist(pile, floor_lab=frozen_lab)
    assert g_pile is not None and g_pile["color"] == "dark", g_pile

    assert compute_wrist_approach_mecanum_vy(50.0, 28) > 0.0
    assert compute_wrist_approach_mecanum_vy(15.0, 28) == 0.0
    assert compute_basket_strafe_vy(math.radians(20.0)) < 0.0
    assert compute_basket_strafe_vy(-math.radians(20.0)) > 0.0
    assert compute_basket_strafe_vy(math.radians(8.0)) == 0.0

    print("self-check ok")


# ---------------- ROS helpers ----------------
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


def ros_depth_to_m(msg):
    enc = (msg.encoding or "").lower()
    h, w, step = msg.height, msg.width, msg.step
    raw = np.frombuffer(msg.data, dtype=np.uint8)

    def rows(nbytes_per_px, dtype):
        arr = np.ascontiguousarray(raw.reshape((h, step))[:, : w * nbytes_per_px]).view(dtype).reshape((h, w))
        if msg.is_bigendian and arr.dtype.itemsize > 1:
            arr = arr.byteswap()
        return arr

    if enc in ("16uc1", "mono16"):
        return rows(2, np.uint16).astype(np.float32) / 1000.0
    if enc == "32fc1":
        return np.nan_to_num(rows(4, np.float32), nan=0.0, posinf=0.0, neginf=0.0)
    return None


def send_servos(pub, pairs, duration_sec):
    """Publish clamped servo pulses with integer duration >= 1 s."""
    from hiwonder_servo_msgs.msg import MultiRawIdPosDur, RawIdPosDur

    dur = max(1, int(round(duration_sec)))
    items = []
    for sid, pulse in pairs:
        sid_i = int(sid)
        p = clamp(pulse, GRIPPER_MIN, GRIPPER_MAX) if sid_i == 10 else clamp(pulse, SERVO_MIN, SERVO_MAX)
        items.append(RawIdPosDur(id=sid_i, position=p, duration=dur))
    pub.publish(MultiRawIdPosDur(id_pos_dur_list=items))


def send_arm_pose(pub, j1_pulse, arm_dict, grip_pulse, duration_sec):
    pairs = [
        (1, j1_pulse),
        (2, arm_dict[2]),
        (3, arm_dict[3]),
        (4, arm_dict[4]),
        (5, arm_dict[5]),
        (10, grip_pulse),
    ]
    send_servos(pub, pairs, duration_sec)


def resolve_carry_j1(sort_color=None, keep_center=False):
    """Return post-lift base J1 pulse: light -> LEFT (850), dark/default -> RIGHT (150)."""
    if keep_center:
        return None
    if sort_color == "light":
        return J1_LEFT
    return J1_RIGHT


def back_off_lift_pose(pick_pose, carry_pose):
    """A point LIFT_FRACTION along the pick->carry pulse path, which the normal lift passes through anyway."""
    return {j: int(round(pick_pose[j] + LIFT_FRACTION * (carry_pose[j] - pick_pose[j]))) for j in pick_pose}


def execute_grab_sequence(rospy, joints_pub, pick_pose, carry_pose, grip_pulse, dur_s, sort_color=None, keep_center=False,
                          cmd_pub=None, back_m=0.0):
    """Execute floor-skimming grab, high lift, and base rotation to clear Orbbec view.

    With cmd_pub and back_m > 0 the robot reverses after the grip closes: the arm only reaches ~20 cm past the
    bumper, so grabbing the middle of a big garment leaves the front wheels on it.
    """
    print("[GRAB] Stage 1/4: Lowering to floor pickup pose (grip=%d open)..." % GRIPPER_MIN, flush=True)
    send_arm_pose(joints_pub, J1_CENTER, pick_pose, GRIPPER_MIN, dur_s)
    rospy.sleep(dur_s + 0.4)
    if rospy.is_shutdown():
        return False

    print("[GRAB] Stage 2/4: Closing gripper to pulse=%d..." % grip_pulse, flush=True)
    send_servos(joints_pub, ((10, grip_pulse),), 1)
    rospy.sleep(1.4)
    if rospy.is_shutdown():
        return False

    if cmd_pub is not None and back_m > 0:
        from geometry_msgs.msg import Twist

        print("[GRAB] Stage 2b: Lifting slightly, then reversing %.2f m so the wheels roll off the garment..." % back_m, flush=True)
        send_arm_pose(joints_pub, J1_CENTER, back_off_lift_pose(pick_pose, carry_pose), grip_pulse, 1)
        rospy.sleep(1.3)
        # ponytail: open-loop timing; wheels may slip on cloth, switch to /odom distance if it reverses short
        back = Twist()
        back.linear.x = -BACK_OFF_SPEED
        end = time.time() + back_m / BACK_OFF_SPEED
        while time.time() < end and not rospy.is_shutdown():
            cmd_pub.publish(back)
            rospy.sleep(0.1)
        for _ in range(5):
            cmd_pub.publish(Twist())
            rospy.sleep(0.03)
        if rospy.is_shutdown():
            return False

    print("[GRAB] Stage 3/4: Lifting to carry pose...", flush=True)
    send_arm_pose(joints_pub, J1_CENTER, carry_pose, grip_pulse, dur_s)
    rospy.sleep(dur_s + 0.4)
    if rospy.is_shutdown():
        return False

    target_j1 = resolve_carry_j1(sort_color=sort_color, keep_center=keep_center)
    if target_j1 is not None:
        side = "RIGHT" if target_j1 == J1_RIGHT else "LEFT"
        suffix = ("for %s garment" % sort_color) if sort_color else "to clear Orbbec view"
        print("[GRAB] Stage 4/4: Rotating base %s (J1=%d) %s..." % (side, target_j1, suffix), flush=True)
        send_servos(joints_pub, ((1, target_j1),), dur_s)
        rospy.sleep(dur_s + 0.3)
    return True


def execute_drop_sequence(rospy, joints_pub, drop_pose, grip_pulse, dur_s=2, return_pose=None):
    """Center base, stretch forward, release gripper, and fold arm back to observe pose."""
    dur = max(1, int(round(dur_s)))
    print("[DROP] Stage 1/4: Rotating base to CENTER (J1=%d) in high carry..." % J1_CENTER, flush=True)
    send_arm_pose(joints_pub, J1_CENTER, CARRY_POSES["high"], grip_pulse, dur)
    rospy.sleep(dur + 0.35)
    if rospy.is_shutdown():
        return False

    print("[DROP] Stage 2/4: Stretching forward over (0, 0, 0) drop spot...", flush=True)
    send_arm_pose(joints_pub, J1_CENTER, drop_pose, grip_pulse, dur)
    rospy.sleep(dur + 0.35)
    if rospy.is_shutdown():
        return False

    print("[DROP] Stage 3/4: Opening gripper (ID 10=%d) + wrist shake..." % GRIPPER_MIN, flush=True)
    send_servos(joints_pub, ((10, GRIPPER_MIN),), 1)
    rospy.sleep(0.8)
    if rospy.is_shutdown():
        return False
    for roll_p in (220, 780, 500):
        send_servos(joints_pub, ((5, roll_p),), 1)
        rospy.sleep(0.55)
        if rospy.is_shutdown():
            return False

    print("[DROP] Stage 4/4: Returning arm to observe pose...", flush=True)
    send_arm_pose(joints_pub, J1_CENTER, return_pose or POSE_OBSERVE, GRIPPER_MIN, dur)
    rospy.sleep(dur + 0.35)
    return not rospy.is_shutdown()


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--self-check", action="store_true", help="Run offline unit checks and exit")
    p.add_argument("--no-drive", action="store_true", help="Observe and stream detections only: wheels never move, no grab")
    p.add_argument(
        "--pick-reach",
        choices=["far", "close", "max-far"],
        default="far",
        help="Pickup floor pose preset: far (z=3.0cm), close (z=5.5cm), max-far (z=2.5cm)",
    )
    p.add_argument(
        "--carry-pose",
        choices=["high", "compact"],
        default="high",
        help="Post-pick carry pose (default: high)",
    )
    p.add_argument("--stop-pixel", help="Override wrist stop pixel x,y (default matches --pick-reach)")
    p.add_argument("--grip", type=int, default=700, help="Gripper close pulse [200..700] (default: 700)")
    p.add_argument("--tol-x", type=int, default=28, help="Wrist stop horizontal tolerance px (default: 28)")
    p.add_argument("--tol-y", type=int, default=24, help="Wrist stop vertical tolerance px (default: 24)")
    p.add_argument("--wrist-min-y", type=int, default=WRIST_MIN_Y, help="Min wrist centroid y to prevent top-edge false trigger (default: 70)")
    p.add_argument("--observe-wrist", type=int, default=POSE_OBSERVE[4], help="Wrist J4 observe pulse (default: 215)")
    p.add_argument("--duration", type=int, default=2, help="Arm move duration in integer seconds >= 1 (default: 2)")
    p.add_argument("--no-floor-cal", action="store_true", help="Disable startup frozen wrist floor calibration")
    p.add_argument("--back-off", type=float, default=0.30, help="Reverse this many m after the grip closes, before the full lift, 0 = off (default: 0.30)")
    p.add_argument("--wrist-exposure", type=parse_wrist_exposure, default="auto", help="Wrist exposure: 'auto' (autotune once at startup then lock), positive int (fixed), or 0 (continuous auto; default: auto)")
    p.add_argument("--sort", action="store_true", help="Rotate base LEFT (850) for light or RIGHT (150) for dark instead of always RIGHT (150)")
    p.add_argument("--keep-center", action="store_true", help="Keep base centered at J1=500 after lift instead of rotating RIGHT (150)")
    p.add_argument("--test-aruco", action="store_true", help="Stationary Orbbec ArUco range/ID test (streams annotated view, no wheel/arm motion)")
    p.add_argument("--marker-size", type=float, default=ARUCO_DEFAULT_SIZE_M, help="Printed ArUco black square width in meters (default: 0.10)")
    return p.parse_args()


def main():
    args = parse_args()
    if args.self_check:
        self_check()
        return

    import rospy
    from geometry_msgs.msg import Twist
    from hiwonder_servo_msgs.msg import MultiRawIdPosDur
    from sensor_msgs.msg import CameraInfo, Image, LaserScan

    stop_px = (
        tuple(int(v.strip()) for v in args.stop_pixel.split(","))
        if args.stop_pixel
        else DEFAULT_STOP_PIXELS[args.pick_reach]
    )
    grip_pulse = clamp(args.grip, GRIPPER_MIN, GRIPPER_MAX)
    dur_s = max(1, int(round(args.duration)))
    observe_pose = dict(POSE_OBSERVE)
    observe_pose[4] = clamp(args.observe_wrist, SERVO_MIN, SERVO_MAX)
    pick_pose = PICK_POSES[args.pick_reach]
    carry_pose = CARRY_POSES[args.carry_pose]

    def _raise(*_):
        raise KeyboardInterrupt

    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, _raise)
    rospy.init_node("team2_garment_pick", disable_signals=True)

    latest = {}
    state = {"foreign": None, "near": 0, "scan_blocked": False, "scan_ts": 0.0, "cam_k": None, "cam_d": None}

    def cam_info_cb(msg):
        if len(msg.K) == 9:
            k_arr = np.array(msg.K, dtype=np.float64).reshape((3, 3))
            if is_valid_camera_k(k_arr, msg.width, msg.height):
                state["cam_k"] = k_arr
                state["cam_d"] = np.array(msg.D, dtype=np.float64).reshape((-1, 1)) if len(msg.D) else None

    rospy.Subscriber(ORB_CAM_INFO, CameraInfo, cam_info_cb, queue_size=1)

    def store(topic):
        def cb(m):
            latest[topic] = m
        rospy.Subscriber(topic, Image, cb, queue_size=1, buff_size=2 ** 24)

    for t in (ORB_RGB, ORB_DEPTH, WRIST):
        store(t)

    def scan_cb(msg):
        arr = np.asarray(msg.ranges, dtype=np.float32)
        if arr.size == 0:
            return
        angles = msg.angle_min + np.arange(arr.size, dtype=np.float32) * msg.angle_increment
        front = arr[np.abs(angles) <= math.radians(35)]
        valid = front[np.isfinite(front) & (front > msg.range_min)]
        hits = int(((valid >= SCAN_MIN_M) & (valid <= SCAN_MAX_M)).sum())
        state["scan_blocked"] = hits >= SCAN_HITS
        state["scan_ts"] = time.time()

    rospy.Subscriber(SCAN_TOPIC, LaserScan, scan_cb, queue_size=1)

    def watch(m):
        who = m._connection_header.get("callerid", "")
        if who != rospy.get_name():
            state["foreign"] = who

    rospy.Subscriber("/jetauto_controller/cmd_vel", Twist, watch, queue_size=5)
    rospy.Subscriber("/servo_controllers/port_id_1/multi_id_pos_dur", MultiRawIdPosDur, watch, queue_size=5)
    cmd_pub = rospy.Publisher("/jetauto_controller/cmd_vel", Twist, queue_size=1)
    joints_pub = rospy.Publisher("/servo_controllers/port_id_1/multi_id_pos_dur", MultiRawIdPosDur, queue_size=1)
    debug_pub = rospy.Publisher("~image_result", Image, queue_size=1)

    def stop_wheels():
        for _ in range(5):
            cmd_pub.publish(Twist())
            time.sleep(0.03)

    def obstacle_active(vx):
        if state["near"] > NEAR_PIXELS and vx > 0.0:
            return True
        if (time.time() - state["scan_ts"]) < SCAN_STALE_S and state["scan_blocked"] and vx > 0.0:
            return True
        return False

    def drive(vx=0.0, wz=0.0):
        if args.no_drive:
            return
        t = Twist()
        if obstacle_active(vx):
            cmd_pub.publish(t)
            return
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        cmd_pub.publish(t)

    end = time.time() + 15.0
    need_topics = {ORB_RGB, ORB_DEPTH} if args.test_aruco else {ORB_RGB, ORB_DEPTH, WRIST}
    while not need_topics.issubset(latest.keys()) and time.time() < end and not rospy.is_shutdown():
        time.sleep(0.1)
    if not need_topics.issubset(latest.keys()):
        sys.exit("missing camera topics: %s" % sorted(need_topics - set(latest)))
    time.sleep(0.5)

    if args.test_aruco:
        print("ArUco stationary test active (marker_size=%.3fm). Hold ID 0/1 in view; Ctrl+C to quit." % args.marker_size, flush=True)
        last_print = 0.0
        while not rospy.is_shutdown():
            loop_t = time.time()
            orb = ros_image_to_bgr(latest[ORB_RGB])
            depth = ros_depth_to_m(latest[ORB_DEPTH])
            if orb is not None:
                markers = detect_aruco_markers(
                    orb, depth, camera_k=state["cam_k"], dist_coeffs=state["cam_d"],
                    marker_size_m=args.marker_size, target_ids=(0, 1),
                )
                vis = draw_aruco_markers(orb.copy(), markers)
                cv2.putText(vis, "ArUco test size=%.3fm found=%d" % (args.marker_size, len(markers)), (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                debug_pub.publish(Image(height=vis.shape[0], width=vis.shape[1], encoding="bgr8", step=vis.shape[1] * 3, data=vis.tobytes()))
                if (time.time() - last_print) >= 0.5:
                    if markers:
                        parts = [
                            "ID%d(%s) dist=%.3fm depth=%s pnp=%s src=%s cx=%.0f cy=%.0f side=%.1fpx"
                            % (
                                m["id"], m.get("color") or "?", m["dist_z"],
                                ("%.3f" % m["depth_z"]) if m["depth_z"] is not None else "None",
                                ("%.3f" % m["pnp_z"]) if m["pnp_z"] is not None else "None",
                                m["range_src"], m["cx"], m["cy"], m["side_px"],
                            )
                            for m in markers
                        ]
                        print("[ARUCO-TEST] " + " | ".join(parts), flush=True)
                    else:
                        print("[ARUCO-TEST] no target marker (0/1) in view", flush=True)
                    last_print = time.time()
            time.sleep(max(0.0, 0.1 - (time.time() - loop_t)))
        return

    print(
        "reach=%s stop_pixel=%s tol=(%d,%d) grip=%d %s; moving arm to observe pose"
        % (args.pick_reach, list(stop_px), args.tol_x, args.tol_y, grip_pulse, "NO-DRIVE" if args.no_drive else "FULL RUN"),
        flush=True,
    )
    send_arm_pose(joints_pub, J1_CENTER, observe_pose, GRIPPER_MIN, dur_s)
    time.sleep(dur_s + 0.5)
    if args.wrist_exposure == "auto":
        autotune_wrist_exposure(lambda: ros_image_to_bgr(latest.get(WRIST)))
    else:
        lock_wrist_exposure(args.wrist_exposure)

    wrist_floor_lab = None
    orb_floor_lab = None
    if not args.no_floor_cal:
        samples = []
        orb_samples = []
        cal_mask = None
        orb_cal_mask = None
        for _ in range(8):
            w_bgr = ros_image_to_bgr(latest[WRIST])
            if w_bgr is not None:
                if cal_mask is None:
                    h, w = w_bgr.shape[:2]
                    cal_mask = wrist_calibration_mask(h, w)
                samples.append(compute_floor_lab(w_bgr, cal_mask))
            o_bgr = ros_image_to_bgr(latest[ORB_RGB])
            if o_bgr is not None:
                if orb_cal_mask is None:
                    oh, ow = o_bgr.shape[:2]
                    orb_cal_mask = orbbec_calibration_mask(oh, ow)
                orb_samples.append(compute_floor_lab(o_bgr, orb_cal_mask))
            time.sleep(0.08)
        if samples:
            wrist_floor_lab = np.median(np.stack(samples, axis=0), axis=0).astype(np.float32)
            print("calibrated wrist floor LAB=%s" % [round(float(x), 1) for x in wrist_floor_lab], flush=True)
        if orb_samples:
            orb_floor_lab = np.median(np.stack(orb_samples, axis=0), axis=0).astype(np.float32)
            print("calibrated Orbbec floor LAB=%s" % [round(float(x), 1) for x in orb_floor_lab], flush=True)

    phase = "search"
    t0 = time.time()
    last_log = 0.0
    last_orb = None
    wrist_hits = 0
    settle_hits = 0
    wrist_lost = 0
    last_color = None

    try:
        while not rospy.is_shutdown():
            loop_t = time.time()
            if state["foreign"]:
                raise RuntimeError("human takeover from %s" % state["foreign"])

            orb = ros_image_to_bgr(latest[ORB_RGB])
            wrist = ros_image_to_bgr(latest[WRIST])
            depth = ros_depth_to_m(latest[ORB_DEPTH])
            if orb is None or wrist is None or depth is None:
                time.sleep(0.05)
                continue

            near_roi = depth[60:320, 160:480]
            state["near"] = int(((near_roi > 0.2) & (near_roi < NEAR_MM / 1000.0)).sum())

            g_w = find_wrist(
                wrist, floor_lab=wrist_floor_lab, min_y=args.wrist_min_y, lock_color=last_color if phase == "grab" else None
            )
            if g_w is not None:
                last_color = g_w["color"]
            wrist_hits = wrist_hits + 1 if g_w else 0
            g_o = None
            orb_rejected = []
            note = ""

            if phase == "search":
                if wrist_hits >= WRIST_HITS:
                    drive(0.0, 0.0)
                    phase = "grab"
                    t0 = time.time()
                    settle_hits = 0
                    wrist_lost = 0
                    print(
                        "wrist locked %s garment at (%.0f,%.0f) -> closed-loop approach"
                        % (g_w["color"], g_w["cx"], g_w["cy"]),
                        flush=True,
                    )
                else:
                    g_o, orb_rejected = find_orbbec(orb, depth, floor_lab=orb_floor_lab, return_debug=True)
                    if g_o:
                        b = g_o["bearing"]
                        last_orb = (g_o, time.time())
                        if abs(b) > TURN_FIRST:
                            wz = math.copysign(max(0.18, min(0.40, 1.5 * abs(b))), b)
                            drive(0.0, wz)
                            note = "turn %+.0f deg" % math.degrees(b)
                        else:
                            drive(DRIVE_SPEED, 1.5 * b)
                            note = "drive, bearing %+.0f deg" % math.degrees(b)
                            if g_o["ahead_m"] is not None:
                                note += ", ~%.2f m" % g_o["ahead_m"]
                    elif (
                        last_orb
                        and (last_orb[0]["box"][1] + last_orb[0]["box"][3]) >= ORB_ROBOT_BOX[1] - 5
                        and (time.time() - last_orb[1]) < BLIND_S
                    ):
                        drive(BLIND_SPEED, 0.0)
                        note = "garment below Orbbec view, creeping forward"
                    else:
                        drive(0.0, 0.0)
                        note = "no garment in view, waiting"
                    if (time.time() - t0) > SEARCH_TIMEOUT_S and not args.no_drive:
                        raise RuntimeError("no garment reached within search timeout")
            else:
                if g_w is None:
                    drive(0.0, 0.0)
                    settle_hits = 0
                    wrist_lost += 1
                    note = "wrist lost garment (%d/%d)" % (wrist_lost, WRIST_LOST_LIMIT)
                    if wrist_lost >= WRIST_LOST_LIMIT:
                        phase = "search"
                        t0 = time.time()
                        wrist_hits = 0
                        print("[GRAB] wrist lost target; returning to search", flush=True)
                else:
                    wrist_lost = 0
                    vx, wz, settled = compute_wrist_approach_cmd(
                        g_w["cx"], g_w["cy"], stop_px[0], stop_px[1], args.tol_x, args.tol_y
                    )
                    err_x = g_w["cx"] - stop_px[0]
                    err_y = g_w["cy"] - stop_px[1]
                    if settled:
                        settle_hits += 1
                        drive(0.0, 0.0)
                        note = "settled err=(%+.0f,%+.0f) %d/%d" % (err_x, err_y, settle_hits, SETTLE_HITS)
                        if not args.no_drive and settle_hits >= SETTLE_HITS:
                            stop_wheels()
                            sort_color = last_color if args.sort else None
                            ok = execute_grab_sequence(
                                rospy,
                                joints_pub,
                                pick_pose,
                                carry_pose,
                                grip_pulse,
                                dur_s,
                                sort_color=sort_color,
                                keep_center=args.keep_center,
                                cmd_pub=cmd_pub,
                                back_m=args.back_off,
                            )
                            if ok:
                                print("GRAB FINISHED (%s garment)" % (last_color or "unknown"), flush=True)
                            break
                    else:
                        settle_hits = 0
                        drive(vx, wz)
                        note = "approach err=(%+.0f,%+.0f) cmd=(%.2f,%.2f)" % (err_x, err_y, vx, wz)
                if (time.time() - t0) > GRAB_TIMEOUT_S and not args.no_drive:
                    raise RuntimeError("grab did not settle within timeout")

            if obstacle_active(DRIVE_SPEED):
                note += " | PAUSED: obstacle"

            w_vis = draw(wrist, g_w, "wrist")
            sx, sy = stop_px
            cv2.rectangle(w_vis, (sx - args.tol_x, sy - args.tol_y), (sx + args.tol_x, sy + args.tol_y), (255, 0, 255), 2)
            cv2.drawMarker(w_vis, (sx, sy), (255, 0, 255), cv2.MARKER_CROSS, 16, 2)
            o_vis = draw_rejects(draw(orb, g_o, "Orbbec [%s]" % phase), orb_rejected)
            vis = np.hstack((o_vis, w_vis))
            cv2.putText(vis, note, (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            vis = cv2.resize(vis, (640, 240), interpolation=cv2.INTER_AREA)
            debug_pub.publish(Image(height=240, width=640, encoding="bgr8", step=640 * 3, data=vis.tobytes()))

            if (time.time() - last_log) > 1.0:
                print("[%s] %s" % (phase, note), flush=True)
                last_log = time.time()

            time.sleep(max(0.0, 0.1 - (time.time() - loop_t)))
    except (RuntimeError, KeyboardInterrupt) as e:
        print("STOPPED: %r" % (e,), flush=True)
    finally:
        if not args.no_drive:
            stop_wheels()
        print("wheels zero", flush=True)


if __name__ == "__main__":
    main()
