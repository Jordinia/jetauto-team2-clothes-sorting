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
WRIST_INTERRUPT_HITS = 2


def _load_team2_modules():
    """Locate and import `team2_garment_pick` and `team2_garment_macro_backup`."""
    here = Path(__file__).resolve()
    candidates = [
        Path("/home/jetauto/team2_ws/scripts"),
        here.parent,
        here.parent.parent,
        here.parent.parent.parent / "scripts",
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


def tf_to_yaw(tf_tuple):
    """Extract planar yaw (rad) from `(tx, ty, tz, qx, qy, qz, qw)`."""
    _, _, _, qx, qy, qz, qw = tf_tuple
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _angle_diff(a, b):
    """Shortest signed angle delta in `[-pi, pi]` radians."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def build_peek_yaw_steps(rel_yaw=None, step_deg=32.0):
    """Build relative yaw increments (rad) covering 360 deg, aiming at `rel_yaw` first if given."""
    step_rad = math.radians(max(10.0, float(step_deg)))
    n_steps = max(1, int(math.ceil((2.0 * math.pi) / step_rad)))
    uniform = (2.0 * math.pi) / float(n_steps)
    if rel_yaw is None:
        return [uniform] * n_steps
    first = _angle_diff(float(rel_yaw), 0.0)
    if abs(first) <= math.radians(15.0):
        return [uniform] * n_steps
    sweep_dir = 1.0 if first >= 0.0 else -1.0
    return [first] + [sweep_dir * uniform] * n_steps


def compute_search_lost_cmd(lost_s, last_bearing=0.0, front_clear=True, all_clear=True):
    """Return `(vx, wz, give_up, label)` for active recovery when Orbbec loses the garment."""
    t = float(lost_s)
    b = float(last_bearing)
    if t < 0.6:
        return 0.0, 0.0, False, "lost pause"
    if t < 2.2:
        if not front_clear:
            return 0.0, 0.0, False, "recover blocked"
        wz = max(-0.20, min(0.20, 0.7 * b)) if abs(b) > 0.08 else 0.0
        return 0.07, wz, False, "recover creep"
    dir_sign = 1.0 if b >= 0.0 else -1.0
    if t < 4.2:
        return 0.0, (0.28 * dir_sign if all_clear else 0.0), False, "recover peek 1"
    if t < 7.2:
        return 0.0, (-0.28 * dir_sign if all_clear else 0.0), False, "recover peek 2"
    if t < 7.5:
        return 0.0, 0.0, False, "lost settle"
    return 0.0, 0.0, True, "lost timeout"


def compute_base_scan_clearances(ranges, angle_min, angle_increment, range_min, lidar_tf, scan_min_m=0.12, scan_max_m=0.32):
    """Project `LaserScan` into `base_footprint` via `lidar_tf`, returning front/back/all clearances and safest open angle."""
    arr = np.asarray(ranges, dtype=np.float32)
    if arr.size == 0:
        return {"all_min_m": 0.0, "front_min_m": None, "back_min_m": 0.40, "best_open_angle": 0.0, "front_hits": 0, "valid_count": 0}
    angles = float(angle_min) + np.arange(arr.size, dtype=np.float32) * float(angle_increment)
    r_min = max(float(range_min), 0.05)
    valid = np.isfinite(arr) & (arr > r_min) & (arr >= 0.12)
    if not np.any(valid):
        return {"all_min_m": 0.0, "front_min_m": None, "back_min_m": 0.40, "best_open_angle": 0.0, "front_hits": 0, "valid_count": 0}

    lx, ly = (float(lidar_tf[0]), float(lidar_tf[1])) if lidar_tf is not None else (0.0, 0.0)
    qx, qy, qz, qw = lidar_tf[3:] if lidar_tf is not None else (0.0, 0.0, 0.0, 1.0)
    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qz * qw)
    r10 = 2.0 * (qx * qy + qz * qw)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
    r_v = arr[valid]
    rx_a = r_v * np.cos(angles[valid])
    ry_a = r_v * np.sin(angles[valid])
    px = lx + r00 * rx_a + r01 * ry_a
    py = ly + r10 * rx_a + r11 * ry_a
    base_ang = np.arctan2(py, px)
    base_dist = np.hypot(px, py)

    front_mask = (np.abs(base_ang) <= math.radians(40.0)) | ((px > 0.05) & (np.abs(py) <= 0.20))
    front_d = base_dist[front_mask]
    front_min_m = float(front_d.min()) if front_d.size else None
    front_hits = int(((front_d >= scan_min_m) & (front_d <= scan_max_m)).sum())

    back_mask = np.abs(base_ang) >= math.radians(115.0)
    back_d = base_dist[back_mask]
    back_min_m = float(back_d.min()) if back_d.size else 0.40

    n_bins = 36
    bin_w = (2.0 * math.pi) / n_bins
    bin_idx = np.clip(((base_ang + math.pi) / bin_w).astype(np.int32), 0, n_bins - 1)
    bins = np.zeros(n_bins, dtype=np.float32)
    for b in range(n_bins):
        m_b = bin_idx == b
        if np.any(m_b):
            bins[b] = min(float(base_dist[m_b].min()), 3.0)
    ext = np.concatenate((bins[-1:], bins, bins[:1]))
    smoothed = (ext[:-2] + ext[1:-1] + ext[2:]) / 3.0
    best_bin = int(np.argmax(smoothed))
    best_open_angle = -math.pi + (best_bin + 0.5) * bin_w
    return {
        "all_min_m": float(base_dist.min()),
        "front_min_m": front_min_m,
        "back_min_m": back_min_m,
        "best_open_angle": float(best_open_angle),
        "front_hits": front_hits,
        "valid_count": int(r_v.size),
    }


def build_arena_mask(grid, resolution, start_rc, wall_margin=0.20):
    """Build boolean mask of free cells inside the arena reachable from `start_rc`, eroded from walls."""
    free = grid == 0
    free_comp = _connected_component_mask(free, start_rc)
    if free_comp is None:
        return None
    if wall_margin <= 0.0:
        return free_comp
    safe_all = _safe_clearance_mask(free, resolution, wall_margin) & free_comp
    seed = start_rc
    if not safe_all[seed]:
        ys, xs = np.where(safe_all)
        if not ys.size:
            return free_comp
        idx = int(np.argmin((ys - start_rc[0]) ** 2 + (xs - start_rc[1]) ** 2))
        seed = (int(ys[idx]), int(xs[idx]))
    comp = _connected_component_mask(safe_all, seed)
    return comp if comp is not None else free_comp


def is_in_arena(arena_mask, origin_x, origin_y, resolution, robot_x, robot_y, robot_yaw, ahead_m, bearing):
    """Return True if projected `(ahead_m, bearing)` lands inside `arena_mask` in `map` frame."""
    if arena_mask is None or ahead_m is None or ahead_m <= 0.0:
        return True
    theta = robot_yaw + bearing
    wx = robot_x + ahead_m * math.cos(theta)
    wy = robot_y + ahead_m * math.sin(theta)
    ix = int(math.floor((wx - origin_x) / resolution))
    iy = int(math.floor((wy - origin_y) / resolution))
    h, w = arena_mask.shape
    if not (0 <= iy < h and 0 <= ix < w):
        return False
    return bool(arena_mask[iy, ix])


def safe_backoff_distance(
    arena_mask, origin_x, origin_y, resolution, robot_x, robot_y, robot_yaw,
    requested_m, rear_chassis_m=0.20, half_width_m=0.12, step_m=0.05,
):
    """Return max safe reverse distance [0..requested_m] keeping rear bumper corners inside `arena_mask`."""
    req = float(requested_m)
    if req <= 0.0:
        return 0.0
    if arena_mask is None:
        return req
    h, w = arena_mask.shape
    c = math.cos(robot_yaw)
    s = math.sin(robot_yaw)
    steps = []
    d = step_m
    while d < req - 1e-6:
        steps.append(d)
        d += step_m
    steps.append(req)
    safe_d = 0.0
    for dist in steps:
        back = dist + rear_chassis_m
        ok = True
        for lat in (-half_width_m, 0.0, half_width_m):
            wx = robot_x - back * c - lat * s
            wy = robot_y - back * s + lat * c
            ix = int(math.floor((wx - origin_x) / resolution))
            iy = int(math.floor((wy - origin_y) / resolution))
            if not (0 <= iy < h and 0 <= ix < w) or not bool(arena_mask[iy, ix]):
                ok = False
                break
        if ok:
            safe_d = dist
        else:
            break
    return round(safe_d, 3)


def is_in_drop_zone(drop_zones, radius_m, robot_x, robot_y, robot_yaw, ahead_m, bearing):
    """Return True if projected `(ahead_m, bearing)` falls within `radius_m` of any dropped garment point."""
    if not drop_zones or ahead_m is None or ahead_m <= 0.0 or radius_m <= 0.0:
        return False
    theta = robot_yaw + bearing
    wx = robot_x + ahead_m * math.cos(theta)
    wy = robot_y + ahead_m * math.sin(theta)
    return any(math.hypot(wx - dx, wy - dy) <= radius_m for dx, dy in drop_zones)


def resolve_post_pick(command, return_after_pick, no_return_after_pick, no_drop, continue_after_pick, stop_after_pick):
    """Resolve `(do_return, do_drop, do_continue)` defaults (`auto` returns, drops at origin, and keeps patrolling)."""
    if command == "auto":
        do_return = not bool(no_return_after_pick)
        do_drop = do_return and (not bool(no_drop))
        do_continue = not bool(stop_after_pick)
    else:
        do_return = bool(return_after_pick) and (not bool(no_return_after_pick))
        do_drop = do_return and (not bool(no_drop))
        do_continue = bool(continue_after_pick) and (not bool(stop_after_pick))
    return do_return, do_drop, do_continue


def choose_pullout_action(front_min_m, back_min_m, all_min_m, best_open_angle, pullout_dist=0.45):
    """Choose safe pull-out motion from LiDAR clearances: forward first, else reverse, else open turn."""
    dist = float(pullout_dist)
    if dist <= 0.0:
        return ("none", 0.0)
    if front_min_m >= 0.55:
        return ("forward", dist)
    if back_min_m >= 0.55:
        return ("reverse", dist)
    if all_min_m >= 0.30:
        return ("turn_then_forward", float(best_open_angle))
    best_clear = max(front_min_m, back_min_m)
    if best_clear >= 0.22:
        step = min(dist, max(0.15, best_clear - 0.20))
        return ("forward" if front_min_m >= back_min_m else "reverse", step)
    return ("none", 0.0)


def select_home_pose(arena_mask, origin_x, origin_y, resolution, fallback_pose):
    """Return `(0, 0, 0)` when origin lies safely inside `arena_mask`, else `fallback_pose`."""
    if arena_mask is None:
        return fallback_pose
    ix = int(math.floor((0.0 - origin_x) / resolution))
    iy = int(math.floor((0.0 - origin_y) / resolution))
    h, w = arena_mask.shape
    if 0 <= iy < h and 0 <= ix < w and bool(arena_mask[iy, ix]):
        return (0.0, 0.0, 0.0)
    return fallback_pose


def waypoint_yaws(points, origin_x, origin_y, resolution):
    """Compute smooth path-tangent yaws pointing from each waypoint toward the next."""
    if not points:
        return []
    yaws = []
    last_yaw = 0.0
    for idx, (iy, ix) in enumerate(points):
        if idx + 1 < len(points):
            ny, nx = points[idx + 1]
            dx = (nx - ix) * resolution
            dy = (ny - iy) * resolution
            if abs(dx) > 1e-6 or abs(dy) > 1e-6:
                last_yaw = math.atan2(dy, dx)
        yaws.append(last_yaw)
    return yaws


class TemporalGarmentGate:
    """Require spatially consistent consecutive Orbbec or wrist detections before interrupting nav."""

    def __init__(self, orb_hits_req=ORBBEC_INTERRUPT_HITS, wri_hits_req=WRIST_INTERRUPT_HITS, max_dx=70.0, max_dy=45.0, miss_grace=0):
        self.orb_hits_req = int(orb_hits_req)
        self.wri_hits_req = int(wri_hits_req)
        self.max_dx = float(max_dx)
        self.max_dy = float(max_dy)
        self.miss_grace = int(miss_grace)
        self.orb_hits = 0
        self.wri_hits = 0
        self._orb_misses = 0
        self.prev_orb = None
        self.last_source = None

    def reset(self):
        self.orb_hits = 0
        self.wri_hits = 0
        self._orb_misses = 0
        self.prev_orb = None
        self.last_source = None

    def update(self, g_o, g_w):
        if g_o is None:
            self._orb_misses += 1
            if self._orb_misses > self.miss_grace:
                self.orb_hits = 0
                self.prev_orb = None
        else:
            self._orb_misses = 0
            if (
                self.prev_orb is not None
                and g_o["color"] == self.prev_orb["color"]
                and abs(g_o["cx"] - self.prev_orb["cx"]) <= self.max_dx
                and abs(g_o["cy"] - self.prev_orb["cy"]) <= self.max_dy
            ):
                self.orb_hits += 1
            else:
                self.orb_hits = 1
            self.prev_orb = g_o

        self.wri_hits = self.wri_hits + 1 if g_w is not None else 0
        if self.wri_hits >= self.wri_hits_req:
            self.last_source = "wrist"
            return True
        if self.orb_hits >= self.orb_hits_req:
            self.last_source = "orbbec"
            return True
        self.last_source = None
        return False


def _frame_token(msg):
    """Return a deduplication token for a ROS message so repeated cached frames are ignored."""
    if msg is None:
        return None
    hdr = getattr(msg, "header", None)
    stamp = getattr(hdr, "stamp", None)
    if stamp is not None and hasattr(stamp, "secs") and hasattr(stamp, "nsecs"):
        return (int(stamp.secs), int(stamp.nsecs), id(msg))
    return id(msg)


class BasketRegistry(object):
    """Track map-frame locations of Light (ID 0) and Dark (ID 1) baskets across static and moved states."""

    def __init__(self, confirm_hits=3, max_jump_m=0.45, pending_timeout_s=5.0):
        self.confirm_hits = int(confirm_hits)
        self.max_jump_m = float(max_jump_m)
        self.pending_timeout_s = float(pending_timeout_s)
        self.baskets = {}
        self._pending = {}
        self._revisions = {}
        self._last_obs_ts = {}
        self._last_frame_tok = {}

    def update_from_detections(self, markers, robot_x, robot_y, robot_yaw, now_ts=None, frame_token=None):
        """Project detected markers into `map` frame, deduplicate frames, and confirm static or moved baskets."""
        if not markers:
            return False, []
        ts = time.monotonic() if now_ts is None else float(now_ts)
        c = math.cos(robot_yaw)
        s = math.sin(robot_yaw)
        changed = False
        events = []

        for m in markers:
            mid = int(m["id"])
            if frame_token is not None and self._last_frame_tok.get(mid) == frame_token:
                continue
            prev_ts = self._last_obs_ts.get(mid)
            if now_ts is not None and prev_ts is not None and ts <= prev_ts:
                continue
            self._last_obs_ts[mid] = ts
            self._last_frame_tok[mid] = frame_token

            xb = m.get("x_base")
            yb = m.get("y_base")
            if xb is None or yb is None or not (math.isfinite(xb) and math.isfinite(yb)):
                continue
            wx = float(robot_x) + float(xb) * c - float(yb) * s
            wy = float(robot_y) + float(xb) * s + float(yb) * c
            color = m.get("color") or ("light" if mid == 0 else "dark")
            # map-frame unit vector the printed marker face points along (camera-relative marker_yaw + pi).
            # ponytail: 10 cm marker PnP yaw flips to its mirror in 10-40% of frames beyond ~1.5 m (IPPE ambiguity,
            # simulated at 0.5 px noise), so only learn it up close; a bigger marker would extend this range
            my = m.get("marker_yaw")
            face = None if my is None or m.get("dist_z", 9.9) > 1.2 else (
                math.cos(robot_yaw + my + math.pi), math.sin(robot_yaw + my + math.pi))

            cur = self.baskets.get(mid)
            if cur is not None and math.hypot(wx - cur["x"], wy - cur["y"]) <= self.max_jump_m:
                cur["x"] = 0.35 * wx + 0.65 * cur["x"]
                cur["y"] = 0.35 * wy + 0.65 * cur["y"]
                if face is not None:
                    fx, fy = cur.get("face") or face
                    cur["face"] = (0.35 * face[0] + 0.65 * fx, 0.35 * face[1] + 0.65 * fy)
                cur["view_x"] = float(robot_x)
                cur["view_y"] = float(robot_y)
                cur["last_seen"] = ts
                cur["hits"] = cur.get("hits", 1) + 1
                self._pending.pop(mid, None)
                changed = True
                continue

            pend = self._pending.get(mid)
            if (
                pend is not None
                and (ts - pend["last_ts"]) <= self.pending_timeout_s
                and math.hypot(wx - pend["x"], wy - pend["y"]) <= self.max_jump_m
            ):
                hits = pend["hits"] + 1
                px = 0.5 * wx + 0.5 * pend["x"]
                py = 0.5 * wy + 0.5 * pend["y"]
            else:
                hits = 1
                px, py = wx, wy
            self._pending[mid] = {
                "x": px, "y": py, "view_x": float(robot_x), "view_y": float(robot_y), "hits": hits, "last_ts": ts,
                "face": face or (pend.get("face") if hits > 1 else None),
            }

            if hits >= self.confirm_hits:
                action = "moved" if cur is not None else "found"
                self.baskets[mid] = {
                    "id": mid,
                    "color": color,
                    "x": px,
                    "y": py,
                    "view_x": float(robot_x),
                    "view_y": float(robot_y),
                    "face": self._pending[mid]["face"],
                    "last_seen": ts,
                    "hits": hits,
                }
                self._pending.pop(mid, None)
                self._revisions[mid] = self._revisions.get(mid, 0) + 1
                changed = True
                events.append("%s ID%d (%s) at (%.2f, %.2f)" % (action, mid, color, px, py))

        return changed, events

    def invalidate(self, marker_id):
        """Drop cached pose for `marker_id` when a basket is moved or missing at its old spot."""
        mid = int(marker_id)
        existed = mid in self.baskets or mid in self._pending
        self.baskets.pop(mid, None)
        self._pending.pop(mid, None)
        if existed:
            self._revisions[mid] = self._revisions.get(mid, 0) + 1
        return existed

    def revision(self, marker_id):
        return self._revisions.get(int(marker_id), 0)

    def is_stale(self, marker_id, now_ts=None, max_age_s=60.0):
        info = self.baskets.get(int(marker_id))
        if info is None:
            return True
        ts = time.monotonic() if now_ts is None else float(now_ts)
        return (ts - float(info.get("last_seen", 0.0))) > float(max_age_s)

    def get(self, marker_id):
        info = self.baskets.get(int(marker_id))
        return dict(info) if info is not None else None

    def is_near_basket(self, wx, wy, radius_m=0.55):
        if radius_m <= 0.0 or not self.baskets:
            return False
        return any(math.hypot(wx - b["x"], wy - b["y"]) <= radius_m for b in self.baskets.values())

    def compute_staging_pose(
        self, marker_id, arena_mask, origin_x, origin_y, resolution, robot_x, robot_y, staging_dist=0.80
    ):
        """Return checked free `(sx, sy, yaw)` in front of basket `marker_id`, or `None` if all candidates are blocked."""
        info = self.baskets.get(int(marker_id))
        if info is None:
            return None
        bx, by = info["x"], info["y"]
        if info.get("face"):  # straight out from the marker face, so the marker is seen head-on at staging
            dx, dy = info["face"]
        else:
            vx, vy = info.get("view_x", robot_x), info.get("view_y", robot_y)
            dx, dy = vx - bx, vy - by
            if math.hypot(dx, dy) < 0.25:
                dx, dy = robot_x - bx, robot_y - by
        base_ang = math.atan2(dy, dx) if math.hypot(dx, dy) >= 1e-3 else 0.0

        h, w = arena_mask.shape if arena_mask is not None else (0, 0)
        for dist in (float(staging_dist), 0.70, 0.95, 0.60, 1.10):
            for deg in (0.0, 15.0, -15.0, 30.0, -30.0, 45.0, -45.0):
                ang = base_ang + math.radians(deg)
                sx = bx + dist * math.cos(ang)
                sy = by + dist * math.sin(ang)
                if arena_mask is None:
                    return (sx, sy, math.atan2(by - sy, bx - sx))
                ix = int(math.floor((sx - origin_x) / resolution))
                iy = int(math.floor((sy - origin_y) / resolution))
                if 0 <= iy < h and 0 <= ix < w and bool(arena_mask[iy, ix]):
                    return (sx, sy, math.atan2(by - sy, bx - sx))

        return None


def _stop_process_tree(proc):
    """Gracefully stop a process group started with start_new_session=True."""
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=15)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=8)
        except Exception:
            pass
    except Exception:
        pass


def _lookup_tf_blocking(tf_edges, tf_lock, rospy, source="map", target="base_footprint", timeout_s=5.0):
    tf_res = None
    tf_end = time.monotonic() + timeout_s
    while tf_res is None and time.monotonic() < tf_end and not rospy.is_shutdown():
        with tf_lock:
            tf_res = _resolve_tf_chain(tf_edges, source, target)
        if tf_res is None:
            time.sleep(0.05)
    return tf_res


def _save_slam_map(prefix):
    subprocess.run(
        ["rosrun", "map_server", "map_saver", "-f", str(prefix), "map:=/map"],
        check=True,
        timeout=30,
    )


def _publish_overlay(
    cv2, debug_pub, Image, orb, wrist, g_o, g_w, orb_title, wri_title, note,
    orb_rej=None, stop_box=None, aruco_markers=None, draw_aruco=None,
):
    """Publish compact 640x240 side-by-side Orbbec + wrist overlay on ~image_result."""
    gp_draw_orb = orb_title[0](orb, g_o, orb_title[1])
    if orb_rej is not None and len(orb_title) > 2 and orb_title[2] is not None:
        orb_title[2](gp_draw_orb, orb_rej)
    if aruco_markers and draw_aruco is not None:
        draw_aruco(gp_draw_orb, aruco_markers)
    w_vis = orb_title[0](wrist, g_w, wri_title)
    if stop_box is not None:
        sx, sy, tol_x, tol_y = stop_box
        cv2.rectangle(w_vis, (sx - tol_x, sy - tol_y), (sx + tol_x, sy + tol_y), (255, 0, 255), 2)
        cv2.drawMarker(w_vis, (sx, sy), (255, 0, 255), cv2.MARKER_CROSS, 16, 2)
    vis = np.hstack((gp_draw_orb, w_vis))
    if note:
        cv2.putText(vis, note[:64], (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 255, 255), 2)
    vis = cv2.resize(vis, (640, 240), interpolation=cv2.INTER_AREA)
    debug_pub.publish(Image(height=240, width=640, encoding="bgr8", step=640 * 3, data=vis.tobytes()))


def _publish_passive_overlay(
    cv2, gp, debug_pub, Image, latest, latest_lock, orb_title, wri_title, note,
    aruco_markers=None,
):
    """Publish passive dual-camera overlay frame without triggering detection."""
    with latest_lock:
        orb_m = latest.get(gp.ORB_RGB)
        wri_m = latest.get(gp.WRIST)
    if orb_m is None or wri_m is None:
        return
    orb = gp.ros_image_to_bgr(orb_m)
    wrist = gp.ros_image_to_bgr(wri_m)
    if orb is None or wrist is None:
        return
    _publish_overlay(
        cv2, debug_pub, Image, orb, wrist, None, None,
        (gp.draw, orb_title), wri_title, note,
        aruco_markers=aruco_markers, draw_aruco=gp.draw_aruco_markers,
    )


def _publish_basket_markers(baskets_pub, rospy, basket_reg, staging_pose=None):
    """Publish RViz MarkerArray showing Light (ID 0), Dark (ID 1), and optional staging target."""
    if baskets_pub is None or basket_reg is None:
        return
    from visualization_msgs.msg import Marker, MarkerArray

    now = rospy.Time.now()
    arr = MarkerArray()
    for mid in (0, 1):
        info = basket_reg.get(mid)
        cube = Marker()
        cube.header.frame_id = "map"
        cube.header.stamp = now
        cube.ns = "baskets"
        cube.id = mid
        cube.type = Marker.CUBE
        cube.pose.orientation.w = 1.0

        txt = Marker()
        txt.header.frame_id = "map"
        txt.header.stamp = now
        txt.ns = "basket_labels"
        txt.id = mid
        txt.type = Marker.TEXT_VIEW_FACING
        txt.pose.orientation.w = 1.0

        if info is not None:
            cube.action = Marker.ADD
            cube.pose.position.x = info["x"]
            cube.pose.position.y = info["y"]
            cube.pose.position.z = 0.075
            cube.scale.x = 0.30
            cube.scale.y = 0.30
            cube.scale.z = 0.15
            if mid == 0:
                cube.color.r, cube.color.g, cube.color.b, cube.color.a = (1.0, 0.92, 0.20, 0.90)
                label = "LIGHT (ID 0)"
            else:
                cube.color.r, cube.color.g, cube.color.b, cube.color.a = (0.20, 0.55, 1.00, 0.90)
                label = "DARK (ID 1)"

            txt.action = Marker.ADD
            txt.pose.position.x = info["x"]
            txt.pose.position.y = info["y"]
            txt.pose.position.z = 0.48
            txt.scale.z = 0.14
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = (1.0, 1.0, 1.0, 0.95)
            txt.text = label
        else:
            cube.action = Marker.DELETE
            txt.action = Marker.DELETE

        arr.markers.append(cube)
        arr.markers.append(txt)

    stg = Marker()
    stg.header.frame_id = "map"
    stg.header.stamp = now
    stg.ns = "basket_staging"
    stg.id = 10
    stg.type = Marker.SPHERE
    stg.pose.orientation.w = 1.0
    if staging_pose is not None:
        stg.action = Marker.ADD
        stg.pose.position.x = float(staging_pose[0])
        stg.pose.position.y = float(staging_pose[1])
        stg.pose.position.z = 0.08
        stg.scale.x = stg.scale.y = stg.scale.z = 0.16
        stg.color.r, stg.color.g, stg.color.b, stg.color.a = (0.10, 1.00, 0.30, 0.85)
    else:
        stg.action = Marker.DELETE
    arr.markers.append(stg)
    baskets_pub.publish(arr)


def _scan_and_update_baskets(
    args, gp, latest, latest_lock, cam_info_ctx, tf_edges, tf_lock, basket_reg, baskets_pub, rospy,
    latest_ts=None,
):
    """Run passive ArUco scan on fresh Orbbec frame, update BasketRegistry + RViz2, return markers."""
    if basket_reg is None or args.no_pick:
        return []
    now_m = time.monotonic()
    with latest_lock:
        orb_m = latest.get(gp.ORB_RGB)
        dep_m = latest.get(gp.ORB_DEPTH)
        orb_age = (now_m - latest_ts.get(gp.ORB_RGB, now_m)) if latest_ts is not None else 0.0
        dep_age = (now_m - latest_ts.get(gp.ORB_DEPTH, now_m)) if latest_ts is not None else 0.0
    if orb_m is None or (latest_ts is not None and orb_age > 1.5):
        return []
    orb = gp.ros_image_to_bgr(orb_m)
    if orb is None:
        return []
    depth = gp.ros_depth_to_m(dep_m) if (dep_m is not None and dep_age <= 1.5) else None
    markers = gp.detect_aruco_markers(
        orb, depth, camera_k=cam_info_ctx.get("K"), dist_coeffs=cam_info_ctx.get("D"),
        marker_size_m=args.marker_size, target_ids=(0, 1),
    )
    if markers:
        with tf_lock:
            tf_cur = _resolve_tf_chain(tf_edges, "map", "base_footprint")
        if tf_cur is not None:
            changed, events = basket_reg.update_from_detections(
                markers, tf_cur[0], tf_cur[1], tf_to_yaw(tf_cur),
                now_ts=now_m, frame_token=_frame_token(orb_m),
            )
            for ev in events:
                print("[BASKET] %s" % ev, flush=True)
            if changed:
                _publish_basket_markers(baskets_pub, rospy, basket_reg)
    return markers


def _move_to_pose(client, MoveBaseGoal, GoalStatus, rospy, x, y, yaw, timeout_s, scan_time=None, on_tick=None, stop_if=None):
    """Navigate with move_base to `(x, y, yaw)` in map frame; return True on success."""
    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = "map"
    goal.target_pose.header.stamp = rospy.Time.now()
    goal.target_pose.pose.position.x = float(x)
    goal.target_pose.pose.position.y = float(y)
    goal.target_pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
    goal.target_pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
    client.send_goal(goal)
    deadline = time.monotonic() + float(timeout_s)
    while not client.wait_for_result(rospy.Duration(0.25)):
        if rospy.is_shutdown():
            client.cancel_goal()
            return False
        if scan_time is not None and scan_time[0] > 0.0 and (time.monotonic() - scan_time[0]) > 4.0:
            client.cancel_goal()
            raise RuntimeError("LiDAR data stale during return transit")
        if on_tick is not None:
            on_tick()
        if stop_if is not None and stop_if():
            client.cancel_goal()
            client.wait_for_result(rospy.Duration(2.0))
            return False
        if time.monotonic() > deadline:
            client.cancel_goal()
            client.wait_for_result(rospy.Duration(2.0))
            return False
    return client.get_state() == GoalStatus.SUCCEEDED


def _run_approach_and_pick(
    args, gp, gmb, rospy, latest, latest_lock, joints_pub, cmd_pub, debug_pub, state,
    wrist_floor_lab, Image, Twist, orb_floor_lab=None, arena_ctx=None, search_timeout=None,
    drop_zones=None, start_phase="search",
    cam_info_ctx=None, basket_reg=None, baskets_pub=None, latest_ts=None, tf_edges=None, tf_lock=None,
):
    """Take exclusive cmd_vel ownership after move_base stops and execute garment pick."""
    import cv2

    stop_px = (
        tuple(int(v.strip()) for v in args.stop_pixel.split(","))
        if args.stop_pixel
        else gp.DEFAULT_STOP_PIXELS[args.pick_reach]
    )
    grip_pulse = gp.clamp(args.grip, gp.GRIPPER_MIN, gp.GRIPPER_MAX)
    pick_pose = gp.PICK_POSES[args.pick_reach]
    carry_pose = gp.CARRY_POSES["high"]
    max_search_s = float(search_timeout) if search_timeout is not None else gp.SEARCH_TIMEOUT_S

    def stop_wheels():
        for _ in range(5):
            cmd_pub.publish(Twist())
            time.sleep(0.03)

    def obstacle_active(vx, allow_near_depth=True):
        scan_fresh = (time.time() - state["scan_ts"]) < gp.SCAN_STALE_S
        if allow_near_depth or not scan_fresh:
            if state["near"] > gp.NEAR_PIXELS and vx > 0.0:
                return True
        if scan_fresh and state["scan_blocked"] and vx > 0.0:
            return True
        return False

    def drive(vx=0.0, wz=0.0, vy=0.0, allow_near_depth=True):
        if args.no_drive_pick:
            return True
        t = Twist()
        if obstacle_active(vx, allow_near_depth=allow_near_depth):
            cmd_pub.publish(t)
            return False
        t.linear.x = float(vx)
        if hasattr(t.linear, "y"):
            t.linear.y = float(vy)
        t.angular.z = float(wz)
        cmd_pub.publish(t)
        return True

    stop_wheels()
    phase = start_phase if start_phase in ("search", "grab") else "search"
    t0 = time.time()
    last_log = 0.0
    last_orb = None
    wrist_hits = gp.WRIST_HITS if phase == "grab" else 0
    settle_hits = 0
    wrist_lost = 0
    last_color = None
    last_bsk_scan = 0.0
    last_wrist_tok = None
    prev_err_x = 0.0
    prev_err_y = 0.0
    flip_scale = 1.0
    stiction_scale = 1.0
    pulsed_last = False
    wait_until = 0.0
    search_lost_t0 = None
    last_bearing = 0.0
    last_orb_tok = None
    prev_orb_bearing = None
    ema_cx = None
    ema_cy = None

    while not rospy.is_shutdown():
        loop_t = time.time()
        if basket_reg is not None and cam_info_ctx is not None and tf_edges is not None and tf_lock is not None and (loop_t - last_bsk_scan) >= 0.35:
            _scan_and_update_baskets(
                args, gp, latest, latest_lock, cam_info_ctx, tf_edges, tf_lock,
                basket_reg, baskets_pub, rospy, latest_ts=latest_ts,
            )
            last_bsk_scan = loop_t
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
        g_w = gp.find_wrist(
            wrist, floor_lab=wrist_floor_lab, min_y=gp.WRIST_MIN_Y,
            lock_color=(last_color if phase == "grab" else None),
            allow_yolo_fallback=False,
        )
        if g_w is not None and tf_edges is not None and tf_lock is not None:
            with tf_lock:
                tf_cur_w = _resolve_tf_chain(tf_edges, "map", "base_footprint")
            if tf_cur_w is not None:
                ryaw_w = tf_to_yaw(tf_cur_w)
                wx = tf_cur_w[0] + 0.25 * math.cos(ryaw_w)
                wy = tf_cur_w[1] + 0.25 * math.sin(ryaw_w)
                if drop_zones is not None and any(math.hypot(wx - dx, wy - dy) <= drop_zones[1] for dx, dy in drop_zones[0]):
                    g_w = None
                elif basket_reg is not None and basket_reg.is_near_basket(wx, wy, radius_m=getattr(args, "basket_exclude_radius", 0.55)):
                    g_w = None
        if g_w is not None:
            last_color = g_w["color"]
            search_lost_t0 = None
        wrist_hits = wrist_hits + 1 if g_w is not None else 0
        g_o = None
        orb_rej = []
        note = ""

        if phase == "search":
            if wrist_hits >= gp.WRIST_HITS:
                drive(0.0, 0.0)
                phase = "grab"
                t0 = time.time()
                settle_hits = 0
                wrist_lost = 0
                last_wrist_tok = None
                prev_err_x = 0.0
                prev_err_y = 0.0
                flip_scale = 1.0
                stiction_scale = 1.0
                pulsed_last = False
                wait_until = 0.0
                ema_cx = None
                ema_cy = None
            else:
                g_o, orb_rej = gp.find_orbbec(orb, depth, floor_lab=orb_floor_lab, edge_margin=6, return_debug=True)
                if g_o is not None and arena_ctx is not None and g_o.get("ahead_m") is not None:
                    a_mask, ox, oy, a_res, tf_edges, tf_lock = arena_ctx
                    with tf_lock:
                        tf_cur = _resolve_tf_chain(tf_edges, "map", "base_footprint")
                    if tf_cur is not None:
                        ryaw = tf_to_yaw(tf_cur)
                        if not is_in_arena(a_mask, ox, oy, a_res, tf_cur[0], tf_cur[1], ryaw, g_o["ahead_m"], g_o["bearing"]):
                            orb_rej.append((g_o["box"], "out-map"))
                            g_o = None
                        elif drop_zones is not None and is_in_drop_zone(
                            drop_zones[0], drop_zones[1], tf_cur[0], tf_cur[1], ryaw, g_o["ahead_m"], g_o["bearing"]
                        ):
                            orb_rej.append((g_o["box"], "drop-zone"))
                            g_o = None
                        elif basket_reg is not None:
                            theta_o = ryaw + g_o["bearing"]
                            ox_w = tf_cur[0] + g_o["ahead_m"] * math.cos(theta_o)
                            oy_w = tf_cur[1] + g_o["ahead_m"] * math.sin(theta_o)
                            if basket_reg.is_near_basket(ox_w, oy_w, radius_m=getattr(args, "basket_exclude_radius", 0.55)):
                                orb_rej.append((g_o["box"], "basket"))
                                g_o = None
                if g_o is not None:
                    b = g_o["bearing"]
                    o_tok = _frame_token(orb_m)
                    last_bearing = float(b)
                    search_lost_t0 = None
                    last_orb = (g_o, time.time())
                    orb_cmd_fn = getattr(gp, "compute_orbbec_approach_cmd", None)
                    if orb_cmd_fn is not None:
                        ovx, owz = orb_cmd_fn(b, prev_bearing=prev_orb_bearing)
                        drive(ovx, owz)
                    elif abs(b) > gp.TURN_FIRST:
                        drive(0.0, math.copysign(max(0.18, min(0.40, 1.5 * abs(b))), b))
                    else:
                        drive(gp.DRIVE_SPEED, 1.5 * b)
                    if last_orb_tok is None or o_tok != last_orb_tok:
                        prev_orb_bearing = float(b)
                        last_orb_tok = o_tok
                    note = "approach orbbec bearing=%+.0f deg" % math.degrees(b)
                elif (
                    last_orb
                    and (
                        (last_orb[0]["box"][1] + last_orb[0]["box"][3]) >= gp.ORB_ROBOT_BOX[1] - 45
                        or (last_orb[0].get("ahead_m") is not None and last_orb[0]["ahead_m"] <= 0.95)
                    )
                    and (time.time() - last_orb[1]) < gp.BLIND_S
                ):
                    search_lost_t0 = None
                    dt_blind = time.time() - last_orb[1]
                    wz_blind = max(-0.22, min(0.22, 0.8 * last_bearing)) if dt_blind < 1.5 else 0.0
                    drive(gp.BLIND_SPEED, wz_blind)
                    note = "creeping below Orbbec view"
                else:
                    if search_lost_t0 is None:
                        search_lost_t0 = time.monotonic()
                    lost_s = time.monotonic() - search_lost_t0
                    front_clear = not obstacle_active(0.07)
                    all_clear = float(state.get("all_min_m", 0.0)) >= 0.22
                    rvx, rwz, give_up, rlbl = compute_search_lost_cmd(
                        lost_s, last_bearing=last_bearing, front_clear=front_clear, all_clear=all_clear
                    )
                    if give_up and not args.no_drive_pick:
                        stop_wheels()
                        return False, None
                    drive(rvx, rwz)
                    note = "%s (%.1fs)" % (rlbl, lost_s)
                if (time.time() - t0) > max_search_s and not args.no_drive_pick:
                    stop_wheels()
                    return False, None
        else:
            w_tok = _frame_token(wri_m)
            now_m = time.monotonic()
            if now_m < wait_until or (last_wrist_tok is not None and w_tok == last_wrist_tok):
                drive(0.0, 0.0)
                note = "wrist settling..."
            else:
                last_wrist_tok = w_tok
                if g_w is None:
                    settle_hits = 0
                    ema_cx = None
                    ema_cy = None
                    wrist_lost += 1
                    back_ok = state.get("back_min_m", 99.0) >= 0.30
                    if back_ok and arena_ctx is not None:
                        a_mask, ox, oy, a_res, tf_e, tf_l = arena_ctx
                        with tf_l:
                            tf_b = _resolve_tf_chain(tf_e, "map", "base_footprint")
                        if tf_b is not None:
                            back_ok = safe_backoff_distance(
                                a_mask, ox, oy, a_res, tf_b[0], tf_b[1], tf_to_yaw(tf_b), 0.15
                            ) >= 0.10
                    if start_phase == "grab" and wrist_lost <= 3 and back_ok and not args.no_drive_pick:
                        drive(-0.08, 0.0)
                        note = "wrist peek back (%d/3)" % wrist_lost
                    else:
                        drive(0.0, 0.0)
                        note = "wrist lost (%d/%d)" % (wrist_lost, gp.WRIST_LOST_LIMIT)
                    if wrist_lost >= gp.WRIST_LOST_LIMIT:
                        stop_wheels()
                        return False, None
                else:
                    wrist_lost = 0
                    raw_cx, raw_cy = float(g_w["cx"]), float(g_w["cy"])
                    if ema_cx is None or math.hypot(raw_cx - ema_cx, raw_cy - ema_cy) > 90.0:
                        ema_cx, ema_cy = raw_cx, raw_cy
                    else:
                        ema_cx = 0.55 * raw_cx + 0.45 * ema_cx
                        ema_cy = 0.55 * raw_cy + 0.45 * ema_cy
                    eff_tol_x = args.tol_x + (6 if settle_hits > 0 else 0)
                    eff_tol_y = args.tol_y + (6 if settle_hits > 0 else 0)
                    vx, wz, settled = gp.compute_wrist_approach_cmd(
                        ema_cx, ema_cy, stop_px[0], stop_px[1], eff_tol_x, eff_tol_y
                    )
                    err_x = ema_cx - stop_px[0]
                    err_y = ema_cy - stop_px[1]
                    if settled:
                        settle_hits += 1
                        stiction_scale = 1.0
                        pulsed_last = False
                        drive(0.0, 0.0, allow_near_depth=False)
                        note = "settled (%+.0f,%+.0f) %d/%d" % (err_x, err_y, settle_hits, gp.SETTLE_HITS)
                        if not args.no_drive_pick and settle_hits >= gp.SETTLE_HITS:
                            stop_wheels()
                            verify_fn = getattr(gp, "verify_garment_color_pre_pick", None)
                            if verify_fn is not None:
                                def _get_wrist_bgr_pick():
                                    with latest_lock:
                                        w_cur = latest.get(gp.WRIST)
                                    return None if w_cur is None else gp.ros_image_to_bgr(w_cur)
                                last_color = verify_fn(
                                    wrist, g_w, current_exp=getattr(args, "_locked_wrist_exp", gp.WRIST_EXPOSURE),
                                    get_bgr=_get_wrist_bgr_pick,
                                ) or last_color
                            if args.pick_mode == "macro-t":
                                ok_m = gmb.macro_take_and_carry_right(rospy, joints_pub, grip_pulse, 2)
                                return bool(ok_m), (last_color if ok_m else None)
                            back_m = float(args.back_off)
                            if back_m > 0.0:
                                if arena_ctx is not None:
                                    a_mask, ox, oy, a_res, tf_edges, tf_lock = arena_ctx
                                    with tf_lock:
                                        tf_cur = _resolve_tf_chain(tf_edges, "map", "base_footprint")
                                    if tf_cur is not None:
                                        back_m = safe_backoff_distance(
                                            a_mask, ox, oy, a_res, tf_cur[0], tf_cur[1], tf_to_yaw(tf_cur), back_m
                                        )
                                    else:
                                        back_m = min(back_m, max(0.0, float(state.get("back_min_m", 0.40)) - 0.25))
                                else:
                                    back_m = min(back_m, max(0.0, float(state.get("back_min_m", 0.40)) - 0.25))
                                print("[PICK:grab] Post-grip back-off=%.2fm (requested=%.2fm)" % (back_m, args.back_off), flush=True)
                            ok_g = gp.execute_grab_sequence(
                                rospy, joints_pub, pick_pose, carry_pose, grip_pulse, 2,
                                sort_color=last_color, cmd_pub=cmd_pub, back_m=back_m,
                            )
                            return bool(ok_g), (last_color if ok_g else None)
                        if args.no_drive_pick and settle_hits >= gp.SETTLE_HITS:
                            print("[NO-DRIVE-PICK] Settled cleanly inside stop box.", flush=True)
                            return False, None
                    else:
                        settle_hits = 0
                        vy = 0.0
                        vy_fn = getattr(gp, "compute_wrist_approach_mecanum_vy", None)
                        if vy_fn is not None and float(state.get("all_min_m", 0.0)) >= 0.30:
                            vy_cand = float(vy_fn(stop_px[0] - ema_cx, eff_tol_x))
                            if abs(vy_cand) > 0.0:
                                vy = vy_cand
                                wz = 0.0
                        if pulsed_last:
                            moved_px = math.hypot(err_x - prev_err_x, err_y - prev_err_y)
                            if moved_px < 5.0 and not obstacle_active(vx, allow_near_depth=False):
                                stiction_scale = min(1.8, stiction_scale * 1.25)
                            elif moved_px >= 5.0:
                                stiction_scale = 1.0
                        if (prev_err_x * err_x < 0.0 and abs(prev_err_x) > args.tol_x) or (
                            prev_err_y * err_y < 0.0 and abs(prev_err_y) > args.tol_y
                        ):
                            flip_scale = max(0.45, flip_scale * 0.65)
                        else:
                            flip_scale = min(1.0, flip_scale * 1.15)
                        prev_err_x, prev_err_y = err_x, err_y
                        pulse_fn = getattr(gp, "compute_wrist_fine_pulse", None)
                        use_pulse, pulse_s, settle_s = (
                            pulse_fn(err_x, err_y, args.tol_x, args.tol_y, flip_scale=flip_scale * stiction_scale)
                            if pulse_fn is not None
                            else (False, 0.0, 0.0)
                        )
                        if use_pulse and not args.no_drive_pick:
                            p_end = time.monotonic() + pulse_s
                            blocked_pulse = False
                            while time.monotonic() < p_end and not rospy.is_shutdown():
                                if not drive(vx, wz, vy=vy, allow_near_depth=False):
                                    blocked_pulse = True
                                    break
                                time.sleep(0.03)
                            for _ in range(3):
                                cmd_pub.publish(Twist())
                                time.sleep(0.02)
                            pulsed_last = not blocked_pulse
                            wait_until = time.monotonic() + settle_s
                            with latest_lock:
                                cur_wri_m = latest.get(gp.WRIST)
                            if cur_wri_m is not None:
                                last_wrist_tok = _frame_token(cur_wri_m)
                            note = "wrist pulse %.0fms err=(%+.0f,%+.0f)%s" % (
                                pulse_s * 1000.0, err_x, err_y, " [WALL BLOCKED]" if blocked_pulse else "",
                            )
                        else:
                            pulsed_last = False
                            ok_drv = drive(vx, wz, vy=vy, allow_near_depth=False)
                            note = "wrist approach err=(%+.0f,%+.0f)%s" % (
                                err_x, err_y, "" if ok_drv else " [WALL BLOCKED]",
                            )
            if (time.time() - t0) > gp.GRAB_TIMEOUT_S and not args.no_drive_pick:
                stop_wheels()
                return False, None

        sx, sy = stop_px
        _publish_overlay(
            cv2, debug_pub, Image, orb, wrist, g_o, g_w,
            (gp.draw, "Orbbec [pick]", gp.draw_rejects), "wrist [pick]", note,
            orb_rej=orb_rej, stop_box=(sx, sy, args.tol_x, args.tol_y),
        )

        if (time.time() - last_log) > 1.0:
            print("[PICK:%s] %s" % (phase, note), flush=True)
            last_log = time.time()
        time.sleep(max(0.0, 0.1 - (time.time() - loop_t)))

    stop_wheels()
    return False, None


def _safe_make_plan(plan_srv, client, rospy, start, target_pose, tol=0.0):
    """Call `/move_base/make_plan` safely; cancel active nav on busy-state error and retry once."""
    if plan_srv is None:
        return []
    for attempt in range(2):
        try:
            return plan_srv(start, target_pose, tol).plan.poses
        except Exception as exc:
            if attempt == 0 and client is not None:
                client.cancel_all_goals()
                client.wait_for_result(rospy.Duration(2.0))
                time.sleep(0.3)
                continue
            print("[NAV] make_plan failed (%s); skipping waypoint" % exc, flush=True)
            return []
    return []


def _deliver_to_basket(
    args, gp, gmb, rospy, cv2, client, plan_srv, MoveBaseGoal, GoalStatus, PoseStamped, Image, Twist,
    picked_color, points, yaws, nav_ctx, joints_pub, cmd_pub, debug_pub, latest, latest_lock, state, scan_time,
    tf_edges, tf_lock, cam_info_ctx, basket_reg, baskets_pub, latest_ts=None,
):
    """Find matching ArUco basket (cached or by live search), dock cleanly in front, and release garment."""
    color = picked_color if picked_color in gp.BASKET_ID_MAP else "light"
    target_id = gp.BASKET_ID_MAP[color]
    grip_pulse = gp.clamp(args.grip, gp.GRIPPER_MIN, gp.GRIPPER_MAX)

    def stop_wheels():
        for _ in range(5):
            cmd_pub.publish(Twist())
            time.sleep(0.03)

    def scan_tick(stage, note_text, publish_img=True):
        now_m = time.monotonic()
        with latest_lock:
            orb_m = latest.get(gp.ORB_RGB)
            dep_m = latest.get(gp.ORB_DEPTH)
            wri_m = latest.get(gp.WRIST)
            orb_age = (now_m - latest_ts.get(gp.ORB_RGB, now_m)) if latest_ts is not None else 0.0
            dep_age = (now_m - latest_ts.get(gp.ORB_DEPTH, now_m)) if latest_ts is not None else 0.0
        if orb_m is None or (latest_ts is not None and orb_age > 1.5):
            return [], None
        tok = _frame_token(orb_m)
        orb = gp.ros_image_to_bgr(orb_m)
        if orb is None:
            return [], None
        depth = gp.ros_depth_to_m(dep_m) if (dep_m is not None and dep_age <= 1.5) else None
        markers = gp.detect_aruco_markers(
            orb, depth, camera_k=cam_info_ctx.get("K"), dist_coeffs=cam_info_ctx.get("D"),
            marker_size_m=args.marker_size, target_ids=(0, 1),
        )
        if markers:
            with tf_lock:
                tf_cur = _resolve_tf_chain(tf_edges, "map", "base_footprint")
            if tf_cur is not None:
                changed, events = basket_reg.update_from_detections(
                    markers, tf_cur[0], tf_cur[1], tf_to_yaw(tf_cur), now_ts=now_m, frame_token=tok,
                )
                for ev in events:
                    print("[BASKET] %s" % ev, flush=True)
                if changed:
                    _publish_basket_markers(baskets_pub, rospy, basket_reg)
        if publish_img and wri_m is not None:
            wrist = gp.ros_image_to_bgr(wri_m)
            if wrist is not None:
                _publish_overlay(
                    cv2, debug_pub, Image, orb, wrist, None, None,
                    (gp.draw, "Orbbec [%s]" % stage), "wrist [%s]" % stage, note_text,
                    aruco_markers=markers, draw_aruco=gp.draw_aruco_markers,
                )
        return markers, tok

    def find_target(markers):
        for m in markers:
            if m["id"] == target_id:
                return m
        return None

    def scan_is_fresh():
        return scan_time[0] > 0.0 and (time.monotonic() - scan_time[0]) <= 3.5

    def reverse_is_clear():
        if not scan_is_fresh():
            return False
        if float(state.get("back_min_m", 0.0)) < 0.28:
            return False
        if nav_ctx.get("arena_mask") is not None:
            with tf_lock:
                tf_cur = _resolve_tf_chain(tf_edges, "map", "base_footprint")
            if tf_cur is not None:
                d_safe = safe_backoff_distance(
                    nav_ctx["arena_mask"], nav_ctx["x0"], nav_ctx["y0"], nav_ctx["res"],
                    tf_cur[0], tf_cur[1], tf_to_yaw(tf_cur), 0.10,
                )
                if d_safe < 0.05:
                    return False
        return True

    def turn_is_clear():
        return scan_is_fresh() and float(state.get("all_min_m", 0.0)) >= 0.22

    def cancel_nav_and_stop():
        if client is not None:
            client.cancel_all_goals()
            client.wait_for_result(rospy.Duration(3.0))
        stop_wheels()

    def align_and_check_dock():
        stop_wheels()
        t_dock0 = time.monotonic()
        settle_hits = 0
        lost_hits = 0
        stale_hits = 0
        blocked_hits = 0
        oblique_hits = 0
        strafe_hits = 0
        last_dock_tok = None
        last_log = 0.0
        max_yaw_rad = math.radians(getattr(args, "basket_max_yaw_deg", 35.0))
        strafe_fn = getattr(gp, "compute_basket_strafe_vy", None)

        while not rospy.is_shutdown():
            loop_t = time.monotonic()
            if not scan_is_fresh():
                stop_wheels()
                raise RuntimeError("LiDAR data stale during basket docking")
            markers, tok = scan_tick("dock", "docking ID%d (%s)" % (target_id, color), publish_img=False)
            if tok is None or tok == last_dock_tok:
                stale_hits += 1
                settle_hits = 0
                cmd_pub.publish(Twist())
                if stale_hits >= 15:
                    stop_wheels()
                    return False
                time.sleep(max(0.0, 0.1 - (time.monotonic() - loop_t)))
                continue

            last_dock_tok = tok
            stale_hits = 0
            tm_det = find_target(markers)
            with latest_lock:
                orb_m = latest.get(gp.ORB_RGB)
                wri_m = latest.get(gp.WRIST)
            orb = None if orb_m is None else gp.ros_image_to_bgr(orb_m)
            wrist = None if wri_m is None else gp.ros_image_to_bgr(wri_m)

            if tm_det is None:
                lost_hits += 1
                settle_hits = 0
                cmd_pub.publish(Twist())
                note = "lost ID%d during dock (%d/10)" % (target_id, lost_hits)
                if orb is not None and wrist is not None:
                    _publish_overlay(
                        cv2, debug_pub, Image, orb, wrist, None, None,
                        (gp.draw, "Orbbec [dock]"), "wrist [dock]", note,
                        aruco_markers=markers, draw_aruco=gp.draw_aruco_markers,
                    )
                if lost_hits >= 10:
                    stop_wheels()
                    return False
            else:
                lost_hits = 0
                vx, wz, settled = gp.compute_basket_approach_cmd(
                    tm_det["cx"], tm_det["dist_z"], stop_dist_m=args.basket_stop_dist,
                    marker_yaw=tm_det.get("marker_yaw"), max_yaw_rad=max_yaw_rad,
                )
                vy = 0.0
                if (
                    strafe_fn is not None
                    and strafe_hits < 15
                    and abs(320.0 - tm_det["cx"]) <= 65.0
                    and float(state.get("all_min_m", 0.0)) >= 0.30
                ):
                    vy_cand = float(strafe_fn(tm_det.get("marker_yaw")))
                    if abs(vy_cand) > 0.0:
                        vy = vy_cand
                        settled = False
                        strafe_hits += 1
                blocked = False
                front_min = float(state.get("front_min_m", 0.0))
                if vx > 0.0 and front_min < args.basket_front_stop:
                    vx = 0.0
                    settled = False
                    blocked = True
                if vx < 0.0 and not reverse_is_clear():
                    vx = 0.0
                    settled = False
                    blocked = True
                if (abs(wz) > 0.0 or abs(vy) > 0.0) and float(state.get("all_min_m", 0.0)) < 0.26:
                    wz = 0.0
                    vy = 0.0
                    settled = False
                    blocked = True

                if blocked and vx == 0.0 and wz == 0.0 and vy == 0.0:
                    blocked_hits += 1
                    oblique_hits = 0
                    settle_hits = 0
                    cmd_pub.publish(Twist())
                    note = "dock blocked ID%d front=%.2fm back=%.2fm (%d/30)" % (
                        target_id, front_min, float(state.get("back_min_m", 0.0)), blocked_hits
                    )
                    if orb is not None and wrist is not None:
                        _publish_overlay(
                            cv2, debug_pub, Image, orb, wrist, None, None,
                            (gp.draw, "Orbbec [dock]"), "wrist [dock]", note,
                            aruco_markers=markers, draw_aruco=gp.draw_aruco_markers,
                        )
                    if blocked_hits >= 30:
                        stop_wheels()
                        return False
                elif settled:
                    blocked_hits = 0
                    oblique_hits = 0
                    settle_hits += 1
                    cmd_pub.publish(Twist())
                    note = "dock settled ID%d z=%.2f/%.2fm %d/%d" % (
                        target_id, tm_det["dist_z"], args.basket_stop_dist, settle_hits, gp.BASKET_SETTLE_HITS
                    )
                    if orb is not None and wrist is not None:
                        _publish_overlay(
                            cv2, debug_pub, Image, orb, wrist, None, None,
                            (gp.draw, "Orbbec [dock]"), "wrist [dock]", note,
                            aruco_markers=markers, draw_aruco=gp.draw_aruco_markers,
                        )
                    if settle_hits >= gp.BASKET_SETTLE_HITS:
                        stop_wheels()
                        return True
                elif vx == 0.0 and wz == 0.0 and vy == 0.0:
                    blocked_hits = 0
                    oblique_hits += 1
                    settle_hits = 0
                    cmd_pub.publish(Twist())
                    yaw_deg = math.degrees(abs(tm_det.get("marker_yaw") or 0.0))
                    note = "dock oblique ID%d yaw=%.0fdeg>%.0fdeg (%d/10)" % (
                        target_id, yaw_deg, math.degrees(max_yaw_rad), oblique_hits
                    )
                    if orb is not None and wrist is not None:
                        _publish_overlay(
                            cv2, debug_pub, Image, orb, wrist, None, None,
                            (gp.draw, "Orbbec [dock]"), "wrist [dock]", note,
                            aruco_markers=markers, draw_aruco=gp.draw_aruco_markers,
                        )
                    if oblique_hits >= 10:
                        stop_wheels()
                        return False
                else:
                    blocked_hits = 0
                    oblique_hits = 0
                    settle_hits = 0
                    if not args.no_drive_pick:
                        tw = Twist()
                        tw.linear.x = vx
                        if hasattr(tw.linear, "y"):
                            tw.linear.y = vy
                        tw.angular.z = wz
                        cmd_pub.publish(tw)
                    yaw_str = (" yaw=%.0fdeg" % math.degrees(tm_det["marker_yaw"])) if tm_det.get("marker_yaw") is not None else ""
                    note = "dock ID%d z=%.2f->%.2fm cx=%.0f%s (%s)" % (
                        target_id, tm_det["dist_z"], args.basket_stop_dist, tm_det["cx"], yaw_str, tm_det["range_src"]
                    )
                    if orb is not None and wrist is not None:
                        _publish_overlay(
                            cv2, debug_pub, Image, orb, wrist, None, None,
                            (gp.draw, "Orbbec [dock]"), "wrist [dock]", note,
                            aruco_markers=markers, draw_aruco=gp.draw_aruco_markers,
                        )
            if (time.monotonic() - last_log) >= 1.0:
                print("[BASKET-DOCK] " + note, flush=True)
                last_log = time.monotonic()
            if (time.monotonic() - t_dock0) > 45.0:
                stop_wheels()
                return False
            time.sleep(max(0.0, 0.1 - (time.monotonic() - loop_t)))
        stop_wheels()
        return False

    def drop_and_clear():
        scan_tick("drop", "dropping %s garment into ID%d" % (color, target_id))
        ok_drop = gp.execute_drop_sequence(
            rospy, joints_pub, gp.DROP_POSES[args.drop_preset], grip_pulse, 2, return_pose=gmb.POSE_OBSERVE_WRIST
        )
        if not ok_drop:
            stop_wheels()
            _publish_basket_markers(baskets_pub, rospy, basket_reg, staging_pose=None)
            return False
        with tf_lock:
            tf_end = _resolve_tf_chain(tf_edges, "map", "base_footprint")
        back_clear = 0.25
        if tf_end is not None and nav_ctx.get("arena_mask") is not None:
            back_clear = safe_backoff_distance(
                nav_ctx["arena_mask"], nav_ctx["x0"], nav_ctx["y0"], nav_ctx["res"],
                tf_end[0], tf_end[1], tf_to_yaw(tf_end), 0.25,
            )
        if back_clear > 0.04 and not args.no_drive_pick and reverse_is_clear():
            rev_end = time.monotonic() + (back_clear / 0.10)
            while time.monotonic() < rev_end and not rospy.is_shutdown():
                if not reverse_is_clear():
                    break
                tw = Twist()
                tw.linear.x = -0.10
                cmd_pub.publish(tw)
                time.sleep(0.05)
            stop_wheels()
        gp.send_arm_pose(joints_pub, gmb.J1_CENTER, gmb.POSE_OBSERVE_WRIST, gmb.GRIPPER_MIN, 1)
        time.sleep(1.1)
        _publish_basket_markers(baskets_pub, rospy, basket_reg, staging_pose=None)
        return True

    def capture_sharp_frames(stage, note_text, n_frames=3, settle_s=0.25, timeout_s=1.0):
        stop_wheels()
        if settle_s > 0.0:
            time.sleep(float(settle_s))
        deadline = time.monotonic() + float(timeout_s)
        last_tok = None
        seen = 0
        while seen < n_frames and time.monotonic() < deadline and not rospy.is_shutdown():
            markers_c, tok_c = scan_tick(stage, note_text)
            if tok_c is not None and tok_c != last_tok:
                last_tok = tok_c
                seen += 1
            tm_c = find_target(markers_c)
            if tm_c is not None:
                return tm_c
            time.sleep(0.05)
        return None

    def turn_by_rad(delta_rad, wz_mag=0.24):
        target_abs = abs(float(delta_rad))
        if target_abs < 1e-3 or rospy.is_shutdown() or args.no_drive_pick:
            return True
        if not turn_is_clear():
            return False
        wz = math.copysign(float(wz_mag), float(delta_rad))
        with tf_lock:
            tf0 = _resolve_tf_chain(tf_edges, "map", "base_footprint")
        prev_yaw = tf_to_yaw(tf0) if tf0 is not None else None
        turned = 0.0
        t_start = time.monotonic()
        fallback_end = t_start + target_abs / float(wz_mag)
        max_end = fallback_end + 0.6
        try:
            while not rospy.is_shutdown():
                if not turn_is_clear():
                    return False
                now_t = time.monotonic()
                if prev_yaw is not None:
                    with tf_lock:
                        tf_c = _resolve_tf_chain(tf_edges, "map", "base_footprint")
                    if tf_c is not None:
                        cur_yaw = tf_to_yaw(tf_c)
                        turned += abs(_angle_diff(cur_yaw, prev_yaw))
                        prev_yaw = cur_yaw
                if turned >= target_abs - 0.05:
                    break
                if turned < 0.02 and now_t >= fallback_end:
                    break
                if now_t >= max_end:
                    break
                tw = Twist()
                tw.angular.z = wz
                cmd_pub.publish(tw)
                time.sleep(0.05)
        finally:
            stop_wheels()
        return True

    def peek_for_target(info=None):
        det = capture_sharp_frames("verify", "checking ID%d at staging" % target_id, n_frames=3, settle_s=0.15)
        if det is not None:
            return det
        if not turn_is_clear():
            if reverse_is_clear() and not args.no_drive_pick:
                t_rev = time.monotonic() + 1.2
                while time.monotonic() < t_rev and not rospy.is_shutdown() and reverse_is_clear():
                    tw = Twist()
                    tw.linear.x = -0.10
                    cmd_pub.publish(tw)
                    time.sleep(0.05)
                stop_wheels()
                det = capture_sharp_frames("verify", "checking ID%d after step-back" % target_id, n_frames=3, settle_s=0.15)
                if det is not None:
                    return det
            if not turn_is_clear():
                print("[BASKET] peek blocked by clearance (all_min=%.2fm)" % float(state.get("all_min_m", 0.0)), flush=True)
                return None

        rel_yaw = None
        if info is not None:
            with tf_lock:
                tf_now = _resolve_tf_chain(tf_edges, "map", "base_footprint")
            if tf_now is not None:
                rel_yaw = _angle_diff(math.atan2(info["y"] - tf_now[1], info["x"] - tf_now[0]), tf_to_yaw(tf_now))
        steps = build_peek_yaw_steps(rel_yaw=rel_yaw, step_deg=32.0)
        for idx_p, step_rad in enumerate(steps, 1):
            if rospy.is_shutdown() or args.no_drive_pick or not turn_is_clear():
                break
            turn_by_rad(step_rad, wz_mag=0.24)
            det = capture_sharp_frames("peek", "peek %d/%d ID%d" % (idx_p, len(steps), target_id), n_frames=3, settle_s=0.25)
            if det is not None:
                return det
        return None

    def spin_360():
        if rospy.is_shutdown() or args.no_drive_pick or not turn_is_clear():
            return None
        det = capture_sharp_frames("search-basket", "checking ID%d" % target_id, n_frames=2, settle_s=0.15)
        if det is not None:
            return det
        steps = build_peek_yaw_steps(rel_yaw=None, step_deg=35.0)
        for idx_s, step_rad in enumerate(steps, 1):
            if rospy.is_shutdown() or not turn_is_clear():
                break
            turn_by_rad(step_rad, wz_mag=0.24)
            det = capture_sharp_frames("search-basket", "360 scan %d/%d ID%d" % (idx_s, len(steps), target_id), n_frames=2, settle_s=0.25)
            if det is not None:
                return det
        return None

    cache_misses = 0
    restaged_face = False
    for _attempt in range(4):
        if rospy.is_shutdown():
            return False
        info = basket_reg.get(target_id)
        if info is not None:
            with tf_lock:
                tf_now = _resolve_tf_chain(tf_edges, "map", "base_footprint")
            rx, ry = (tf_now[0], tf_now[1]) if tf_now is not None else (nav_ctx["home_x"], nav_ctx["home_y"])
            stg = basket_reg.compute_staging_pose(
                target_id, nav_ctx["arena_mask"], nav_ctx["x0"], nav_ctx["y0"], nav_ctx["res"], rx, ry, staging_dist=0.80
            )
            if stg is None:
                print("[BASKET] No free staging cell around ID%d at (%.2f, %.2f); invalidating & searching..." % (
                    target_id, info["x"], info["y"]
                ), flush=True)
                basket_reg.invalidate(target_id)
                _publish_basket_markers(baskets_pub, rospy, basket_reg, staging_pose=None)
            else:
                sx, sy, syaw = stg
                goal_rev = basket_reg.revision(target_id)
                _publish_basket_markers(baskets_pub, rospy, basket_reg, staging_pose=stg)
                print("[BASKET] Routing %s garment to cached ID%d at (%.2f, %.2f) -> staging (%.2f, %.2f)" % (
                    color, target_id, info["x"], info["y"], sx, sy
                ), flush=True)
                ok_stg = _move_to_pose(
                    client, MoveBaseGoal, GoalStatus, rospy, sx, sy, syaw,
                    max(args.timeout, 45.0), scan_time,
                    on_tick=lambda: scan_tick("to-basket", "going to ID%d (%s)" % (target_id, color)),
                    stop_if=lambda: basket_reg.revision(target_id) != goal_rev,
                )
                cancel_nav_and_stop()
                if basket_reg.revision(target_id) != goal_rev:
                    print("[BASKET] ID%d moved mid-transit; replanning to updated pose..." % target_id, flush=True)
                    cache_misses = 0
                    continue
                with tf_lock:
                    tf_after = _resolve_tf_chain(tf_edges, "map", "base_footprint")
                dist_stg = math.hypot(tf_after[0] - sx, tf_after[1] - sy) if tf_after is not None else 999.0
                if not ok_stg and dist_stg > 0.45:
                    cache_misses += 1
                    print("[BASKET] Staging nav failed (dist=%.2fm, miss %d/2)..." % (dist_stg, cache_misses), flush=True)
                    if cache_misses < 2:
                        continue
                    basket_reg.invalidate(target_id)
                    _publish_basket_markers(baskets_pub, rospy, basket_reg, staging_pose=None)
                    continue
                peek_det = peek_for_target(info=info)
                if peek_det is not None:
                    too_oblique = abs(peek_det.get("marker_yaw") or 0.0) > math.radians(getattr(args, "basket_max_yaw_deg", 35.0))
                    reg_entry = basket_reg.get(target_id)
                    if too_oblique and not restaged_face and reg_entry is not None and reg_entry.get("face"):
                        restaged_face = True
                        print("[BASKET] ID%d spotted obliquely during peek; re-staging in front of face..." % target_id, flush=True)
                        continue
                    if align_and_check_dock():
                        return drop_and_clear()
                cache_misses += 1
                if cache_misses < 2:
                    print("[BASKET] ID%d not locked at (%.2f, %.2f); backing up briefly to re-acquire (miss 1/2)..." % (
                        target_id, info["x"], info["y"]
                    ), flush=True)
                    if reverse_is_clear() and not args.no_drive_pick:
                        t_rev = time.monotonic() + 1.2
                        while time.monotonic() < t_rev and not rospy.is_shutdown() and reverse_is_clear():
                            tw = Twist()
                            tw.linear.x = -0.10
                            cmd_pub.publish(tw)
                            time.sleep(0.05)
                        stop_wheels()
                    continue  # retry recomputes staging, now straight in front of the marker face if seen up close
                print("[BASKET] ID%d missing or moved from (%.2f, %.2f); clearing stale pose & searching..." % (
                    target_id, info["x"], info["y"]
                ), flush=True)
                basket_reg.invalidate(target_id)
                _publish_basket_markers(baskets_pub, rospy, basket_reg, staging_pose=None)

        print("[BASKET] Searching arena for ID%d (%s) while holding garment..." % (target_id, color), flush=True)
        found_det = spin_360() if points else None
        for idx_s, ((iy, ix), wyaw) in enumerate(zip(points, yaws)):
            if rospy.is_shutdown() or found_det is not None:
                break
            if idx_s > 0 and (idx_s % 2) == 0:
                found_det = spin_360()
                if found_det is not None:
                    break
            gx = nav_ctx["x0"] + (ix + 0.5) * nav_ctx["res"]
            gy = nav_ctx["y0"] + (iy + 0.5) * nav_ctx["res"]
            if basket_reg.is_near_basket(gx, gy, radius_m=args.basket_exclude_radius):
                continue
            tf_res = _lookup_tf_blocking(tf_edges, tf_lock, rospy, timeout_s=3.0)
            if tf_res is None:
                continue
            start = PoseStamped()
            start.header.frame_id = "map"
            start.header.stamp = rospy.Time.now()
            start.pose.position.x, start.pose.position.y, start.pose.position.z = tf_res[0], tf_res[1], tf_res[2]
            start.pose.orientation.x, start.pose.orientation.y, start.pose.orientation.z, start.pose.orientation.w = (
                tf_res[3], tf_res[4], tf_res[5], tf_res[6]
            )
            goal = MoveBaseGoal()
            goal.target_pose.header = start.header
            goal.target_pose.pose.position.x = gx
            goal.target_pose.pose.position.y = gy
            goal.target_pose.pose.orientation.z = math.sin(wyaw / 2.0)
            goal.target_pose.pose.orientation.w = math.cos(wyaw / 2.0)
            if not _safe_make_plan(plan_srv, client, rospy, start, goal.target_pose, 0.0):
                continue

            client.send_goal(goal)
            hits = 0
            last_s_tok = None
            g_deadline = time.monotonic() + args.timeout
            while not client.wait_for_result(rospy.Duration(0.02)):
                if not scan_is_fresh():
                    raise RuntimeError("LiDAR data stale during basket search")
                markers_s, s_tok = scan_tick("search-basket", "searching ID%d (%s)" % (target_id, color))
                if s_tok is not None and s_tok != last_s_tok:
                    last_s_tok = s_tok
                    tm_det = find_target(markers_s)
                    hits = hits + 1 if tm_det is not None else 0
                else:
                    tm_det = None
                if hits >= 2:
                    cancel_nav_and_stop()
                    time.sleep(0.15)
                    scan_tick("search-basket", "locked ID%d" % target_id)
                    found_det = tm_det
                    break
                if time.monotonic() > g_deadline or rospy.is_shutdown():
                    client.cancel_goal()
                    break

        if found_det is None:
            print("[BASKET] WARNING: ID%d (%s) not found anywhere in arena; holding garment safely." % (target_id, color), flush=True)
            _publish_basket_markers(baskets_pub, rospy, basket_reg, staging_pose=None)
            return False

        too_oblique = abs(found_det.get("marker_yaw") or 0.0) > math.radians(getattr(args, "basket_max_yaw_deg", 35.0))
        if (found_det["dist_z"] > 1.35 or too_oblique) and basket_reg.get(target_id) is not None:
            continue  # go round to the staging pose in front of the marker instead of docking from here
        if align_and_check_dock():
            return drop_and_clear()

    _publish_basket_markers(baskets_pub, rospy, basket_reg, staging_pose=None)
    return False


def _run_patrol_loop(
    args, gp, gmb, rospy, cv2, client, plan_srv, MoveBaseGoal, GoalStatus, PoseStamped, Image, Twist,
    grid, x0, y0, res, start_rc, joints_pub, cmd_pub, debug_pub, latest, latest_lock, state, scan_time,
    tf_edges, tf_lock, wrist_floor_lab, orb_floor_lab, home_fallback=(0.0, 0.0, 0.0),
    latest_map=None, map_lock=None, latest_ts=None,
    cam_info_ctx=None, basket_reg=None, baskets_pub=None,
):
    """Execute looping serpentine waypoint patrol with arena-gated garment interrupt and pickup."""
    from nav_msgs.msg import Path as NavPath

    points = route(grid, res, start_rc, args.clearance, args.spacing)
    yaws = waypoint_yaws(points, x0, y0, res)
    arena_mask = build_arena_mask(grid, res, start_rc, args.arena_margin)
    home_mask = build_arena_mask(grid, res, start_rc, wall_margin=0.22)
    home_x, home_y, home_yaw = select_home_pose(home_mask, x0, y0, res, home_fallback)
    nav_ctx = {
        "x0": x0, "y0": y0, "res": res,
        "arena_mask": arena_mask,
        "home_x": home_x, "home_y": home_y, "home_yaw": home_yaw,
        "arena_ctx": (arena_mask, x0, y0, res, tf_edges, tf_lock),
        "last_map_ref": None,
    }
    print(
        "[PATROL-PICK] Generated %d patrol waypoints (loops=%s, home=(%.2f, %.2f, %.2f))"
        % (len(points), "inf" if args.loops == 0 else args.loops, home_x, home_y, home_yaw),
        flush=True,
    )

    patrol_path_pub = rospy.Publisher("/team2_mission/patrol_path", NavPath, queue_size=1, latch=True)

    def refresh_arena_from_live_map():
        if latest_map is None or map_lock is None:
            return
        with map_lock:
            m_live = latest_map[0]
        if m_live is None or m_live is nav_ctx["last_map_ref"]:
            return
        try:
            org = m_live.info.origin
            r_live = m_live.info.resolution
            if abs(org.orientation.z) > 1e-6 or abs(org.orientation.w - 1.0) > 1e-6:
                return
            lx0, ly0 = org.position.x, org.position.y
            g_live = np.array(m_live.data).reshape(m_live.info.height, m_live.info.width)
            with tf_lock:
                tf_now = _resolve_tf_chain(tf_edges, "map", "base_footprint")
            if tf_now is not None:
                src = (math.floor((tf_now[1] - ly0) / r_live), math.floor((tf_now[0] - lx0) / r_live))
            else:
                src = start_rc
            h_g, w_g = g_live.shape
            if not (0 <= src[0] < h_g and 0 <= src[1] < w_g):
                return
            am = build_arena_mask(g_live, r_live, src, args.arena_margin)
            if am is not None:
                nav_ctx["x0"] = lx0
                nav_ctx["y0"] = ly0
                nav_ctx["res"] = r_live
                nav_ctx["arena_mask"] = am
                nav_ctx["arena_ctx"] = (am, lx0, ly0, r_live, tf_edges, tf_lock)
                hm = build_arena_mask(g_live, r_live, src, wall_margin=0.22)
                hx, hy, hyaw = select_home_pose(hm, lx0, ly0, r_live, home_fallback)
                nav_ctx["home_x"], nav_ctx["home_y"], nav_ctx["home_yaw"] = hx, hy, hyaw
                nav_ctx["last_map_ref"] = m_live
        except Exception as exc:
            print("[WARN] refresh_arena_from_live_map skipped: %s" % exc, flush=True)

    def publish_patrol_path():
        nav_path = NavPath()
        nav_path.header.frame_id = "map"
        nav_path.header.stamp = rospy.Time.now()
        for (piy, pix), pw_yaw in zip(points, yaws):
            ps = PoseStamped()
            ps.header = nav_path.header
            ps.pose.position.x = x0 + (pix + 0.5) * res
            ps.pose.position.y = y0 + (piy + 0.5) * res
            ps.pose.position.z = 0.03
            ps.pose.orientation.z = math.sin(pw_yaw / 2.0)
            ps.pose.orientation.w = math.cos(pw_yaw / 2.0)
            nav_path.poses.append(ps)
        patrol_path_pub.publish(nav_path)

    publish_patrol_path()
    refresh_arena_from_live_map()

    if gp.GARMENT_DETECTOR is not None:
        gate = TemporalGarmentGate(orb_hits_req=1, wri_hits_req=1, max_dx=95.0, max_dy=60.0, miss_grace=1)
    else:
        gate = TemporalGarmentGate()
    cooldown_until = [0.0]
    failed_pick_pose = [None]
    drop_exclusions = []
    drop_ctx = (drop_exclusions, args.drop_zone_radius)
    last_vis_log = [0.0]
    last_dep_warn = [0.0]
    last_patrol_aruco = [0.0]
    last_patrol_overlay = [0.0]
    cached_patrol_markers = [[]]
    if cam_info_ctx is None:
        cam_info_ctx = {"K": None, "D": None}

    def transit_tick(stage, note_text):
        markers = _scan_and_update_baskets(
            args, gp, latest, latest_lock, cam_info_ctx, tf_edges, tf_lock,
            basket_reg, baskets_pub, rospy, latest_ts=latest_ts,
        )
        _publish_passive_overlay(
            cv2, gp, debug_pub, Image, latest, latest_lock,
            "Orbbec [%s]" % stage, "wrist [%s]" % stage, note_text,
            aruco_markers=markers,
        )

    def check_interrupt():
        if args.no_pick:
            return False
        now_m = time.monotonic()
        in_cooldown = now_m < cooldown_until[0]
        stage_lbl = "cooldown" if in_cooldown else "patrol"
        with latest_lock:
            orb_m = latest.get(gp.ORB_RGB)
            dep_m = latest.get(gp.ORB_DEPTH)
            wri_m = latest.get(gp.WRIST)
            if latest_ts is not None:
                orb_age = now_m - latest_ts.get(gp.ORB_RGB, now_m)
                dep_age = now_m - latest_ts.get(gp.ORB_DEPTH, now_m)
                wri_age = now_m - latest_ts.get(gp.WRIST, now_m)
            else:
                orb_age = dep_age = wri_age = 0.0
        if orb_m is None or dep_m is None or wri_m is None:
            return False
        if latest_ts is not None and (orb_age > 1.5 or wri_age > 1.5):
            return False
        orb = gp.ros_image_to_bgr(orb_m)
        wrist = gp.ros_image_to_bgr(wri_m)
        depth = gp.ros_depth_to_m(dep_m) if dep_age <= 1.5 else None
        if dep_age > 1.5 and (now_m - last_dep_warn[0]) > 5.0:
            print("[WARN] Orbbec depth frame stale (%.1fs); falling back to RGB detection" % dep_age, flush=True)
            last_dep_warn[0] = now_m
        if orb is None or wrist is None or (dep_age <= 1.5 and depth is None):
            return False

        with tf_lock:
            tf_cur = _resolve_tf_chain(tf_edges, "map", "base_footprint")
        both_baskets = basket_reg is not None and 0 in basket_reg.baskets and 1 in basket_reg.baskets
        if (not both_baskets) or (now_m - last_patrol_aruco[0]) >= 0.5:
            aruco_markers = gp.detect_aruco_markers(
                orb, depth, camera_k=cam_info_ctx.get("K"), dist_coeffs=cam_info_ctx.get("D"),
                marker_size_m=args.marker_size, target_ids=(0, 1),
            )
            cached_patrol_markers[0] = aruco_markers
            last_patrol_aruco[0] = now_m
            if aruco_markers and basket_reg is not None and tf_cur is not None:
                changed, events = basket_reg.update_from_detections(
                    aruco_markers, tf_cur[0], tf_cur[1], tf_to_yaw(tf_cur),
                    now_ts=now_m, frame_token=_frame_token(orb_m),
                )
                for ev in events:
                    print("[BASKET] %s" % ev, flush=True)
                if changed:
                    _publish_basket_markers(baskets_pub, rospy, basket_reg)
        else:
            aruco_markers = cached_patrol_markers[0]

        g_w = gp.find_wrist(wrist, floor_lab=wrist_floor_lab, min_y=gp.WRIST_MIN_Y)
        if g_w is not None and tf_cur is not None:
            ryaw = tf_to_yaw(tf_cur)
            wx = tf_cur[0] + 0.25 * math.cos(ryaw)
            wy = tf_cur[1] + 0.25 * math.sin(ryaw)
            if drop_exclusions and any(math.hypot(wx - dx, wy - dy) <= args.drop_zone_radius for dx, dy in drop_exclusions):
                g_w = None
            elif basket_reg is not None and basket_reg.is_near_basket(wx, wy, radius_m=args.basket_exclude_radius):
                g_w = None

        if g_w is not None and gp.GARMENT_DETECTOR is not None:
            g_o, orb_rej = None, []
        else:
            g_o, orb_rej = gp.find_orbbec(orb, depth, floor_lab=orb_floor_lab, edge_margin=6, return_debug=True)
            if g_o is not None and g_o.get("ahead_m") is not None and tf_cur is not None:
                ryaw = tf_to_yaw(tf_cur)
                if not is_in_arena(nav_ctx["arena_mask"], nav_ctx["x0"], nav_ctx["y0"], nav_ctx["res"], tf_cur[0], tf_cur[1], ryaw, g_o["ahead_m"], g_o["bearing"]):
                    orb_rej.append((g_o["box"], "out-map"))
                    g_o = None
                elif is_in_drop_zone(drop_exclusions, args.drop_zone_radius, tf_cur[0], tf_cur[1], ryaw, g_o["ahead_m"], g_o["bearing"]):
                    orb_rej.append((g_o["box"], "drop-zone"))
                    g_o = None
                elif basket_reg is not None:
                    theta_o = ryaw + g_o["bearing"]
                    ox_w = tf_cur[0] + g_o["ahead_m"] * math.cos(theta_o)
                    oy_w = tf_cur[1] + g_o["ahead_m"] * math.sin(theta_o)
                    if basket_reg.is_near_basket(ox_w, oy_w, radius_m=args.basket_exclude_radius):
                        orb_rej.append((g_o["box"], "basket"))
                        g_o = None
        triggered = gate.update(g_o, g_w)
        if triggered and in_cooldown and failed_pick_pose[0] is not None and tf_cur is not None:
            if gate.last_source == "wrist" or (g_o is None and g_w is not None):
                fx, fy = failed_pick_pose[0]
                if math.hypot(tf_cur[0] - fx, tf_cur[1] - fy) < 0.25:
                    triggered = False
                    gate.reset()
        if g_w is not None and (not in_cooldown or triggered):
            cmd_pub.publish(Twist())
        if (now_m - last_vis_log[0]) >= 3.0:
            rej_tags = [r for _, r in orb_rej[:3]]
            print(
                "[PATROL-VISION] orb=%d/%d wri=%d/%d g_o=%s g_w=%s rej=%s baskets=%s ages=(%.1f,%.1f,%.1f)s"
                % (
                    gate.orb_hits, gate.orb_hits_req, gate.wri_hits, gate.wri_hits_req,
                    (g_o["color"] if g_o else None), (g_w["color"] if g_w else None),
                    rej_tags, sorted(basket_reg.baskets.keys()) if basket_reg is not None else [],
                    orb_age, dep_age, wri_age,
                ),
                flush=True,
            )
            last_vis_log[0] = now_m
        note = "%s orb=%d/%d wri=%d/%d bsk=%s" % (
            stage_lbl, gate.orb_hits, gate.orb_hits_req, gate.wri_hits, gate.wri_hits_req,
            len(basket_reg.baskets) if basket_reg is not None else 0,
        )
        if triggered or (now_m - last_patrol_overlay[0]) >= 0.25:
            _publish_overlay(
                cv2, debug_pub, Image, orb, wrist, g_o, g_w,
                (gp.draw, "Orbbec [%s]" % stage_lbl, gp.draw_rejects), "wrist [%s]" % stage_lbl, note,
                orb_rej=orb_rej, aruco_markers=aruco_markers, draw_aruco=gp.draw_aruco_markers,
            )
            last_patrol_overlay[0] = now_m
        return triggered

    def post_drop_360_scan():
        if args.no_pick or args.no_drive_pick or float(state.get("all_min_m", 0.0)) < 0.22:
            return None
        gate.reset()
        cooldown_until[0] = 0.0
        print("[PATROL-PICK] Post-drop 360 scan for nearby garments...", flush=True)
        with tf_lock:
            cur0 = _resolve_tf_chain(tf_edges, "map", "base_footprint")
        prev_yaw = tf_to_yaw(cur0) if cur0 is not None else None
        accum = 0.0
        t_scan0 = time.monotonic()
        try:
            while not rospy.is_shutdown():
                if (time.monotonic() - scan_time[0]) > 4.0:
                    break
                if float(state.get("all_min_m", 0.0)) < 0.22 or (time.monotonic() - t_scan0) >= 30.0:
                    break
                if check_interrupt():
                    return gate.last_source or "orbbec"
                if prev_yaw is not None:
                    with tf_lock:
                        cur_tf = _resolve_tf_chain(tf_edges, "map", "base_footprint")
                    if cur_tf is not None:
                        cyaw = tf_to_yaw(cur_tf)
                        accum += abs(_angle_diff(cyaw, prev_yaw))
                        prev_yaw = cyaw
                        if accum >= 2.0 * math.pi:
                            break
                tw = Twist()
                tw.angular.z = 0.22
                cmd_pub.publish(tw)
                time.sleep(0.05)
        finally:
            for _ in range(5):
                cmd_pub.publish(Twist())
                time.sleep(0.02)
        return None

    cycle = 0
    while not rospy.is_shutdown() and (args.loops == 0 or cycle < args.loops):
        refresh_arena_from_live_map()
        reached = 0
        for (iy, ix), wyaw in zip(points, yaws):
            if rospy.is_shutdown():
                break
            tf_res = _lookup_tf_blocking(tf_edges, tf_lock, rospy, timeout_s=5.0)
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
            gx_p = x0 + (ix + 0.5) * res
            gy_p = y0 + (iy + 0.5) * res
            if basket_reg is not None and basket_reg.is_near_basket(gx_p, gy_p, radius_m=args.basket_exclude_radius):
                continue
            goal.target_pose.pose.position.x = gx_p
            goal.target_pose.pose.position.y = gy_p
            goal.target_pose.pose.orientation.z = math.sin(wyaw / 2.0)
            goal.target_pose.pose.orientation.w = math.cos(wyaw / 2.0)
            if not _safe_make_plan(plan_srv, client, rospy, start, goal.target_pose, 0.0):
                continue
            if time.monotonic() - scan_time[0] > 4.0:
                raise RuntimeError("LiDAR data stale")

            publish_patrol_path()
            client.send_goal(goal)
            g_deadline = time.monotonic() + args.timeout
            interrupted = False
            while not client.wait_for_result(rospy.Duration(0.02)):
                if time.monotonic() - scan_time[0] > 4.0:
                    raise RuntimeError("LiDAR data stale")
                if check_interrupt():
                    trig_src = gate.last_source or "orbbec"
                    print("[PATROL-PICK] Garment spotted (%s)! Stopping nav & grabbing..." % trig_src, flush=True)
                    client.cancel_all_goals()
                    for _ in range(5):
                        cmd_pub.publish(Twist())
                        time.sleep(0.02)
                    client.wait_for_result(rospy.Duration(0.6))
                    for _ in range(3):
                        cmd_pub.publish(Twist())
                        time.sleep(0.02)
                    post_cooldown = 2.5
                    for _chain in range(8):
                        if rospy.is_shutdown():
                            break
                        picked, picked_color = _run_approach_and_pick(
                            args, gp, gmb, rospy, latest, latest_lock, joints_pub, cmd_pub, debug_pub, state,
                            wrist_floor_lab, Image, Twist, orb_floor_lab=orb_floor_lab, arena_ctx=nav_ctx["arena_ctx"],
                            search_timeout=args.pick_search_timeout, drop_zones=drop_ctx,
                            start_phase=("grab" if trig_src == "wrist" else "search"),
                            cam_info_ctx=cam_info_ctx, basket_reg=basket_reg, baskets_pub=baskets_pub,
                            latest_ts=latest_ts, tf_edges=tf_edges, tf_lock=tf_lock,
                        )
                        print("[PATROL-PICK] Pick result=%s color=%s" % (picked, picked_color), flush=True)
                        post_cooldown = 2.5
                        if picked:
                            do_return, do_drop, do_continue = resolve_post_pick(
                                args.command, args.return_after_pick, args.no_return_after_pick,
                                args.no_drop, args.continue_after_pick, args.stop_after_pick,
                            )
                            if do_return and args.delivery_mode == "basket" and basket_reg is not None and do_drop and picked_color in gp.BASKET_ID_MAP:
                                delivered = _deliver_to_basket(
                                    args, gp, gmb, rospy, cv2, client, plan_srv, MoveBaseGoal, GoalStatus, PoseStamped, Image, Twist,
                                    picked_color, points, yaws, nav_ctx, joints_pub, cmd_pub, debug_pub,
                                    latest, latest_lock, state, scan_time, tf_edges, tf_lock,
                                    cam_info_ctx, basket_reg, baskets_pub, latest_ts=latest_ts,
                                )
                                if not delivered:
                                    print("[PATROL-PICK] WARNING: Could not complete basket delivery; stopping safely holding %s garment." % picked_color, flush=True)
                                    return
                                failed_pick_pose[0] = None
                                post_cooldown = 0.5
                            elif do_return:
                                hx_t, hy_t, hyaw_t = nav_ctx["home_x"], nav_ctx["home_y"], nav_ctx["home_yaw"]
                                print("[PATROL-PICK] Returning to home (%.2f, %.2f, %.2f) carrying garment..." % (hx_t, hy_t, hyaw_t), flush=True)
                                ok_home = _move_to_pose(
                                    client, MoveBaseGoal, GoalStatus, rospy, hx_t, hy_t, hyaw_t,
                                    max(args.timeout, 45.0), scan_time,
                                    on_tick=lambda: transit_tick("return", "returning garment to (%.1f,%.1f)" % (hx_t, hy_t)),
                                )
                                tf_home = _lookup_tf_blocking(tf_edges, tf_lock, rospy, timeout_s=2.0)
                                dist_home = math.hypot(tf_home[0] - hx_t, tf_home[1] - hy_t) if tf_home is not None else 999.0
                                if (not ok_home) and dist_home > 0.55 and not rospy.is_shutdown():
                                    print("[PATROL-PICK] Retrying return to home (dist=%.2fm)..." % dist_home, flush=True)
                                    ok_home = _move_to_pose(
                                        client, MoveBaseGoal, GoalStatus, rospy, hx_t, hy_t, hyaw_t,
                                        30.0, scan_time,
                                        on_tick=lambda: transit_tick("return", "retrying return home"),
                                    )
                                    tf_home = _lookup_tf_blocking(tf_edges, tf_lock, rospy, timeout_s=2.0)
                                    dist_home = math.hypot(tf_home[0] - hx_t, tf_home[1] - hy_t) if tf_home is not None else 999.0
                                if do_drop:
                                    if ok_home or dist_home <= 0.55:
                                        transit_tick("drop", "dropping garment at home")
                                        grip_pulse = gp.clamp(args.grip, gp.GRIPPER_MIN, gp.GRIPPER_MAX)
                                        gp.execute_drop_sequence(
                                            rospy, joints_pub, gp.DROP_POSES[args.drop_preset],
                                            grip_pulse, 2, return_pose=gmb.POSE_OBSERVE_WRIST,
                                        )
                                        if tf_home is not None:
                                            hyaw = tf_to_yaw(tf_home)
                                            drop_exclusions.append((tf_home[0] + 0.35 * math.cos(hyaw), tf_home[1] + 0.35 * math.sin(hyaw)))
                                        else:
                                            drop_exclusions.append((hx_t + 0.35 * math.cos(hyaw_t), hy_t + 0.35 * math.sin(hyaw_t)))
                                        # Guarded short reverse so the robot backs clear of the dropped garment before resuming patrol
                                        if state.get("back_min_m", 99.0) >= 0.30 and not args.no_drive_pick:
                                            rev_t0 = time.monotonic()
                                            while (time.monotonic() - rev_t0) < 2.0 and not rospy.is_shutdown():
                                                if state.get("back_min_m", 99.0) < 0.30:
                                                    break
                                                rev_tw = Twist()
                                                rev_tw.linear.x = -0.10
                                                cmd_pub.publish(rev_tw)
                                                time.sleep(0.05)
                                            for _ in range(5):
                                                cmd_pub.publish(Twist())
                                                time.sleep(0.02)
                                        gp.send_arm_pose(joints_pub, gmb.J1_CENTER, gmb.POSE_OBSERVE_WRIST, gmb.GRIPPER_MIN, 1)
                                        time.sleep(1.1)
                                        failed_pick_pose[0] = None
                                        post_cooldown = 0.5
                                        print("[PATROL-PICK] Dropped garment; exclusions=%d. Resuming patrol (vision active in %.1fs)..." % (len(drop_exclusions), post_cooldown), flush=True)
                                    else:
                                        print("[PATROL-PICK] WARNING: Still %.2fm from home; stopping safely holding garment (never resuming patrol with raised arm)." % dist_home, flush=True)
                                        return
                            if not do_continue:
                                return
                            next_src = post_drop_360_scan()
                            if next_src is not None:
                                trig_src = next_src
                                print("[PATROL-PICK] Post-drop 360 scan spotted garment (%s)! Approaching..." % trig_src, flush=True)
                                continue
                        else:
                            print("[PATROL-PICK] Resetting observe pose and resuming patrol...", flush=True)
                            with tf_lock:
                                tf_fail = _resolve_tf_chain(tf_edges, "map", "base_footprint")
                            failed_pick_pose[0] = (tf_fail[0], tf_fail[1]) if tf_fail is not None else None
                            post_cooldown = 2.0
                            gp.send_arm_pose(joints_pub, gmb.J1_CENTER, gmb.POSE_OBSERVE_WRIST, gmb.GRIPPER_MIN, 2)
                            time.sleep(2.2)
                        break
                    refresh_arena_from_live_map()
                    gate.reset()
                    cooldown_until[0] = time.monotonic() + post_cooldown
                    interrupted = True
                    break
                if time.monotonic() > g_deadline:
                    client.cancel_goal()
                    break

            if interrupted:
                continue
            if client.get_state() == GoalStatus.SUCCEEDED:
                reached += 1
            else:
                client.cancel_goal()
                client.wait_for_result(rospy.Duration(3.0))

        if not reached and not args.continue_after_pick and args.loops != 0:
            raise RuntimeError("No patrol goals reached")
        cycle += 1
        print("[PATROL-PICK] Cycle %d reached %d of %d" % (cycle, reached, len(points)), flush=True)


def self_check():
    import xml.etree.ElementTree as ET

    pkg_dir = Path(__file__).resolve().parent.parent
    gp, gmb = _load_team2_modules()
    assert hasattr(gp, "find_orbbec") and hasattr(gp, "find_wrist") and hasattr(gp, "draw_rejects") and hasattr(gp, "execute_drop_sequence")
    assert hasattr(gmb, "macro_take_and_carry_right")
    assert resolve_post_pick("auto", False, False, False, False, False) == (True, True, True)
    assert resolve_post_pick("auto", False, True, False, False, True) == (False, False, False)
    assert resolve_post_pick("patrol-pick", False, False, False, False, False) == (False, False, False)
    assert is_in_drop_zone([(0.35, 0.0)], 0.35, 0.0, 0.0, 0.0, 0.40, 0.0)
    assert not is_in_drop_zone([(0.35, 0.0)], 0.35, 0.0, 0.0, 0.0, 1.50, 0.0)
    assert choose_pullout_action(1.2, 0.2, 0.2, 0.0, 0.45) == ("forward", 0.45)
    assert choose_pullout_action(0.25, 1.1, 0.25, 1.5, 0.45) == ("reverse", 0.45)
    assert choose_pullout_action(0.35, 0.35, 0.35, 1.57, 0.45) == ("turn_then_forward", 1.57)

    # Test route() on a 40x40 synthetic map with central obstacle block
    grid = np.zeros((40, 40), dtype=np.int8)
    grid[15:25, 18:22] = 100
    pts = route(grid, 0.05, (4, 4), clearance=0.20, spacing=0.35)
    assert len(pts) > 5, pts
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

    # Validate build_arena_mask(), is_in_arena(), waypoint_yaws(), and TemporalGarmentGate
    arena = build_arena_mask(grid, 0.05, (4, 4), wall_margin=0.15)
    assert arena is not None and arena[4, 4] and not arena[18, 20]
    assert is_in_arena(arena, 0.0, 0.0, 0.05, 0.25, 0.25, 0.0, 0.20, 0.0)
    assert not is_in_arena(arena, 0.0, 0.0, 0.05, 0.25, 0.25, 0.0, 5.0, 0.0)
    assert safe_backoff_distance(arena, 0.0, 0.0, 0.05, 0.65, 0.50, 0.0, 0.30) == 0.30
    assert safe_backoff_distance(arena, 0.0, 0.0, 0.05, 0.15, 0.50, 0.0, 0.30) == 0.0
    assert select_home_pose(arena, -0.95, -0.95, 0.05, (0.4, 0.4, 0.0)) == (0.4, 0.4, 0.0)
    assert select_home_pose(arena, -0.20, -0.20, 0.05, (0.4, 0.4, 0.0)) == (0.0, 0.0, 0.0)
    wy = waypoint_yaws([(4, 4), (4, 11), (11, 11), (11, 4)], 0.0, 0.0, 0.05)
    assert abs(wy[0] - 0.0) < 1e-6 and abs(wy[1] - math.pi / 2.0) < 1e-6 and abs(abs(wy[2]) - math.pi) < 1e-6, wy

    gate = TemporalGarmentGate(orb_hits_req=4, wri_hits_req=3, max_dx=70.0, max_dy=45.0)
    assert not gate.update({"cx": 100, "cy": 380, "color": "light"}, None)
    assert not gate.update({"cx": 420, "cy": 380, "color": "light"}, None)
    assert gate.orb_hits == 1
    for dx in (0, 8, -5):
        trig = gate.update({"cx": 420 + dx, "cy": 380, "color": "light"}, None)
    assert trig and gate.orb_hits == 4
    gate.reset()
    assert gate.orb_hits == 0 and gate.wri_hits == 0

    # Basket staging: robot at origin facing +y sees marker at (0, 1) facing map -135deg -> stage on that ray;
    # no marker_yaw, or only seen from too far to trust it -> old "back toward where it was seen from" pose
    for my, dz, want in ((-math.pi / 4, 1.0, (-0.566, 0.434)), (-math.pi / 4, 2.0, (0.0, 0.2)), (None, 1.0, (0.0, 0.2))):
        reg = BasketRegistry(confirm_hits=3)
        for t in (1.0, 2.0, 3.0):
            reg.update_from_detections([{"id": 0, "x_base": 1.0, "y_base": 0.0, "dist_z": dz, "marker_yaw": my}], 0.0, 0.0, math.pi / 2, now_ts=t, frame_token=t)
        stg = reg.compute_staging_pose(0, None, 0.0, 0.0, 0.05, 0.0, 0.0)
        assert abs(stg[0] - want[0]) < 0.01 and abs(stg[1] - want[1]) < 0.01, (my, dz, stg)

    # Full-360 peek yaw schedule: uniform without hint, aims toward rel_yaw first when > 15 deg
    steps_0 = build_peek_yaw_steps(rel_yaw=None, step_deg=32.0)
    assert sum(abs(s) for s in steps_0) >= 2.0 * math.pi - 1e-6 and all(s > 0.0 for s in steps_0), steps_0
    steps_r = build_peek_yaw_steps(rel_yaw=-1.2, step_deg=32.0)
    assert abs(steps_r[0] + 1.2) < 1e-6 and sum(abs(s) for s in steps_r[1:]) >= 2.0 * math.pi - 1e-6, steps_r
    assert compute_search_lost_cmd(0.2, 0.2) == (0.0, 0.0, False, "lost pause")
    assert compute_search_lost_cmd(1.2, 0.2)[0] > 0.0 and compute_search_lost_cmd(1.2, 0.2)[1] > 0.0
    assert compute_search_lost_cmd(7.6, 0.2)[2] is True

    # Validate XML files and YAML config syntax
    for rel in ("package.xml", "launch/slam_patrol.launch", "launch/explore_only.launch", "launch/explore_and_pick.launch", "launch/patrol_and_pick.launch"):
        ET.parse(str(pkg_dir / rel))

    yaml_text = (pkg_dir / "config/safe_footprint_override.yaml").read_text(encoding="utf-8")
    try:
        import yaml
        cfg = yaml.safe_load(yaml_text)
        assert cfg["global_costmap"]["footprint"]
        assert cfg["TebLocalPlannerROS"]["footprint_model"]["type"] == "polygon"
        assert cfg["clearing_rotation_allowed"] is False
        assert all("rotate_recovery" not in b.get("type", "") for b in cfg.get("recovery_behaviors", []))
    except ImportError:
        assert "TebLocalPlannerROS:" in yaml_text and "footprint:" in yaml_text and "clearing_rotation_allowed: false" in yaml_text
    assert abs(_angle_diff(math.pi - 0.1, -math.pi + 0.1) + 0.2) < 1e-6

    # Validate TF-rotated LiDAR clearances (180-deg mounted scanner)
    rot180 = (0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0)
    angs_test = -math.pi + np.arange(360, dtype=np.float32) * (2.0 * math.pi / 360.0)
    rng_test = np.full(360, 1.5, dtype=np.float32)
    rng_test[np.abs(angs_test) >= math.radians(150.0)] = 0.25
    cl = compute_base_scan_clearances(rng_test, float(angs_test[0]), float(2.0 * math.pi / 360.0), 0.10, rot180)
    assert cl["front_min_m"] is not None and cl["front_min_m"] < 0.30 and cl["back_min_m"] > 1.2, cl

    # Validate pure-Python TF chain composition + tf_to_yaw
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
    assert abs(tf_to_yaw(res_tf) - math.pi / 2.0) < 1e-6
    assert _resolve_tf_chain({}, "map", "base_footprint") is None

    print("team2_mission self-check ok")


def _parse_wrist_exposure(val):
    s = str(val).strip().lower()
    if s == "auto":
        return "auto"
    try:
        n = int(val)
    except (TypeError, ValueError):
        raise argparse.ArgumentTypeError("wrist exposure must be 'auto' or non-negative integer, got %r" % (val,))
    if n < 0:
        raise argparse.ArgumentTypeError("wrist exposure must be >= 0 or 'auto'")
    return n


def parse_args():
    p = argparse.ArgumentParser(description="Team 2 integrated SLAM explore / AMCL patrol + garment pick controller")
    p.add_argument("--self-check", action="store_true", help="Run offline unit checks and exit")
    p.add_argument("command", nargs="?", choices=["auto", "explore-pick", "patrol-pick", "finish-map", "save", "stop", "maps"], default="auto")
    p.add_argument("name", nargs="?", default="arena1")
    p.add_argument("--sim", action="store_true")
    p.add_argument("--loops", type=int, default=None, help="Patrol loops (0 = infinite; default: 0 for auto, 1 for patrol-pick)")
    p.add_argument("--spacing", type=float, default=0.50, help="Patrol grid spacing m (default: 0.50)")
    p.add_argument("--clearance", type=float, default=0.30, help="Patrol obstacle clearance m (default: 0.30)")
    p.add_argument("--timeout", type=float, default=30.0, help="Per-waypoint move_base timeout s (default: 30)")
    p.add_argument("--start-delay", type=float, default=5.0, help="Countdown seconds before Phase 1 mapping starts moving in auto mode (default: 5)")
    p.add_argument("--wait-enter", action="store_true", help="Wait for Enter before Phase 1 auto mapping starts")
    p.add_argument("--pullout-dist", type=float, default=0.45, help="Forward pull-out distance m before initial scan/mapping in auto mode (default: 0.45; 0 to skip)")
    p.add_argument("--no-init-spin", action="store_true", help="Skip the clearance-checked 360 deg scan after forward pull-out")
    p.add_argument("--explore-timeout", type=float, default=120.0, help="Max Phase 1 mapping seconds in auto mode before transitioning to patrol (default: 120)")
    p.add_argument("--min-frontier", type=float, default=0.65, help="explore_lite min_frontier_size m for auto mode (default: 0.65)")
    p.add_argument("--return-origin", action="store_true", help="Navigate back to (0, 0, 0) between auto mapping and patrol")
    p.add_argument("--return-after-pick", action="store_true", help="Navigate back to (0, 0, 0) after grabbing a garment (default on in auto)")
    p.add_argument("--no-return-after-pick", action="store_true", help="Stay at pick spot instead of returning to (0, 0, 0) in auto mode")
    p.add_argument("--no-drop", action="store_true", help="Return to (0, 0, 0) holding garment without stretching/releasing")
    p.add_argument("--stop-after-pick", action="store_true", help="Stop mission after first pick+return instead of continuing patrol in auto mode")
    p.add_argument("--drop-preset", choices=["basket", "low", "full-horiz", "high-basket"], default="basket", help="Forward drop pose preset at (0, 0, 0) (default: basket)")
    p.add_argument("--drop-zone-radius", type=float, default=0.35, help="Exclusion radius m around dropped garments (default: 0.35)")
    p.add_argument("--arena-margin", type=float, default=0.10, help="Inside-map wall margin m for filtering off-arena false detections (default: 0.10)")
    p.add_argument("--pick-search-timeout", type=float, default=25.0, help="Max seconds in [pick:search] before resuming patrol (default: 25)")
    p.add_argument("--no-web-video", action="store_true", help="Disable bundled web_video_server node")
    p.add_argument("--rosbridge", action="store_true", help="Also launch rosbridge_websocket (:9090) for WSL2 RViz2")
    p.add_argument("--pose", nargs=3, type=float, metavar=("X", "Y", "YAW"), help="Initial map pose for patrol-pick")
    p.add_argument("--no-pick", action="store_true", help="Pure explore/patrol without garment vision interrupt")
    p.add_argument("--no-drive-pick", action="store_true", help="Cancel nav on detection but do not drive/grab")
    p.add_argument("--pick-mode", choices=["macro-t", "auto"], default="auto", help="Arm grab routine on settle (default: auto)")
    p.add_argument("--pick-reach", choices=["far", "close", "max-far"], default="far", help="Pickup pose preset (default: far)")
    p.add_argument("--stop-pixel", help="Override wrist stop pixel x,y")
    p.add_argument("--grip", type=int, default=700, help="Gripper close pulse [200..700] (default: 700)")
    p.add_argument("--tol-x", type=int, default=28, help="Wrist stop x tolerance px (default: 28)")
    p.add_argument("--tol-y", type=int, default=24, help="Wrist stop y tolerance px (default: 24)")
    p.add_argument("--back-off", type=float, default=0.30, help="Reverse m after grip closes before full lift, clamped by map clearance; 0 = off (default: 0.30)")
    p.add_argument("--wrist-exposure", type=_parse_wrist_exposure, default="auto", help="Wrist v4l2 exposure: 'auto' (autotune once at startup then lock), positive int (fixed), or 0 (keep continuous auto; default: auto)")
    p.add_argument("--delivery-mode", choices=["basket", "home"], default="basket", help="Post-pick target: ArUco baskets (ID 0=light, 1=dark) or fixed home (default: basket)")
    p.add_argument("--marker-size", type=float, default=0.10, help="Printed ArUco black square width in meters; measure with ruler (default: 0.10)")
    p.add_argument("--basket-stop-dist", type=float, default=0.75, help="Target Orbbec-to-marker stop distance m before dropping into basket (default: 0.75)")
    p.add_argument("--basket-front-stop", type=float, default=0.22, help="Tighter front LiDAR safety stop m during final basket docking (default: 0.22)")
    p.add_argument("--basket-max-yaw-deg", type=float, default=35.0, help="Max horizontal ArUco marker angle deg allowed before drop release (default: 35)")
    p.add_argument("--basket-exclude-radius", type=float, default=0.55, help="Floor patrol & garment exclusion radius m around detected baskets (default: 0.55)")
    p.add_argument("--continue-after-pick", action="store_true", help="Resume remaining patrol waypoints after grab (default on in auto)")
    p.add_argument("--garment-engine", default="/home/jetauto/team2_ws/garment.engine", help="YOLO garment TensorRT engine; missing file or '' = colour-only detection")
    return p.parse_args()


def _calibrate_floor_labs(args, gp, latest, latest_lock):
    """Autotune wrist exposure once if needed, sample 8 frames, and return median `(wrist_floor_lab, orb_floor_lab)`."""
    if args.no_pick:
        return None, None
    def _get_wrist_bgr():
        with latest_lock:
            w_m = latest.get(gp.WRIST)
        return None if w_m is None else gp.ros_image_to_bgr(w_m)
    if args.wrist_exposure == "auto":
        args._locked_wrist_exp = gp.autotune_wrist_exposure(_get_wrist_bgr)
    else:
        args._locked_wrist_exp = gp.lock_wrist_exposure(args.wrist_exposure)  # auto exposure would invalidate the frozen wrist floor LAB below
    samples = []
    orb_samples = []
    cal_mask = None
    orb_cal_mask = None
    for _ in range(8):
        with latest_lock:
            w_m = latest.get(gp.WRIST)
            o_m = latest.get(gp.ORB_RGB)
        bgr = None if w_m is None else gp.ros_image_to_bgr(w_m)
        if bgr is not None:
            if cal_mask is None:
                cal_mask = gp.wrist_calibration_mask(bgr.shape[0], bgr.shape[1])
            samples.append(gp.compute_floor_lab(bgr, cal_mask))
        o_bgr = None if o_m is None else gp.ros_image_to_bgr(o_m)
        if o_bgr is not None:
            if orb_cal_mask is None:
                orb_cal_mask = gp.orbbec_calibration_mask(o_bgr.shape[0], o_bgr.shape[1])
            orb_samples.append(gp.compute_floor_lab(o_bgr, orb_cal_mask))
        time.sleep(0.08)
    wrist_floor_lab = np.median(np.stack(samples, axis=0), axis=0).astype(np.float32) if samples else None
    orb_floor_lab = np.median(np.stack(orb_samples, axis=0), axis=0).astype(np.float32) if orb_samples else None
    if wrist_floor_lab is not None:
        print("[MISSION] Calibrated wrist floor LAB=%s" % [round(float(x), 1) for x in wrist_floor_lab], flush=True)
    if orb_floor_lab is not None:
        print("[MISSION] Calibrated Orbbec floor LAB=%s" % [round(float(x), 1) for x in orb_floor_lab], flush=True)
    return wrist_floor_lab, orb_floor_lab


def _update_orb_front_min(latest, latest_lock, gp, state, lidar_front_m=None):
    """Estimate nearest forward obstacle from Orbbec center depth (trusts LiDAR in vast open arenas)."""
    lf = state.get("front_min_m") if lidar_front_m is None else lidar_front_m
    if gp.ORB_DEPTH not in latest:
        return state.get("orb_front_min_m", float(lf) if (lf is not None and float(lf) >= 0.85) else 0.30)
    with latest_lock:
        dep_m = latest.get(gp.ORB_DEPTH)
    depth = None if dep_m is None else gp.ros_depth_to_m(dep_m)
    if depth is None or depth.size == 0:
        return state.get("orb_front_min_m", float(lf) if (lf is not None and float(lf) >= 0.85) else 0.30)
    roi = depth[120:320, 180:460]
    valid_d = roi[np.isfinite(roi) & (roi > 0.20) & (roi < 8.0)]
    if valid_d.size >= 0.10 * roi.size:
        orb_front = max(0.15, float(np.percentile(valid_d, 10)) - 0.18)
    elif lf is not None and float(lf) >= 0.85:
        orb_front = float(lf)
    else:
        orb_front = 0.25
    state["orb_front_min_m"] = orb_front
    return orb_front


def _startup_pullout_and_scan(
    args, gp, rospy, cv2, cmd_pub, debug_pub, latest, latest_lock, state, scan_time, tf_edges, tf_lock, Image, Twist
):
    """Pull into open floor (forward, reverse, or turn-toward-opening) then run clearance-checked 360 scan."""
    def stop_wheels():
        for _ in range(5):
            cmd_pub.publish(Twist())
            time.sleep(0.03)

    def overlay(stage, note):
        if not args.no_pick:
            _publish_passive_overlay(cv2, gp, debug_pub, Image, latest, latest_lock, "Orbbec [%s]" % stage, "wrist [%s]" % stage, note)

    tf_wait_end = time.monotonic() + 5.0
    while not state.get("scan_tf_ready") and time.monotonic() < tf_wait_end and not rospy.is_shutdown():
        time.sleep(0.05)
    orb_front = _update_orb_front_min(latest, latest_lock, gp, state) if not args.no_pick else 99.0

    def drive_straight(dist_m, direction_sign, label):
        tf_start = _lookup_tf_blocking(tf_edges, tf_lock, rospy, timeout_s=2.0)
        sx, sy = (tf_start[0], tf_start[1]) if tf_start is not None else (0.0, 0.0)
        vx = 0.14 * direction_sign
        max_t = dist_m / 0.14 + 2.0
        t0 = time.monotonic()
        last_vis = 0.0
        try:
            while not rospy.is_shutdown():
                scan_age = time.monotonic() - scan_time[0]
                if scan_age > 5.0:
                    raise RuntimeError("LiDAR data stale during startup pull-out")
                if scan_age > 1.5:
                    cmd_pub.publish(Twist())
                    time.sleep(0.05)
                    continue
                if direction_sign > 0:
                    cur_orb = _update_orb_front_min(latest, latest_lock, gp, state) if not args.no_pick else 99.0
                    clear_dir = min(state["front_min_m"], cur_orb)
                else:
                    clear_dir = state["back_min_m"]
                if clear_dir < 0.36:
                    print("[AUTO] %s stopped early: clearance %.2fm (< 0.36m)" % (label, clear_dir), flush=True)
                    break
                with tf_lock:
                    cur = _resolve_tf_chain(tf_edges, "map", "base_footprint")
                if cur is not None and math.hypot(cur[0] - sx, cur[1] - sy) >= dist_m:
                    break
                if (time.monotonic() - t0) >= max_t:
                    break
                tw = Twist()
                tw.linear.x = vx
                cmd_pub.publish(tw)
                if (time.monotonic() - last_vis) >= 0.25:
                    overlay("pullout", label)
                    last_vis = time.monotonic()
                time.sleep(0.05)
        finally:
            stop_wheels()
        time.sleep(0.4)

    eff_front = min(state["front_min_m"], orb_front)
    action, param = choose_pullout_action(
        eff_front, state["back_min_m"], state["all_min_m"], state["best_open_angle"], args.pullout_dist
    )
    print(
        "[AUTO] LiDAR TF base_footprint->%s yaw=%.1f deg | front=%.2fm (orb=%.2fm) back=%.2fm all=%.2fm open=%.0f deg -> %s"
        % (
            state.get("scan_frame", "lidar_frame"), state.get("lidar_yaw_deg", 0.0),
            state["front_min_m"], orb_front, state["back_min_m"], state["all_min_m"],
            math.degrees(state["best_open_angle"]), action,
        ),
        flush=True,
    )
    if action == "forward":
        drive_straight(param, 1.0, "pullout forward")
    elif action == "reverse":
        drive_straight(param, -1.0, "pullout reverse")
    elif action == "turn_then_forward":
        target_delta = _angle_diff(param, 0.0)
        if abs(target_delta) > 0.12:
            with tf_lock:
                cur = _resolve_tf_chain(tf_edges, "map", "base_footprint")
            prev_yaw = tf_to_yaw(cur) if cur is not None else 0.0
            accum = 0.0
            wz = math.copysign(0.24, target_delta)
            t0 = time.monotonic()
            last_vis = 0.0
            try:
                while not rospy.is_shutdown():
                    scan_age = time.monotonic() - scan_time[0]
                    if scan_age > 5.0:
                        raise RuntimeError("LiDAR data stale during startup turn")
                    if scan_age > 1.5:
                        cmd_pub.publish(Twist())
                        time.sleep(0.05)
                        continue
                    if state["all_min_m"] < 0.26:
                        print("[AUTO] Pull-out turn stopped early: obstacle at %.2fm (< 0.26m)" % state["all_min_m"], flush=True)
                        break
                    with tf_lock:
                        cur = _resolve_tf_chain(tf_edges, "map", "base_footprint")
                    if cur is not None:
                        cur_yaw = tf_to_yaw(cur)
                        accum += abs(_angle_diff(cur_yaw, prev_yaw))
                        prev_yaw = cur_yaw
                        if accum >= abs(target_delta):
                            break
                    if (time.monotonic() - t0) >= abs(target_delta) / 0.24 + 2.0:
                        break
                    tw = Twist()
                    tw.angular.z = wz
                    cmd_pub.publish(tw)
                    if (time.monotonic() - last_vis) >= 0.25:
                        overlay("pullout", "turn to open")
                        last_vis = time.monotonic()
                    time.sleep(0.05)
            finally:
                stop_wheels()
            time.sleep(0.3)
        drive_straight(args.pullout_dist, 1.0, "pullout forward")

    if not args.no_init_spin:
        if state["all_min_m"] < 0.32:
            print("[AUTO] Skipping initial 360 scan (nearest obstacle %.2fm < 0.32m)" % state["all_min_m"], flush=True)
            return
        print("[AUTO] Running clearance-checked 360 deg scan (nearest obstacle=%.2fm)..." % state["all_min_m"], flush=True)
        with tf_lock:
            cur = _resolve_tf_chain(tf_edges, "map", "base_footprint")
        prev_yaw = tf_to_yaw(cur) if cur is not None else 0.0
        accum = 0.0
        t0 = time.monotonic()
        last_vis = 0.0
        try:
            while not rospy.is_shutdown():
                scan_age = time.monotonic() - scan_time[0]
                if scan_age > 5.0:
                    raise RuntimeError("LiDAR data stale during initial 360 scan")
                if scan_age > 1.5:
                    cmd_pub.publish(Twist())
                    time.sleep(0.05)
                    continue
                if state["all_min_m"] < 0.27:
                    print("[AUTO] Initial 360 scan stopped early: obstacle at %.2fm (< 0.27m)" % state["all_min_m"], flush=True)
                    break
                with tf_lock:
                    cur = _resolve_tf_chain(tf_edges, "map", "base_footprint")
                if cur is not None:
                    cur_yaw = tf_to_yaw(cur)
                    accum += abs(_angle_diff(cur_yaw, prev_yaw))
                    prev_yaw = cur_yaw
                    if accum >= 2.0 * math.pi:
                        break
                if (time.monotonic() - t0) >= 28.0:
                    break
                tw = Twist()
                tw.angular.z = 0.24
                cmd_pub.publish(tw)
                if (time.monotonic() - last_vis) >= 0.25:
                    overlay("scan360", "initial 360 scan")
                    last_vis = time.monotonic()
                time.sleep(0.05)
        finally:
            stop_wheels()
        time.sleep(0.4)


def resolve_loops(command, loops):
    """Resolve default patrol loop count (`0` infinite in auto mode, `1` in patrol-pick)."""
    if loops is not None:
        return int(loops)
    return 0 if command == "auto" else 1


def main():
    args = parse_args()
    if args.self_check:
        self_check()
        return

    ROOT.mkdir(parents=True, exist_ok=True)
    if not re.fullmatch(r"[A-Za-z0-9_-]+", args.name):
        raise SystemExit("Invalid map name: %s" % args.name)
    args.loops = resolve_loops(args.command, args.loops)
    if (
        min(args.spacing, args.clearance, args.timeout, args.explore_timeout, args.min_frontier) <= 0
        or args.loops < 0
        or args.start_delay < 0
        or args.pullout_dist < 0
        or args.arena_margin < 0
        or args.drop_zone_radius <= 0
        or args.pick_search_timeout <= 0
        or args.back_off < 0
        or (args.wrist_exposure != "auto" and int(args.wrist_exposure) < 0)
        or args.marker_size <= 0
        or args.basket_stop_dist <= 0
        or args.basket_front_stop <= 0
        or args.basket_max_yaw_deg <= 0
        or args.basket_exclude_radius < 0
    ):
        raise SystemExit("Invalid numeric settings")

    prefix = ROOT / args.name
    yaml_path = prefix.with_suffix(".yaml")
    pgm_path = prefix.with_suffix(".pgm")
    finish_flag = ROOT / "finish_map.flag"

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

    if args.command == "finish-map":
        mode_txt = (ROOT / "mission.mode").read_text().strip() if (ROOT / "mission.mode").exists() else ""
        if mode_txt != "auto " + args.name:
            raise RuntimeError("finish-map requires matching active auto map name (%s)" % args.name)
        finish_flag.write_text("1")
        print("[AUTO] Requested finish-map transition for %s" % args.name, flush=True)
        return

    if args.command == "save":
        mode_txt = (ROOT / "mission.mode").read_text().strip() if (ROOT / "mission.mode").exists() else ""
        if mode_txt == "auto " + args.name:
            finish_flag.write_text("1")
            print("[AUTO] Triggered finish-map & map save for %s" % args.name, flush=True)
            return
        if mode_txt != "explore-pick " + args.name:
            raise RuntimeError("Save requires matching active explore-pick or auto map name")
        subprocess.run(["rosnode", "kill", "/explore"], check=False)
        _save_slam_map(prefix)
        return

    lock = open(str(ROOT / "mission.lock"), "w")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    (ROOT / "mission.pid").write_text(str(os.getpid()))
    (ROOT / "mission.mode").write_text(args.command + " " + args.name)
    if finish_flag.exists():
        finish_flag.unlink()

    gp, gmb = _load_team2_modules()
    if args.garment_engine and os.path.isfile(args.garment_engine):
        gp.GARMENT_DETECTOR = gp.TrtGarmentDetector(args.garment_engine)
        blank = np.zeros((480, 640, 3), np.uint8)
        gp.GARMENT_DETECTOR(blank)  # first call pays CUDA warm-up
        t_y = time.time()
        gp.GARMENT_DETECTOR(blank)
        print("[YOLO] garment gate ON: %s (%.0f ms/frame)" % (args.garment_engine, 1000 * (time.time() - t_y)), flush=True)
    else:
        print("[YOLO] garment gate OFF (no engine at %r): colour-only detection" % args.garment_engine, flush=True)
    child = None
    explore_proc = None
    client = None
    cmd_pub = None
    try:
        if args.command == "explore-pick" and (yaml_path.exists() or pgm_path.exists()):
            raise RuntimeError("Map %s exists; choose a new name." % args.name)
        if args.command == "patrol-pick" and (not yaml_path.exists() or not pgm_path.exists() or args.pose is None):
            raise RuntimeError("Saved map in ~/.ros/team2_mission and --pose X Y YAW required.")

        common_args = [
            "sim:=" + str(args.sim).lower(),
            "web_video:=" + ("false" if args.no_web_video else "true"),
            "rosbridge:=" + ("true" if args.rosbridge else "false"),
        ]
        if args.command == "auto":
            for p_old in (yaml_path, pgm_path):
                if p_old.exists():
                    bak = p_old.with_suffix(".bak" + p_old.suffix)
                    p_old.replace(bak)
                    print("[AUTO] Backed up previous map file to %s" % bak.name, flush=True)
            launch_cmd = ["roslaunch", "team2_autonomous_mission", "slam_patrol.launch"] + common_args
        else:
            launch_name = "explore_and_pick.launch" if args.command == "explore-pick" else "patrol_and_pick.launch"
            launch_arg = ("prefix:=" + str(prefix)) if args.command == "explore-pick" else ("map_file:=" + str(yaml_path))
            launch_cmd = ["roslaunch", "team2_autonomous_mission", launch_name, launch_arg] + common_args

        child = subprocess.Popen(launch_cmd, start_new_session=True)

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
        from sensor_msgs.msg import CameraInfo, Image, LaserScan
        from tf2_msgs.msg import TFMessage
        from visualization_msgs.msg import MarkerArray

        deadline = time.monotonic() + 45.0
        while not rosgraph.is_master_online():
            if child.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("ROS master unavailable")
            time.sleep(0.5)

        rospy.init_node("team2_mission", disable_signals=True)
        cmd_pub = rospy.Publisher("/jetauto_controller/cmd_vel", Twist, queue_size=1)
        joints_pub = rospy.Publisher("/servo_controllers/port_id_1/multi_id_pos_dur", MultiRawIdPosDur, queue_size=1)
        debug_pub = rospy.Publisher("~image_result", Image, queue_size=1)
        baskets_pub = rospy.Publisher("/team2_mission/baskets", MarkerArray, queue_size=1, latch=True)
        basket_reg = BasketRegistry(confirm_hits=2)
        cam_info_ctx = {"K": None, "D": None}
        client = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
        if not client.wait_for_server(rospy.Duration(45)):
            raise RuntimeError("move_base unavailable")

        latest = {}
        latest_ts = {}
        latest_lock = threading.Lock()
        state = {
            "near": 0, "scan_blocked": False, "scan_ts": 0.0,
            "front_min_m": 0.30, "back_min_m": 0.40, "all_min_m": 0.30,
            "orb_front_min_m": 0.30, "best_open_angle": 0.0,
            "scan_tf_ready": False, "scan_frame": "lidar_frame", "lidar_yaw_deg": 0.0,
        }
        scan_time = [0.0]

        tf_edges = {}
        tf_lock = threading.Lock()
        latest_map = [None]
        map_lock = threading.Lock()

        def tf_cb(msg):
            with tf_lock:
                for tr in msg.transforms:
                    key = (tr.header.frame_id.lstrip("/"), tr.child_frame_id.lstrip("/"))
                    t_v = tr.transform.translation
                    r_q = tr.transform.rotation
                    tf_edges[key] = (t_v.x, t_v.y, t_v.z, r_q.x, r_q.y, r_q.z, r_q.w)

        def map_cb(msg):
            with map_lock:
                latest_map[0] = msg

        def img_cb(topic):
            def _cb(m):
                with latest_lock:
                    latest[topic] = m
                    latest_ts[topic] = time.monotonic()
            rospy.Subscriber(topic, Image, _cb, queue_size=1, buff_size=2 ** 24)

        def cam_info_cb(msg):
            if len(msg.K) == 9:
                k_arr = np.array(msg.K, dtype=np.float64).reshape((3, 3))
                if gp.is_valid_camera_k(k_arr, msg.width, msg.height):
                    cam_info_ctx["K"] = k_arr
                    cam_info_ctx["D"] = np.array(msg.D, dtype=np.float64).reshape((-1, 1)) if len(msg.D) else None

        rospy.Subscriber("/tf", TFMessage, tf_cb, queue_size=50)
        rospy.Subscriber("/tf_static", TFMessage, tf_cb, queue_size=20)
        rospy.Subscriber("/map", OccupancyGrid, map_cb, queue_size=2)
        rospy.Subscriber(gp.ORB_CAM_INFO, CameraInfo, cam_info_cb, queue_size=1)
        if not args.no_pick:
            for t in (gp.ORB_RGB, gp.ORB_DEPTH, gp.WRIST):
                img_cb(t)

        def scan_cb(msg):
            scan_time[0] = time.monotonic()
            arr = np.asarray(msg.ranges, dtype=np.float32)
            if arr.size == 0:
                return
            frame_id = (msg.header.frame_id or "lidar_frame").lstrip("/")
            state["scan_frame"] = frame_id
            with tf_lock:
                tf_lidar = _resolve_tf_chain(tf_edges, "base_footprint", frame_id)
            if tf_lidar is None:
                state["scan_tf_ready"] = False
                return
            cl = compute_base_scan_clearances(
                arr, msg.angle_min, msg.angle_increment, msg.range_min, tf_lidar,
                scan_min_m=gp.SCAN_MIN_M, scan_max_m=gp.SCAN_MAX_M,
            )
            state["scan_tf_ready"] = True
            state["lidar_yaw_deg"] = math.degrees(tf_to_yaw(tf_lidar))
            state["all_min_m"] = cl["all_min_m"]
            state["back_min_m"] = cl["back_min_m"]
            state["best_open_angle"] = cl["best_open_angle"]
            state["front_min_m"] = cl["front_min_m"] if cl["front_min_m"] is not None else state.get("orb_front_min_m", 0.30)
            state["scan_blocked"] = cl["front_hits"] >= gp.SCAN_HITS
            state["scan_ts"] = time.time()

        rospy.Subscriber(gp.SCAN_TOPIC, LaserScan, scan_cb, queue_size=1)

        t_scan_wait = time.monotonic() + 25.0
        while scan_time[0] == 0.0 and time.monotonic() < t_scan_wait and not rospy.is_shutdown():
            if child.poll() is not None:
                raise RuntimeError("Navigation launch exited before /scan became active")
            time.sleep(0.1)
        if scan_time[0] == 0.0:
            raise RuntimeError("LiDAR data stale (/scan missing; check /dev/lidar and USB power/control)")

        if not args.no_web_video:
            host = os.environ.get("ROS_HOSTNAME") or os.environ.get("ROS_IP") or "10.29.174.240"
            print("[MISSION] Overlay stream: http://%s:8080/stream_viewer?topic=/team2_mission/image_result" % host, flush=True)

        wrist_floor_lab = None
        orb_floor_lab = None
        if not args.no_pick:
            t_end = time.monotonic() + 15.0
            while len(latest) < 3 and time.monotonic() < t_end and not rospy.is_shutdown():
                time.sleep(0.1)
            if len(latest) < 3:
                raise RuntimeError("Missing cameras for garment pick: %s" % sorted({gp.ORB_RGB, gp.ORB_DEPTH, gp.WRIST} - set(latest)))
            gp.send_arm_pose(joints_pub, gmb.J1_CENTER, gmb.POSE_OBSERVE_WRIST, gmb.GRIPPER_MIN, 2)
            time.sleep(2.5)
            if args.command != "auto":
                wrist_floor_lab, orb_floor_lab = _calibrate_floor_labs(args, gp, latest, latest_lock)

        if args.command == "explore-pick":
            print("[EXPLORE-PICK] Exploring & scanning for garments...", flush=True)
            gate = TemporalGarmentGate(orb_hits_req=2, wri_hits_req=2, max_dx=95.0, max_dy=60.0, miss_grace=1) if gp.GARMENT_DETECTOR is not None else TemporalGarmentGate()
            exp_t0 = time.monotonic()
            while child.poll() is None and not rospy.is_shutdown():
                if (time.monotonic() - exp_t0) > 15.0 and (time.monotonic() - scan_time[0]) > 4.0:
                    raise RuntimeError("LiDAR data stale (/scan missing; check /dev/lidar and USB power/control)")
                if yaml_path.exists() and pgm_path.exists() and yaml_path.stat().st_size and pgm_path.stat().st_size:
                    time.sleep(1.5)
                    print("[EXPLORE-PICK] Exploration map saved:", yaml_path, flush=True)
                    return
                if not args.no_pick:
                    with latest_lock:
                        orb_m = latest.get(gp.ORB_RGB)
                        dep_m = latest.get(gp.ORB_DEPTH)
                        wri_m = latest.get(gp.WRIST)
                    if orb_m is not None and dep_m is not None and wri_m is not None:
                        orb = gp.ros_image_to_bgr(orb_m)
                        wrist = gp.ros_image_to_bgr(wri_m)
                        depth = gp.ros_depth_to_m(dep_m)
                        if orb is not None and wrist is not None and depth is not None:
                            g_o, orb_rej = gp.find_orbbec(orb, depth, floor_lab=orb_floor_lab, edge_margin=6, return_debug=True)
                            g_w = gp.find_wrist(wrist, floor_lab=wrist_floor_lab, min_y=gp.WRIST_MIN_Y)
                            trig = gate.update(g_o, g_w)
                            note = "explore orb=%d/%d wri=%d/%d" % (gate.orb_hits, gate.orb_hits_req, gate.wri_hits, gate.wri_hits_req)
                            _publish_overlay(
                                cv2, debug_pub, Image, orb, wrist, g_o, g_w,
                                (gp.draw, "Orbbec [explore]", gp.draw_rejects), "wrist [explore]", note, orb_rej=orb_rej,
                            )
                            if trig:
                                print("[EXPLORE-PICK] Garment spotted! Stopping explore & move_base...", flush=True)
                                subprocess.run(["rosnode", "kill", "/explore"], check=False)
                                client.cancel_all_goals()
                                client.wait_for_result(rospy.Duration(3.0))
                                picked, picked_color = _run_approach_and_pick(
                                    args, gp, gmb, rospy, latest, latest_lock, joints_pub, cmd_pub, debug_pub, state,
                                    wrist_floor_lab, Image, Twist, orb_floor_lab=orb_floor_lab,
                                    search_timeout=args.pick_search_timeout,
                                )
                                print("[EXPLORE-PICK] Pick result=%s color=%s; saving map to %s..." % (picked, picked_color, prefix), flush=True)
                                _save_slam_map(prefix)
                                return
                time.sleep(0.2)
            raise RuntimeError("Exploration exited before map save or garment pick")

        if args.command == "auto":
            # Phase 0: confirm map->base_footprint TF and wait for start gate
            if _lookup_tf_blocking(tf_edges, tf_lock, rospy, timeout_s=10.0) is None:
                raise RuntimeError("Missing TF map->base_footprint before auto mapping")

            if args.wait_enter:
                print("[AUTO] Phase 0: Ready at (0, 0). Press Enter to start autonomous mapping...", flush=True)
                input()
            elif args.start_delay > 0:
                print("[AUTO] Phase 0: Starting autonomous mapping in %.1fs..." % args.start_delay, flush=True)
                delay_end = time.monotonic() + args.start_delay
                while time.monotonic() < delay_end and not rospy.is_shutdown():
                    if child.poll() is not None:
                        raise RuntimeError("SLAM navigation launch exited during startup countdown")
                    time.sleep(0.25)

            _startup_pullout_and_scan(
                args, gp, rospy, cv2, cmd_pub, debug_pub, latest, latest_lock, state, scan_time, tf_edges, tf_lock, Image, Twist
            )
            post_pullout_tf = _lookup_tf_blocking(tf_edges, tf_lock, rospy, timeout_s=3.0)
            home_fallback = (
                (post_pullout_tf[0], post_pullout_tf[1], tf_to_yaw(post_pullout_tf))
                if post_pullout_tf is not None
                else (0.0, 0.0, 0.0)
            )
            if not args.no_pick:
                wrist_floor_lab, orb_floor_lab = _calibrate_floor_labs(args, gp, latest, latest_lock)

            # Phase 1: frontier exploration with explore_lite (no sensor restart afterwards)
            print("[AUTO] Phase 1: Autonomous mapping (timeout=%.0fs, min_frontier=%.2fm)..." % (args.explore_timeout, args.min_frontier), flush=True)
            explore_proc = subprocess.Popen(
                [
                    "roslaunch", "team2_autonomous_mission", "explore_only.launch",
                    "prefix:=" + str(prefix),
                    "min_frontier_size:=" + str(args.min_frontier),
                ],
                start_new_session=True,
            )
            exp_t0 = time.monotonic()
            stop_reason = None
            last_overlay = 0.0
            while not rospy.is_shutdown():
                if child.poll() is not None:
                    raise RuntimeError("SLAM navigation launch exited during mapping")
                if (time.monotonic() - scan_time[0]) > 4.0:
                    raise RuntimeError("LiDAR data stale during auto mapping")
                if finish_flag.exists():
                    finish_flag.unlink()
                    stop_reason = "finish-map command"
                    break
                if explore_proc.poll() is not None:
                    stop_reason = "frontier exploration completed (exit %d)" % explore_proc.returncode
                    break
                if yaml_path.exists() and pgm_path.exists() and yaml_path.stat().st_size > 0 and pgm_path.stat().st_size > 0:
                    time.sleep(0.5)
                    stop_reason = "explore_lite saved completed map"
                    break
                if (time.monotonic() - exp_t0) >= args.explore_timeout:
                    stop_reason = "explore-timeout %.0fs reached" % args.explore_timeout
                    break
                if not args.no_pick and (time.monotonic() - last_overlay) >= 0.3:
                    markers = _scan_and_update_baskets(
                        args, gp, latest, latest_lock, cam_info_ctx, tf_edges, tf_lock,
                        basket_reg, baskets_pub, rospy, latest_ts=latest_ts,
                    )
                    with latest_lock:
                        orb_m = latest.get(gp.ORB_RGB)
                        wri_m = latest.get(gp.WRIST)
                    if orb_m is not None and wri_m is not None:
                        orb = gp.ros_image_to_bgr(orb_m)
                        wrist = gp.ros_image_to_bgr(wri_m)
                        if orb is not None and wrist is not None:
                            rem = max(0.0, args.explore_timeout - (time.monotonic() - exp_t0))
                            _publish_overlay(
                                cv2, debug_pub, Image, orb, wrist, None, None,
                                (gp.draw, "Orbbec [mapping]"), "wrist [mapping]",
                                "Phase 1 mapping (%.0fs left, bsk=%d)" % (rem, len(basket_reg.baskets)),
                                aruco_markers=markers, draw_aruco=gp.draw_aruco_markers,
                            )
                            last_overlay = time.monotonic()
                time.sleep(0.25)

            if rospy.is_shutdown():
                return

            print("[AUTO] Stopping /explore (%s)..." % (stop_reason or "done"), flush=True)
            subprocess.run(["rosnode", "kill", "/explore"], check=False)
            _stop_process_tree(explore_proc)
            explore_proc = None
            client.cancel_all_goals()
            client.wait_for_result(rospy.Duration(3.0))
            if yaml_path.exists() and pgm_path.exists() and yaml_path.stat().st_size > 0 and pgm_path.stat().st_size > 0:
                print("[AUTO] Using map saved by explore_lite: %s.{yaml,pgm}" % prefix, flush=True)
            else:
                _save_slam_map(prefix)
                print("[AUTO] Saved map to %s.{yaml,pgm}" % prefix, flush=True)
            print(
                "[AUTO] Phase 1 baskets discovered: ID0(light)=%s ID1(dark)=%s"
                % (basket_reg.get(0) is not None, basket_reg.get(1) is not None),
                flush=True,
            )

            # Phase 2: optional return to origin (0, 0, 0)
            if args.return_origin:
                print("[AUTO] Phase 2: Returning to origin (0.0, 0.0, 0.0)...", flush=True)
                ok_home = _move_to_pose(
                    client, MoveBaseGoal, GoalStatus, rospy, 0.0, 0.0, 0.0, args.timeout, scan_time,
                    on_tick=lambda: None if args.no_pick else _publish_passive_overlay(
                        cv2, gp, debug_pub, Image, latest, latest_lock,
                        "Orbbec [origin]", "wrist [origin]", "Phase 2 returning to (0,0,0)",
                    ),
                )
                print("[AUTO] Return to origin %s" % ("succeeded" if ok_home else "timed out; starting patrol from current pose"), flush=True)

            # Phase 3: enter serpentine patrol on live /map while sensors keep streaming
            with map_lock:
                m = latest_map[0]
            if m is None:
                m = rospy.wait_for_message("/map", OccupancyGrid, timeout=15)
            origin = m.info.origin
            res = m.info.resolution
            if abs(origin.orientation.z) > 1e-6 or abs(origin.orientation.w - 1.0) > 1e-6:
                raise RuntimeError("Rotated maps not supported")
            x0, y0 = origin.position.x, origin.position.y
            grid = np.array(m.data).reshape(m.info.height, m.info.width)
            tf_cur = _lookup_tf_blocking(tf_edges, tf_lock, rospy, timeout_s=5.0)
            if tf_cur is None:
                raise RuntimeError("Missing TF map->base_footprint before patrol")
            start_rc = (math.floor((tf_cur[1] - y0) / res), math.floor((tf_cur[0] - x0) / res))
            rospy.wait_for_service("/move_base/make_plan", timeout=20)
            plan_srv = rospy.ServiceProxy("/move_base/make_plan", GetPlan)
            print("[AUTO] Phase 3: Entering looping patrol from (%.2f, %.2f)..." % (tf_cur[0], tf_cur[1]), flush=True)
            _run_patrol_loop(
                args, gp, gmb, rospy, cv2, client, plan_srv, MoveBaseGoal, GoalStatus, PoseStamped, Image, Twist,
                grid, x0, y0, res, start_rc, joints_pub, cmd_pub, debug_pub, latest, latest_lock, state, scan_time,
                tf_edges, tf_lock, wrist_floor_lab, orb_floor_lab, home_fallback=home_fallback,
                latest_map=latest_map, map_lock=map_lock, latest_ts=latest_ts,
                cam_info_ctx=cam_info_ctx, basket_reg=basket_reg, baskets_pub=baskets_pub,
            )
            return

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
        start_rc = (math.floor((pos.y - y0) / res), math.floor((pos.x - x0) / res))
        rospy.wait_for_service("/move_base/make_plan", timeout=20)
        plan_srv = rospy.ServiceProxy("/move_base/make_plan", GetPlan)
        _run_patrol_loop(
            args, gp, gmb, rospy, cv2, client, plan_srv, MoveBaseGoal, GoalStatus, PoseStamped, Image, Twist,
            grid, x0, y0, res, start_rc, joints_pub, cmd_pub, debug_pub, latest, latest_lock, state, scan_time,
            tf_edges, tf_lock, wrist_floor_lab, orb_floor_lab,
            latest_map=latest_map, map_lock=map_lock, latest_ts=latest_ts,
            cam_info_ctx=cam_info_ctx, basket_reg=basket_reg, baskets_pub=baskets_pub,
        )

    except KeyboardInterrupt:
        print("Stopping mission", flush=True)
    finally:
        if client is not None:
            client.cancel_all_goals()
        if cmd_pub is not None:
            for _ in range(5):
                cmd_pub.publish(Twist())
                time.sleep(0.05)
        _stop_process_tree(explore_proc)
        _stop_process_tree(child)
        for p_tmp in (ROOT / "mission.pid", ROOT / "mission.mode", finish_flag):
            if p_tmp.exists():
                p_tmp.unlink()


if __name__ == "__main__":
    main()
