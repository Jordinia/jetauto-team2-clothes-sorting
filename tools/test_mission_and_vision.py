#!/usr/bin/env python3
"""Offline regression test suite for Team 2 vision false-positive filtering and auto map->patrol->pick logic."""
import ast
import importlib.util
import math
import pathlib
import sys
import tempfile
import unittest

import cv2
import numpy as np

REPO = pathlib.Path(__file__).resolve().parents[1]
MISSION_SCRIPT = REPO / "team2_autonomous_mission" / "scripts" / "team2_mission.py"
PICK_SCRIPT = REPO / "team2_garment_pick.py"
BACKUP_SCRIPT = REPO / "team2_garment_macro_backup.py"
MANUAL_DIR = REPO / "dataset" / "manual"


def _load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


gp = _load_module("team2_garment_pick", PICK_SCRIPT)
gmb = _load_module("team2_garment_macro_backup", BACKUP_SCRIPT)
tm = _load_module("team2_mission", MISSION_SCRIPT)


def _synthetic_floor_depth():
    v_rows = np.arange(480, dtype=np.float32)[:, None]
    depth = np.where(
        v_rows > gp.ORB_K[3] + 5.0,
        gp.ORB_K[1] * gp.ORB_HEIGHT / np.maximum(1.0, v_rows - gp.ORB_K[3]),
        3.5,
    ).astype(np.float32)
    return np.broadcast_to(depth, (480, 640)).copy()


class TestPython36Compatibility(unittest.TestCase):
    def test_no_py38_syntax_or_subproc_flags(self):
        for script in (PICK_SCRIPT, BACKUP_SCRIPT, MISSION_SCRIPT):
            src = script.read_text(encoding="utf-8")
            tree = ast.parse(src, filename=str(script))
            if hasattr(ast, "NamedExpr"):
                walrus = [n for n in ast.walk(tree) if isinstance(n, ast.NamedExpr)]
                self.assertEqual(walrus, [], "Python 3.6 forbids := in %s" % script.name)
            self.assertNotIn("capture_output=", src, "Python 3.6 forbids capture_output in %s" % script.name)


class TestOrbbecAndWristVision(unittest.TestCase):
    def test_real_rgbd_shirt_detected_and_background_rejected(self):
        rgb_path = MANUAL_DIR / "depth_cam_rgb_20261124_111213_772.jpg"
        dep_path = MANUAL_DIR / "depth_cam_depth_20261124_111213_772.png"
        self.assertTrue(rgb_path.exists() and dep_path.exists())

        rgb = cv2.imread(str(rgb_path), cv2.IMREAD_COLOR)
        raw_depth = cv2.imread(str(dep_path), cv2.IMREAD_UNCHANGED)
        depth_m = raw_depth.astype(np.float32) * 0.001

        g, rej = gp.find_orbbec(rgb, depth_m, edge_margin=6, return_debug=True)
        self.assertIsNotNone(g, "Expected real shirt detection, rej=%s" % (rej,))
        self.assertEqual(g["color"], "light")
        self.assertTrue(250 <= g["cx"] <= 360 and 350 <= g["cy"] <= 400, g)
        self.assertTrue(1.4 <= g["z_med"] <= 1.9, g)
        self.assertGreater(len(rej), 0, "Expected background decoys to produce debug reject tags")

        # Mask out the true shirt box with surrounding wooden floor color; verify zero false positives
        x, y, bw, bh = g["box"]
        floor_rgb = rgb.copy()
        floor_patch = np.median(rgb[405:440, 220:400].reshape(-1, 3), axis=0).astype(np.uint8)
        floor_rgb[max(0, y - 6):min(480, y + bh + 6), max(0, x - 6):min(640, x + bw + 6)] = floor_patch
        g_bg, rej_bg = gp.find_orbbec(floor_rgb, depth_m, edge_margin=6, return_debug=True)
        self.assertIsNone(g_bg, "False positive after masking real shirt: %s (rej=%s)" % (g_bg, rej_bg))

    def test_real_non_garment_orbbec_frames_return_none(self):
        for fname in (
            "depth_cam_rgb_20261123_113819_973.jpg",
            "depth_cam_rgb_20261123_113824_332.jpg",
            "depth_cam_rgb_20261123_122927_116.jpg",
            "depth_cam_rgb_20261123_123054_556.jpg",
        ):
            rgb = cv2.imread(str(MANUAL_DIR / fname), cv2.IMREAD_COLOR)
            self.assertIsNotNone(rgb, fname)
            self.assertIsNone(gp.find_orbbec(rgb, edge_margin=6), fname)

    def test_real_wrist_frames_smoke(self):
        frames = sorted(MANUAL_DIR.glob("usb_cam_*.jpg"))
        self.assertGreater(len(frames), 0)
        for p in frames:
            bgr = cv2.imread(str(p), cv2.IMREAD_COLOR)
            res = gp.find_wrist(bgr, min_y=gp.WRIST_MIN_Y)
            self.assertTrue(res is None or ("cx" in res and "cy" in res and res["cy"] >= gp.WRIST_MIN_Y), (p.name, res))

    def test_synthetic_orbbec_rejection_reasons(self):
        floor = np.full((480, 640, 3), (60, 85, 125), np.uint8)
        fdepth = _synthetic_floor_depth()

        # 1. no-depth specular glare at far range
        img = floor.copy()
        cv2.rectangle(img, (250, 355), (370, 395), (235, 235, 235), -1)
        d_nd = fdepth.copy()
        d_nd[340:420, 230:400] = 0.0
        g, rej = gp.find_orbbec(img, d_nd, return_debug=True)
        self.assertIsNone(g)
        self.assertTrue(any(r == "no-depth" for _, r in rej), rej)

        # 2. attached baseboard/chair leg above bright bottom blob
        d_att = fdepth.copy()
        d_att[315:395, 245:375] = 1.60
        g, rej = gp.find_orbbec(img, d_att, return_debug=True)
        self.assertIsNone(g)
        self.assertTrue(any(r == "attached" for _, r in rej), rej)

        # 3. closer wall patch triggers tall rejection & overly deep floor triggers below rejection
        d_tall_wall = fdepth.copy()
        d_tall_wall[355:395, 250:370] = 0.85
        g, rej = gp.find_orbbec(img, d_tall_wall, return_debug=True)
        self.assertIsNone(g)
        self.assertTrue(any(r == "tall" for _, r in rej), rej)

        d_below = fdepth.copy()
        d_below[355:395, 250:370] = 2.50
        g, rej = gp.find_orbbec(img, d_below, return_debug=True)
        self.assertIsNone(g)
        self.assertTrue(any(r == "below" for _, r in rej), rej)

        # 4. tall vertical obstacle
        d_tall = fdepth.copy()
        d_tall[355:395, 250:370] = 1.55
        d_tall[320:355, 250:370] = 1.56
        g, rej = gp.find_orbbec(img, d_tall, return_debug=True)
        self.assertIsNone(g)

        # 5. edge margin guard
        edge_img = floor.copy()
        cv2.rectangle(edge_img, (0, 350), (95, 395), (235, 235, 235), -1)
        g, rej = gp.find_orbbec(edge_img, fdepth, edge_margin=6, return_debug=True)
        self.assertIsNone(g)
        self.assertTrue(any(r == "edge" for _, r in rej), rej)


class TestMissionHelpersAndAutoLifecycle(unittest.TestCase):
    def test_arena_mask_and_world_gate(self):
        grid = np.full((30, 30), -1, dtype=np.int8)
        grid[2:22, 2:22] = 0
        grid[1, 1:23] = 100
        grid[22, 1:23] = 100
        grid[1:23, 1] = 100
        grid[1:23, 22] = 100
        # Disconnected pocket outside cardboard wall
        grid[24:28, 24:28] = 0

        mask = tm.build_arena_mask(grid, 0.05, (6, 6), wall_margin=0.15)
        self.assertIsNotNone(mask)
        self.assertTrue(mask[10, 10])
        self.assertFalse(mask[26, 26], "Outside pocket must not be inside arena mask")
        self.assertFalse(mask[2, 2], "Cells adjacent to wall should be eroded")

        # Robot at (0.5, 0.5) yaw=0 looking inside vs through wall
        self.assertTrue(tm.is_in_arena(mask, 0.0, 0.0, 0.05, 0.45, 0.45, 0.0, 0.30, 0.0))
        self.assertFalse(tm.is_in_arena(mask, 0.0, 0.0, 0.05, 0.45, 0.45, 0.0, 0.90, 0.0))
        self.assertFalse(tm.is_in_arena(mask, 0.0, 0.0, 0.05, 0.45, 0.45, 0.0, 2.00, 0.0))

    def test_waypoint_yaws_serpentine(self):
        pts = [(4, 4), (4, 14), (10, 14), (10, 4)]
        yaws = tm.waypoint_yaws(pts, 0.0, 0.0, 0.05)
        self.assertEqual(len(yaws), len(pts))
        self.assertAlmostEqual(yaws[0], 0.0, places=5)
        self.assertAlmostEqual(yaws[1], math.pi / 2.0, places=5)
        self.assertAlmostEqual(abs(yaws[2]), math.pi, places=5)
        self.assertAlmostEqual(yaws[3], yaws[2], places=5)

    def test_temporal_gate_rejects_oscillation_and_locks_stable_target(self):
        gate = tm.TemporalGarmentGate(orb_hits_req=4, wri_hits_req=3, max_dx=70.0, max_dy=45.0)
        # Jumping decoys across frames must keep resetting hit counter to 1
        self.assertFalse(gate.update({"cx": 80, "cy": 380, "color": "light"}, None))
        self.assertFalse(gate.update({"cx": 420, "cy": 370, "color": "light"}, None))
        self.assertEqual(gate.orb_hits, 1)
        self.assertFalse(gate.update({"cx": 420, "cy": 370, "color": "dark"}, None))
        self.assertEqual(gate.orb_hits, 1)

        # Stable shirt across 4 consecutive frames triggers
        trig = False
        for dx in (0, 6, -4, 5):
            trig = gate.update({"cx": 300 + dx, "cy": 375, "color": "light"}, None)
        self.assertTrue(trig)
        self.assertEqual(gate.orb_hits, 4)

    def test_resolve_loops_and_finish_map_flag(self):
        self.assertEqual(tm.resolve_loops("auto", None), 0)
        self.assertEqual(tm.resolve_loops("patrol-pick", None), 1)
        self.assertEqual(tm.resolve_loops("auto", 2), 2)

        with tempfile.TemporaryDirectory() as tmp:
            old_root = tm.ROOT
            old_argv = sys.argv[:]
            try:
                tm.ROOT = pathlib.Path(tmp)
                (tm.ROOT / "mission.mode").write_text("auto arena_day2")
                sys.argv = ["team2_mission.py", "finish-map", "arena_day2"]
                tm.main()
                self.assertTrue((tm.ROOT / "finish_map.flag").exists())

                (tm.ROOT / "finish_map.flag").unlink()
                sys.argv = ["team2_mission.py", "save", "arena_day2"]
                tm.main()
                self.assertTrue((tm.ROOT / "finish_map.flag").exists())
            finally:
                tm.ROOT = old_root
                sys.argv = old_argv

    def test_post_pick_drop_zone_and_drop_sequence(self):
        self.assertEqual(tm.resolve_post_pick("auto", False, False, False, False, False), (True, True, True))
        self.assertEqual(tm.resolve_post_pick("auto", False, True, False, False, False), (False, False, True))
        self.assertEqual(tm.resolve_post_pick("auto", False, False, True, False, False), (True, False, True))
        self.assertEqual(tm.resolve_post_pick("auto", False, False, False, False, True), (True, True, False))
        self.assertEqual(tm.resolve_post_pick("patrol-pick", False, False, False, False, False), (False, False, False))
        self.assertEqual(tm.resolve_post_pick("patrol-pick", True, False, False, True, False), (True, True, True))

        zones = [(0.35, 0.0)]
        self.assertTrue(tm.is_in_drop_zone(zones, 0.55, 0.0, 0.0, 0.0, 0.40, 0.0))
        self.assertFalse(tm.is_in_drop_zone(zones, 0.55, 0.0, 0.0, 0.0, 1.40, 0.0))
        self.assertFalse(tm.is_in_drop_zone([], 0.55, 0.0, 0.0, 0.0, 0.40, 0.0))

        # Test execute_drop_sequence end-to-end with stub ROS + servo msg modules
        import types
        published = []

        class StubMsgPkg(types.ModuleType):
            pass

        class RawIdPosDur(object):
            def __init__(self, id=0, position=0, duration=1):
                self.id = id
                self.position = position
                self.duration = duration

        class MultiRawIdPosDur(object):
            def __init__(self, id_pos_dur_list=None):
                self.id_pos_dur_list = id_pos_dur_list or []

        class StubPub(object):
            def publish(self, msg):
                published.append([(item.id, item.position, item.duration) for item in msg.id_pos_dur_list])

        class StubRospy(object):
            def sleep(self, _dt):
                return None

            def is_shutdown(self):
                return False

        pkg_root = StubMsgPkg("hiwonder_servo_msgs")
        pkg_msg = StubMsgPkg("hiwonder_servo_msgs.msg")
        pkg_msg.RawIdPosDur = RawIdPosDur
        pkg_msg.MultiRawIdPosDur = MultiRawIdPosDur
        prev_root = sys.modules.get("hiwonder_servo_msgs")
        prev_msg = sys.modules.get("hiwonder_servo_msgs.msg")
        try:
            sys.modules["hiwonder_servo_msgs"] = pkg_root
            sys.modules["hiwonder_servo_msgs.msg"] = pkg_msg
            ok = gp.execute_drop_sequence(StubRospy(), StubPub(), gp.DROP_POSES["basket"], 700, dur_s=2)
            self.assertTrue(ok)
        finally:
            if prev_root is None:
                sys.modules.pop("hiwonder_servo_msgs", None)
            else:
                sys.modules["hiwonder_servo_msgs"] = prev_root
            if prev_msg is None:
                sys.modules.pop("hiwonder_servo_msgs.msg", None)
            else:
                sys.modules["hiwonder_servo_msgs.msg"] = prev_msg

        self.assertEqual(len(published), 4)
        self.assertEqual(dict((sid, pos) for sid, pos, _ in published[0]), {1: 500, 2: 375, 3: 435, 4: 575, 5: 500, 10: 700})
        self.assertEqual(dict((sid, pos) for sid, pos, _ in published[1]), {1: 500, 2: 160, 3: 500, 4: 500, 5: 500, 10: 700})
        self.assertEqual(published[2], [(10, 200, 1)])
        self.assertEqual(dict((sid, pos) for sid, pos, _ in published[3]), {1: 500, 2: 700, 3: 15, 4: 215, 5: 500, 10: 200})

    def test_pullout_home_selection_wrist_gate_and_defaults(self):
        self.assertEqual(tm.choose_pullout_action(0.80, 0.25, 0.25, 0.0, 0.45), ("forward", 0.45))
        self.assertEqual(tm.choose_pullout_action(0.24, 0.90, 0.24, 1.4, 0.45), ("reverse", 0.45))
        self.assertEqual(tm.choose_pullout_action(0.32, 0.34, 0.32, -1.5, 0.45), ("turn_then_forward", -1.5))
        self.assertEqual(tm.choose_pullout_action(0.28, 0.18, 0.18, 0.0, 0.45), ("forward", 0.15))
        self.assertEqual(tm.choose_pullout_action(0.18, 0.19, 0.18, 0.0, 0.45), ("none", 0.0))

        grid = np.zeros((30, 30), dtype=np.int8)
        grid[0, :] = 100
        grid[:, 0] = 100
        mask = tm.build_arena_mask(grid, 0.05, (6, 6), wall_margin=0.22)
        self.assertEqual(tm.select_home_pose(mask, 0.0, 0.0, 0.05, (0.5, 0.5, 0.0)), (0.5, 0.5, 0.0))
        self.assertEqual(tm.select_home_pose(mask, -0.5, -0.5, 0.05, (0.5, 0.5, 0.0)), (0.0, 0.0, 0.0))

        gate = tm.TemporalGarmentGate()
        self.assertEqual(tm.WRIST_INTERRUPT_HITS, 2)
        self.assertFalse(gate.update(None, {"cx": 330, "cy": 260, "color": "dark"}))
        self.assertTrue(gate.update(None, {"cx": 332, "cy": 280, "color": "dark"}))
        self.assertEqual(gate.last_source, "wrist")
        gate.reset()
        self.assertIsNone(gate.last_source)

        old_argv = sys.argv[:]
        try:
            sys.argv = ["team2_mission.py", "auto", "arena_dec2"]
            parsed = tm.parse_args()
            self.assertAlmostEqual(parsed.clearance, 0.30)
            self.assertAlmostEqual(parsed.arena_margin, 0.10)
            self.assertAlmostEqual(parsed.drop_zone_radius, 0.35)
        finally:
            sys.argv = old_argv

    def test_lidar_tf_rotated_and_blind_sector_safety(self):
        # 180-deg yawed lidar_frame: lidar +/-pi points forward in base_footprint
        n = 360
        inc = (2.0 * math.pi) / n
        angs = -math.pi + np.arange(n, dtype=np.float32) * inc
        rng = np.full(n, 1.50, dtype=np.float32)
        rng[np.abs(angs) >= math.radians(150.0)] = 0.25  # wall straight ahead of chassis

        rot180 = (0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0)
        cl = tm.compute_base_scan_clearances(rng, float(angs[0]), float(inc), 0.10, rot180)
        self.assertIsNotNone(cl["front_min_m"])
        self.assertLess(cl["front_min_m"], 0.30)
        self.assertGreater(cl["back_min_m"], 1.20)
        act, param = tm.choose_pullout_action(cl["front_min_m"], cl["back_min_m"], cl["all_min_m"], cl["best_open_angle"], 0.45)
        self.assertEqual((act, param), ("reverse", 0.45))

        # Filtered/NaN blind rear mast sector must stay cautious (0.40, not 99.0) and never win best_open_angle
        rng_blind = np.full(n, 0.35, dtype=np.float32)
        rng_blind[np.abs(angs) >= math.radians(110.0)] = np.nan
        rng_blind[(angs >= math.radians(60.0)) & (angs <= math.radians(105.0))] = 2.20
        ident = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        cl_b = tm.compute_base_scan_clearances(rng_blind, float(angs[0]), float(inc), 0.10, ident)
        self.assertAlmostEqual(cl_b["back_min_m"], 0.40)
        self.assertTrue(math.radians(50.0) <= cl_b["best_open_angle"] <= math.radians(110.0), cl_b)

    def test_safe_backoff_map_clamp_and_new_cli_flags(self):
        grid = np.zeros((40, 40), dtype=np.int8)
        grid[1, :] = 100
        grid[:, 1] = 100
        grid[38, :] = 100
        grid[:, 38] = 100
        mask = tm.build_arena_mask(grid, 0.05, (20, 20), wall_margin=0.10)
        self.assertIsNotNone(mask)

        self.assertEqual(tm.safe_backoff_distance(mask, 0.0, 0.0, 0.05, 1.00, 1.00, 0.0, 0.30), 0.30)
        self.assertEqual(tm.safe_backoff_distance(mask, 0.0, 0.0, 0.05, 0.34, 1.00, 0.0, 0.30), 0.0)
        self.assertEqual(tm.safe_backoff_distance(mask, 0.0, 0.0, 0.05, 0.51, 1.00, 0.0, 0.30), 0.15)
        self.assertEqual(tm.safe_backoff_distance(mask, 0.0, 0.0, 0.05, 1.00, 1.62, -math.pi / 2.0, 0.30), 0.0)
        self.assertEqual(tm.safe_backoff_distance(mask, 0.0, 0.0, 0.05, 1.00, 1.00, 0.0, 0.0), 0.0)

        old_argv = sys.argv[:]
        try:
            sys.argv = ["team2_mission.py", "auto", "arena_dec4"]
            parsed = tm.parse_args()
            self.assertAlmostEqual(parsed.back_off, 0.30)
            self.assertEqual(parsed.wrist_exposure, 90)

            sys.argv = ["team2_mission.py", "auto", "arena_dec4", "--back-off", "0", "--wrist-exposure", "0"]
            parsed_off = tm.parse_args()
            self.assertAlmostEqual(parsed_off.back_off, 0.0)
            self.assertEqual(parsed_off.wrist_exposure, 0)
        finally:
            sys.argv = old_argv

    def test_aruco_detection_depth_and_pnp_fusion(self):
        self.assertTrue(hasattr(cv2, "aruco"), "WSL2 OpenCV should expose cv2.aruco")
        adict, _, _ = gp._get_aruco_detector()

        def draw_mk(canvas, mid, x0, y0, size_px=80):
            if hasattr(cv2.aruco, "generateImageMarker"):
                mk = cv2.aruco.generateImageMarker(adict, mid, size_px)
            else:
                mk = cv2.aruco.drawMarker(adict, mid, size_px)
            canvas[y0 : y0 + size_px, x0 : x0 + size_px] = cv2.cvtColor(mk, cv2.COLOR_GRAY2BGR)

        scene = np.full((480, 640, 3), (200, 200, 200), dtype=np.uint8)
        draw_mk(scene, 0, 120, 140, 80)   # Light basket ID 0
        draw_mk(scene, 1, 430, 150, 80)   # Dark basket ID 1
        draw_mk(scene, 7, 280, 50, 60)    # Non-basket ID 7 (must be ignored)

        depth = np.zeros((480, 640), dtype=np.float32)
        depth[140:220, 120:200] = 1.15    # Valid Orbbec depth >= 0.68 m for ID 0
        # Leave ID 1 depth at 0.0 so solvePnP fallback drives range

        dets = gp.detect_aruco_markers(scene, depth_m=depth, marker_size_m=0.10, target_ids=(0, 1))
        by_id = dict((d["id"], d) for d in dets)
        self.assertEqual(set(by_id.keys()), {0, 1})
        self.assertEqual(by_id[0]["color"], "light")
        self.assertEqual(by_id[1]["color"], "dark")
        self.assertAlmostEqual(by_id[0]["dist_z"], 1.15, places=2)
        self.assertEqual(by_id[0]["range_src"], "depth+pnp")
        self.assertIsNone(by_id[1]["depth_z"])
        self.assertIsNotNone(by_id[1]["pnp_z"])
        self.assertEqual(by_id[1]["range_src"], "pnp")
        vis = gp.draw_aruco_markers(scene.copy(), dets)
        self.assertEqual(vis.shape, scene.shape)

    def test_color_carry_side_and_basket_approach_cmd(self):
        self.assertEqual(gp.resolve_carry_j1(sort_color="light"), gp.J1_LEFT)
        self.assertEqual(gp.resolve_carry_j1(sort_color="dark"), gp.J1_RIGHT)
        self.assertEqual(gp.resolve_carry_j1(sort_color=None), gp.J1_RIGHT)
        self.assertIsNone(gp.resolve_carry_j1(sort_color="light", keep_center=True))

        self.assertEqual(gp.compute_basket_approach_cmd(320.0, 0.75), (0.0, 0.0, True))
        # Large lateral offset (>75 px): turn in place with vx=0 before moving forward
        vx_turn, wz_turn, set_turn = gp.compute_basket_approach_cmd(200.0, 1.30)
        self.assertFalse(set_turn)
        self.assertEqual(vx_turn, 0.0)
        self.assertGreaterEqual(wz_turn, 0.18)
        # Mild lateral offset + far: forward + turn simultaneously
        vx_go, wz_go, set_go = gp.compute_basket_approach_cmd(280.0, 1.10)
        self.assertFalse(set_go)
        self.assertGreaterEqual(vx_go, 0.06)
        self.assertGreaterEqual(wz_go, 0.18)

    def test_basket_registry_tracking_move_and_staging(self):
        reg = tm.BasketRegistry(confirm_hits=3, max_jump_m=0.45)
        det0 = [{"id": 0, "color": "light", "x_base": 1.20, "y_base": 0.0}]
        for i in range(2):
            chg, evs = reg.update_from_detections(det0, 0.0, 0.0, 0.0, now_ts=10.0 + i)
            self.assertFalse(chg)
            self.assertEqual(evs, [])
        chg, evs = reg.update_from_detections(det0, 0.0, 0.0, 0.0, now_ts=12.0)
        self.assertTrue(chg)
        self.assertEqual(len(evs), 1)
        b0 = reg.get(0)
        self.assertIsNotNone(b0)
        self.assertAlmostEqual(b0["x"], 1.20, places=2)
        self.assertTrue(reg.is_near_basket(1.10, 0.10, radius_m=0.45))
        self.assertFalse(reg.is_near_basket(0.20, 0.20, radius_m=0.45))

        # Staging pose inside walled arena (wall at y=0, basket at y=0.50 viewed from (0, 0.50))
        det0_mid = [{"id": 0, "color": "light", "x_base": 1.20, "y_base": 0.0}]
        reg_mid = tm.BasketRegistry(confirm_hits=1, max_jump_m=0.45)
        reg_mid.update_from_detections(det0_mid, 0.0, 0.50, 0.0, now_ts=12.0)
        grid = np.zeros((50, 50), dtype=np.int8)
        grid[0, :] = 100
        grid[:, 0] = 100
        grid[49, :] = 100
        grid[:, 49] = 100
        mask = tm.build_arena_mask(grid, 0.05, (10, 10), wall_margin=0.10)
        stg = reg_mid.compute_staging_pose(0, mask, 0.0, 0.0, 0.05, 0.10, 0.50, staging_dist=0.80)
        self.assertIsNotNone(stg)
        self.assertAlmostEqual(stg[0], 0.40, places=2)
        self.assertAlmostEqual(stg[1], 0.50, places=2)
        self.assertAlmostEqual(stg[2], 0.0, places=2)

        # Near bottom wall (y=0.0), staging rotates +15 deg inward into mask while facing basket
        stg_wall = reg.compute_staging_pose(0, mask, 0.0, 0.0, 0.05, 0.10, 0.10, staging_dist=0.80)
        self.assertIsNotNone(stg_wall)
        self.assertGreater(stg_wall[1], 0.15)
        self.assertLess(stg_wall[2], 0.0)

        # Basket moved > max_jump_m replaces old pose cleanly after 3 consistent observations
        det0_moved = [{"id": 0, "color": "light", "x_base": 1.00, "y_base": 0.80}]
        for _ in range(2):
            chg_m, evs_m = reg.update_from_detections(det0_moved, 0.50, 0.50, 0.0, now_ts=20.0)
            self.assertFalse(chg_m)
        chg_m, evs_m = reg.update_from_detections(det0_moved, 0.50, 0.50, 0.0, now_ts=21.0)
        self.assertTrue(chg_m)
        self.assertIn("moved", evs_m[0])
        self.assertAlmostEqual(reg.get(0)["x"], 1.50, places=2)
        self.assertAlmostEqual(reg.get(0)["y"], 1.30, places=2)

        self.assertTrue(reg.invalidate(0))
        self.assertIsNone(reg.get(0))

        old_argv = sys.argv[:]
        try:
            sys.argv = ["team2_mission.py", "auto", "arena_dec8"]
            parsed = tm.parse_args()
            self.assertEqual(parsed.delivery_mode, "basket")
            self.assertAlmostEqual(parsed.marker_size, 0.10)
            self.assertAlmostEqual(parsed.basket_stop_dist, 0.75)
            self.assertAlmostEqual(parsed.basket_front_stop, 0.22)
            self.assertAlmostEqual(parsed.basket_exclude_radius, 0.45)
        finally:
            sys.argv = old_argv

    def test_tf_math_and_launch_files(self):
        tm.self_check()
        gp.self_check()
        gmb.self_check()


if __name__ == "__main__":
    unittest.main(verbosity=2)
