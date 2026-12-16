#!/usr/bin/env python3
"""Offline regression test suite for Team 2 vision false-positive filtering and auto map->patrol->pick logic."""
import ast
import importlib.util
import math
import pathlib
import sys
import tempfile
import types
import unittest
from unittest import mock

import cv2
import numpy as np

REPO = pathlib.Path(__file__).resolve().parents[1]
MISSION_SCRIPT = REPO / "team2_autonomous_mission" / "scripts" / "team2_mission.py"
PICK_SCRIPT = REPO / "scripts" / "team2_garment_pick.py"
BACKUP_SCRIPT = REPO / "scripts" / "team2_garment_macro_backup.py"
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

        self.assertEqual(len(published), 7)
        self.assertEqual(dict((sid, pos) for sid, pos, _ in published[0]), {1: 500, 2: 375, 3: 435, 4: 575, 5: 500, 10: 700})
        self.assertEqual(dict((sid, pos) for sid, pos, _ in published[1]), {1: 500, 2: 160, 3: 500, 4: 500, 5: 500, 10: 700})
        self.assertEqual(published[2], [(10, 200, 1)])
        self.assertEqual(published[3], [(5, 220, 1)])
        self.assertEqual(published[4], [(5, 780, 1)])
        self.assertEqual(published[5], [(5, 500, 1)])
        self.assertEqual(dict((sid, pos) for sid, pos, _ in published[6]), {1: 500, 2: 700, 3: 15, 4: 215, 5: 500, 10: 200})

    def test_stacked_pile_turn_gate_and_mecanum_align(self):
        floor = np.full((480, 640, 3), (60, 85, 125), np.uint8)
        frozen_lab = gp.compute_floor_lab(floor, gp.wrist_calibration_mask(480, 640))

        # Stacked pile: smaller black sock sitting on top of larger white towel -> picks TOP (dark)
        stacked = floor.copy()
        cv2.rectangle(stacked, (160, 150), (490, 400), (235, 235, 235), -1)
        cv2.rectangle(stacked, (265, 220), (390, 310), (15, 15, 15), -1)
        g_top = gp.find_wrist(stacked, floor_lab=frozen_lab)
        self.assertIsNotNone(g_top)
        self.assertEqual(g_top["color"], "dark")

        # Separate non-touching garments: still picks larger exposed garment (light)
        separate = floor.copy()
        cv2.rectangle(separate, (40, 180), (300, 420), (235, 235, 235), -1)
        cv2.rectangle(separate, (420, 220), (520, 300), (15, 15, 15), -1)
        g_sep = gp.find_wrist(separate, floor_lab=frozen_lab)
        self.assertIsNotNone(g_sep)
        self.assertEqual(g_sep["color"], "light")

        # Turn-tolerant YOLO gate survives 1 missed Orbbec frame without resetting
        tgate = tm.TemporalGarmentGate(orb_hits_req=2, wri_hits_req=2, max_dx=95.0, max_dy=60.0, miss_grace=1)
        hit_orb = {"cx": 300.0, "cy": 360.0, "color": "light"}
        self.assertFalse(tgate.update(hit_orb, None))
        self.assertFalse(tgate.update(None, None))
        self.assertTrue(tgate.update({"cx": 335.0, "cy": 365.0, "color": "light"}, None))
        tgate.reset()
        self.assertFalse(tgate.update(hit_orb, None))
        self.assertFalse(tgate.update(None, None))
        self.assertFalse(tgate.update(None, None))
        self.assertFalse(tgate.update(hit_orb, None))  # 2 consecutive misses reset back to 1/2

        # Mecanum centering & basket orbit alignment signs (REP-103: +y = left)
        self.assertGreater(gp.compute_wrist_approach_mecanum_vy(55.0, 28), 0.0)
        self.assertLess(gp.compute_wrist_approach_mecanum_vy(-55.0, 28), 0.0)
        self.assertEqual(gp.compute_wrist_approach_mecanum_vy(100.0, 28), 0.0)
        self.assertLess(gp.compute_basket_strafe_vy(math.radians(22.0)), 0.0)
        self.assertGreater(gp.compute_basket_strafe_vy(-math.radians(22.0)), 0.0)
        self.assertEqual(gp.compute_basket_strafe_vy(math.radians(5.0)), 0.0)

    def test_wrist_shadow_rejection_and_on_cloth_grasp(self):
        # Case A (Screenshot 1): white towel with narrow dark cast-shadow strip along bottom edge -> picks white towel
        floor = np.full((480, 640, 3), (60, 85, 125), np.uint8)
        frozen_lab = gp.compute_floor_lab(floor, gp.wrist_calibration_mask(480, 640))
        shadow_scene = floor.copy()
        cv2.rectangle(shadow_scene, (260, 140), (540, 300), (235, 235, 235), -1)  # white towel
        cv2.rectangle(shadow_scene, (270, 300), (530, 320), (15, 15, 15), -1)    # 20px cast shadow sliver
        g_a = gp.find_wrist(shadow_scene, floor_lab=frozen_lab)
        self.assertIsNotNone(g_a)
        self.assertEqual(g_a["color"], "light")
        self.assertLess(g_a["cy"], 300.0)

        # Case B (Screenshot 2): L-shaped lavender cloth with richer wood-grain patch in its concave pocket
        wood_floor = np.full((480, 640, 3), (72, 108, 150), np.uint8)  # glare-warm wood baseline
        wood_lab = gp.compute_floor_lab(wood_floor, gp.wrist_calibration_mask(480, 640))
        l_scene = wood_floor.copy()
        # Darker/richer brown wood patch (same warm-brown hue, L~84) inside concave pocket
        cv2.rectangle(l_scene, (220, 240), (350, 380), (18, 66, 122), -1)
        # L-shaped lavender cloth: top horizontal arm + right vertical arm (concavity at 290..350, 230..360)
        cv2.rectangle(l_scene, (290, 140), (580, 230), (210, 175, 195), -1)
        cv2.rectangle(l_scene, (450, 230), (580, 440), (210, 175, 195), -1)
        g_b = gp.find_wrist(l_scene, floor_lab=wood_lab)
        self.assertIsNotNone(g_b)
        px = l_scene[int(round(g_b["cy"])), int(round(g_b["cx"]))]
        # Grasp point must land strictly on lavender cloth (B>180), not on wood floor/pocket
        self.assertGreater(int(px[0]), 180, (g_b, px))

        # Case C: saturated red shirt on wood floor is NOT filtered out by same_wood_hue
        red_scene = wood_floor.copy()
        cv2.rectangle(red_scene, (220, 180), (460, 410), (30, 35, 195), -1)
        g_red = gp.find_wrist(red_scene, floor_lab=wood_lab)
        self.assertIsNotNone(g_red)
        self.assertEqual(g_red["color"], "dark")

        # Case D: glossy wood-floor glare (L~158, smooth gradient into wood) touching a black sock -> picks black sock
        glare_scene = floor.copy().astype(np.float32)
        cv2.ellipse(glare_scene, (360, 225), (90, 40), 0, 0, 360, (148, 152, 162), -1)
        glare_scene = cv2.GaussianBlur(glare_scene, (45, 45), 14.0).astype(np.uint8)
        cv2.ellipse(glare_scene, (330, 300), (140, 48), -8, 0, 360, (15, 15, 15), -1)
        g_sock = gp.find_wrist(glare_scene, floor_lab=frozen_lab)
        self.assertIsNotNone(g_sock)
        self.assertEqual(g_sock["color"], "dark")
        self.assertGreater(g_sock["cy"], 250.0)

    def test_pre_pick_local_floor_exposure_and_color_check(self):
        # 1. Pure illumination-invariant classifier across indoor + outdoor grey/white tile floors
        self.assertEqual(gp.classify_garment_light_dark(135.0, 6.0, 75.0), "light")   # shaded off-white
        self.assertEqual(gp.classify_garment_light_dark(145.0, 26.0, 140.0), "light") # lavender towel
        self.assertEqual(gp.classify_garment_light_dark(95.0, 35.0, 105.0), "light")  # yellow/gold towel in shade
        self.assertEqual(gp.classify_garment_light_dark(12.0, 4.0, 120.0), "dark")    # black sock
        self.assertEqual(gp.classify_garment_light_dark(33.0, 14.0, 105.0), "dark")   # dark navy cap
        self.assertEqual(gp.classify_garment_light_dark(65.0, 45.0, 105.0), "dark")   # dark red shirt

        # 1b. Smooth Orbbec approach: deadband <= 4 deg, gentle forward 4-16 deg, capped turn > 16 deg, flip damping
        self.assertEqual(gp.compute_orbbec_approach_cmd(math.radians(3.0)), (gp.DRIVE_SPEED, 0.0))
        vx_g, wz_g = gp.compute_orbbec_approach_cmd(math.radians(10.0), prev_bearing=math.radians(12.0))
        self.assertEqual(vx_g, gp.DRIVE_SPEED)
        self.assertLessEqual(abs(wz_g), 0.22)
        vx_t, wz_t = gp.compute_orbbec_approach_cmd(math.radians(-23.0))
        self.assertEqual(vx_t, 0.0)
        self.assertLessEqual(abs(wz_t), 0.28)
        _, wz_flip = gp.compute_orbbec_approach_cmd(math.radians(10.0), prev_bearing=math.radians(-10.0))
        self.assertLess(abs(wz_flip), abs(wz_g))

        # 2. Shaded corner: off-white towel mislabeled "dark" before exposure boost -> re-verified as "light" and exp restored
        cur_exp = [90]
        exp_hist = []

        def render_shaded():
            gain = cur_exp[0] / 90.0
            f_val = int(round(max(20.0, min(250.0, 58.0 * (gain ** 0.5)))))
            t_val = int(round(max(20.0, min(252.0, 118.0 * (gain ** 0.5)))))
            img = np.full((480, 640, 3), (f_val, f_val, f_val), dtype=np.uint8)
            cv2.rectangle(img, (210, 180), (430, 360), (t_val, t_val, t_val), -1)
            return img

        gw_shaded = {"cx": 320.0, "cy": 270.0, "box": (210, 180, 220, 180), "color": "dark"}
        with mock.patch.object(gp.time, "sleep", lambda _s: None):
            out_light = gp.verify_garment_color_pre_pick(
                render_shaded(), gw_shaded, current_exp=90,
                get_bgr=render_shaded, set_exposure_fn=lambda v: (exp_hist.append(int(v)), cur_exp.__setitem__(0, int(v))),
            )
        self.assertEqual(out_light, "light")
        self.assertGreater(max(exp_hist), 90)
        self.assertEqual(cur_exp[0], 90)  # original patrol exposure restored

        # 2b. Lavender towel with dark L=12 cast-shadow sliver along bottom edge -> shadow excluded -> verified "light"
        lav_img = np.full((480, 640, 3), (132, 130, 135), dtype=np.uint8)
        cv2.rectangle(lav_img, (200, 170), (440, 310), (195, 165, 185), -1)  # lavender cloth (L > 165)
        cv2.rectangle(lav_img, (200, 310), (440, 350), (12, 12, 12), -1)     # dark underside shadow sliver
        gw_lav = {"cx": 320.0, "cy": 240.0, "box": (200, 170, 240, 180), "color": "dark"}
        out_lav = gp.verify_garment_color_pre_pick(
            lav_img, gw_lav, current_exp=90, get_bgr=lambda: lav_img, set_exposure_fn=lambda _v: None,
        )
        self.assertEqual(out_lav, "light")

        # 3. Normal-lit corner (floor L~138) skips exposure adjustment (set_exposure_fn not called)
        norm_calls = []
        norm_img = np.full((480, 640, 3), (130, 130, 130), dtype=np.uint8)
        cv2.rectangle(norm_img, (210, 180), (430, 360), (20, 20, 20), -1)
        gw_dark = {"cx": 320.0, "cy": 270.0, "box": (210, 180, 220, 180), "color": "dark"}
        out_dark = gp.verify_garment_color_pre_pick(
            norm_img, gw_dark, current_exp=90,
            get_bgr=lambda: norm_img, set_exposure_fn=lambda v: norm_calls.append(v),
        )
        self.assertEqual(out_dark, "dark")
        self.assertEqual(norm_calls, [])

    def test_pullout_home_selection_wrist_gate_and_defaults(self):
        self.assertEqual(tm.choose_pullout_action(0.80, 0.25, 0.25, 0.0, 0.45), ("forward", 0.45))
        self.assertEqual(tm.choose_pullout_action(0.24, 0.90, 0.24, 1.4, 0.45), ("reverse", 0.45))
        self.assertEqual(tm.choose_pullout_action(0.32, 0.34, 0.32, -1.5, 0.45), ("turn_then_forward", -1.5))
        self.assertEqual(tm.choose_pullout_action(0.28, 0.18, 0.18, 0.0, 0.45), ("forward", 0.15))
        self.assertEqual(tm.choose_pullout_action(0.18, 0.19, 0.18, 0.0, 0.45), ("none", 0.0))

        # Sparse Orbbec depth in vast arena must trust LiDAR (>= 0.85m -> forward), only fallback to 0.25m if LiDAR is close
        import threading
        gp_depth_stub = types.SimpleNamespace(ORB_DEPTH="/depth", ros_depth_to_m=lambda m: m)
        zero_depth = np.zeros((480, 640), dtype=np.float32)
        orb_vast = tm._update_orb_front_min(
            {"/depth": zero_depth}, threading.Lock(), gp_depth_stub, {"front_min_m": 1.89}
        )
        self.assertAlmostEqual(orb_vast, 1.89)
        self.assertEqual(tm.choose_pullout_action(min(1.89, orb_vast), 1.50, 1.16, 0.0, 0.45), ("forward", 0.45))
        orb_close = tm._update_orb_front_min(
            {"/depth": zero_depth}, threading.Lock(), gp_depth_stub, {"front_min_m": 0.45}
        )
        self.assertAlmostEqual(orb_close, 0.25)
        self.assertEqual(tm.choose_pullout_action(min(0.45, orb_close), 1.50, 0.25, 0.0, 0.45), ("reverse", 0.45))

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
            self.assertEqual(parsed.wrist_exposure, "auto")

            sys.argv = ["team2_mission.py", "auto", "arena_dec4", "--back-off", "0", "--wrist-exposure", "0"]
            parsed_off = tm.parse_args()
            self.assertAlmostEqual(parsed_off.back_off, 0.0)
            self.assertEqual(parsed_off.wrist_exposure, 0)

            sys.argv = ["team2_mission.py", "auto", "arena_dec4", "--wrist-exposure", "150"]
            parsed_fixed = tm.parse_args()
            self.assertEqual(parsed_fixed.wrist_exposure, 150)

            # Autotune wrist exposure: bright lab fast-path (1 step), dim room, bright sun, missing frame
            def make_synth_cam(ambient_gain):
                cur_e = [90]

                def set_exp(v):
                    cur_e[0] = int(v)

                def get_bgr():
                    val = int(round(max(8.0, min(250.0, 255.0 * ((ambient_gain * (cur_e[0] / 90.0)) ** (1.0 / 2.2))))))
                    return np.full((480, 640, 3), (val, val, val), dtype=np.uint8)

                return cur_e, set_exp, get_bgr

            # Bright lab (~0.135 linear reflectance at exp=90 -> L*~106): settles in 1 step at 90
            hist_lab = []
            _, set_lab, get_lab = make_synth_cam(0.135)
            out_lab = gp.autotune_wrist_exposure(get_lab, set_exposure_fn=lambda v: (hist_lab.append(v), set_lab(v)))
            self.assertEqual(out_lab, 90)
            self.assertEqual(len(hist_lab), 1)

            # Dark classroom (3x dimmer -> ambient_gain=0.045): converges inside L*=[95, 125] within <= 4 steps
            hist_dark = []
            _, set_dark, get_dark = make_synth_cam(0.045)
            out_dark = gp.autotune_wrist_exposure(get_dark, set_exposure_fn=lambda v: (hist_dark.append(v), set_dark(v)))
            self.assertGreater(out_dark, 180)
            self.assertLessEqual(len(hist_dark), 4)
            dark_l = float(gp.compute_floor_lab(get_dark(), gp.wrist_calibration_mask(480, 640))[0])
            self.assertTrue(95.0 <= dark_l <= 125.0, dark_l)

            # Sunlight room (2.5x brighter -> ambient_gain=0.3375): steps down inside L*=[95, 125]
            hist_sun = []
            _, set_sun, get_sun = make_synth_cam(0.3375)
            out_sun = gp.autotune_wrist_exposure(get_sun, set_exposure_fn=lambda v: (hist_sun.append(v), set_sun(v)))
            self.assertLess(out_sun, 60)
            self.assertLessEqual(len(hist_sun), 4)
            sun_l = float(gp.compute_floor_lab(get_sun(), gp.wrist_calibration_mask(480, 640))[0])
            self.assertTrue(95.0 <= sun_l <= 125.0, sun_l)

            # Missing wrist frame fallback returns initial=90 cleanly without stalling
            with mock.patch.object(gp.time, "sleep", lambda _s: None):
                out_none = gp.autotune_wrist_exposure(lambda: None, set_exposure_fn=lambda _v: None)
                self.assertEqual(out_none, 90)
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
        depth[140:220, 120:200] = 0.70    # Matches PnP range (~0.68 m for 80 px of 0.10 m marker)
        # Leave ID 1 depth at 0.0 so solvePnP fallback drives range

        dets = gp.detect_aruco_markers(scene, depth_m=depth, marker_size_m=0.10, target_ids=(0, 1))
        by_id = dict((d["id"], d) for d in dets)
        self.assertEqual(set(by_id.keys()), {0, 1})
        self.assertEqual(by_id[0]["color"], "light")
        self.assertEqual(by_id[1]["color"], "dark")
        self.assertLess(abs(by_id[0]["dist_z"] - 0.69), 0.04)
        self.assertEqual(by_id[0]["range_src"], "depth+pnp")
        self.assertFalse(by_id[0]["depth_mismatch"])
        self.assertIsNone(by_id[1]["depth_z"])
        self.assertIsNotNone(by_id[1]["pnp_z"])
        self.assertEqual(by_id[1]["range_src"], "pnp")
        vis = gp.draw_aruco_markers(scene.copy(), dets)
        self.assertEqual(vis.shape, scene.shape)

        # Live Astra Pro Plus close-docking range (~0.59 m) must still fuse via depth+pnp
        depth_close = np.full((480, 640), 0.59, dtype=np.float32)
        dets_close = gp.detect_aruco_markers(scene, depth_m=depth_close, marker_size_m=0.10, target_ids=(0,))
        self.assertEqual(len(dets_close), 1)
        self.assertIsNotNone(dets_close[0]["depth_z"])
        self.assertAlmostEqual(dets_close[0]["depth_z"], 0.59, places=2)
        self.assertEqual(dets_close[0]["range_src"], "depth+pnp")
        self.assertFalse(dets_close[0]["depth_mismatch"])

        # Depth/PnP mismatch (> max(0.15, 20%)) falls back to solvePnP with depth_mismatch=True
        depth_bad = np.full((480, 640), 2.0, dtype=np.float32)
        dets_bad = gp.detect_aruco_markers(scene, depth_m=depth_bad, marker_size_m=0.10, target_ids=(0,))
        self.assertEqual(len(dets_bad), 1)
        self.assertTrue(dets_bad[0]["depth_mismatch"])
        self.assertIn("dmis", dets_bad[0]["range_src"])
        self.assertLess(dets_bad[0]["dist_z"], 0.85)

        # Zero / uncalibrated camera intrinsics must refuse ArUco pose estimation cleanly
        self.assertEqual(
            gp.detect_aruco_markers(scene, depth_m=depth, camera_k=np.zeros((3, 3), dtype=np.float64)),
            [],
        )

        # Oblique (>20 deg yaw) perspective-warped marker reports large marker_yaw and blocks settle
        sq = np.full((240, 240), 235, dtype=np.uint8)
        draw_mk_gray = cv2.aruco.generateImageMarker(adict, 0, 160) if hasattr(cv2.aruco, "generateImageMarker") else cv2.aruco.drawMarker(adict, 0, 160)
        sq[40:200, 40:200] = draw_mk_gray
        src_pts = np.float32([[40, 40], [200, 40], [200, 200], [40, 200]])
        dst_pts = np.float32([[240, 130], [345, 145], [345, 245], [240, 260]])
        H = cv2.getPerspectiveTransform(src_pts, dst_pts)
        skew = cv2.warpPerspective(sq, H, (640, 480), borderValue=200)
        skew_bgr = cv2.cvtColor(skew, cv2.COLOR_GRAY2BGR)
        dets_skew = gp.detect_aruco_markers(skew_bgr, marker_size_m=0.10, target_ids=(0,))
        self.assertEqual(len(dets_skew), 1)
        self.assertIsNotNone(dets_skew[0]["marker_yaw"])
        self.assertGreater(abs(dets_skew[0]["marker_yaw"]), math.radians(20.0))
        _, _, settled_skew = gp.compute_basket_approach_cmd(
            dets_skew[0]["cx"], 0.75, marker_yaw=dets_skew[0]["marker_yaw"], max_yaw_rad=math.radians(20.0),
        )
        self.assertFalse(settled_skew)

    def test_color_carry_side_and_basket_approach_cmd(self):
        self.assertEqual(gp.resolve_carry_j1(sort_color="light"), gp.J1_LEFT)
        self.assertEqual(gp.resolve_carry_j1(sort_color="dark"), gp.J1_RIGHT)
        self.assertEqual(gp.resolve_carry_j1(sort_color=None), gp.J1_RIGHT)
        self.assertIsNone(gp.resolve_carry_j1(sort_color="light", keep_center=True))

        self.assertEqual(gp.compute_basket_approach_cmd(320.0, 0.75), (0.0, 0.0, True))
        self.assertEqual(
            gp.compute_basket_approach_cmd(320.0, 0.75, marker_yaw=math.radians(25.0)),
            (0.0, 0.0, True),
        )
        _, _, set_oblique = gp.compute_basket_approach_cmd(320.0, 0.75, marker_yaw=math.radians(45.0))
        self.assertFalse(set_oblique)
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

        # Fully blocked arena mask must return None instead of fabricating an unreachable staging pose
        blocked_mask = np.zeros((50, 50), dtype=np.uint8)
        self.assertIsNone(reg_mid.compute_staging_pose(0, blocked_mask, 0.0, 0.0, 0.05, 0.10, 0.50, staging_dist=0.80))

        # Repeated identical timestamp or frame_token must be deduplicated, and old pending expires
        reg_dedup = tm.BasketRegistry(confirm_hits=3, max_jump_m=0.45, pending_timeout_s=2.0)
        for _ in range(5):
            chg_d, _ = reg_dedup.update_from_detections(det0, 0.0, 0.0, 0.0, now_ts=1.0, frame_token="tokA")
            self.assertFalse(chg_d)
        self.assertIsNone(reg_dedup.get(0))
        reg_dedup.update_from_detections(det0, 0.0, 0.0, 0.0, now_ts=5.0, frame_token="tokB")
        chg_exp, _ = reg_dedup.update_from_detections(det0, 0.0, 0.0, 0.0, now_ts=5.5, frame_token="tokC")
        self.assertFalse(chg_exp)
        chg_ok, _ = reg_dedup.update_from_detections(det0, 0.0, 0.0, 0.0, now_ts=6.0, frame_token="tokD")
        self.assertTrue(chg_ok)

        # Basket moved > max_jump_m replaces old pose cleanly after 3 distinct observations
        rev_before = reg.revision(0)
        det0_moved = [{"id": 0, "color": "light", "x_base": 1.00, "y_base": 0.80}]
        for i in range(2):
            chg_m, evs_m = reg.update_from_detections(det0_moved, 0.50, 0.50, 0.0, now_ts=20.0 + i)
            self.assertFalse(chg_m)
        chg_m, evs_m = reg.update_from_detections(det0_moved, 0.50, 0.50, 0.0, now_ts=22.0)
        self.assertTrue(chg_m)
        self.assertIn("moved", evs_m[0])
        self.assertGreater(reg.revision(0), rev_before)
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
            self.assertAlmostEqual(parsed.basket_max_yaw_deg, 35.0)
            self.assertAlmostEqual(parsed.basket_exclude_radius, 0.55)
        finally:
            sys.argv = old_argv

    def test_audit_p1_safety_guards(self):
        import threading

        class FakeClock:
            def __init__(self, start=100.0, on_step=None):
                self.t = float(start)
                self.on_step = on_step

            def monotonic(self):
                return self.t

            def sleep(self, dt):
                self.t += max(float(dt), 0.01)
                if self.on_step is not None:
                    self.on_step(self.t)

        class FakeStamp:
            def __init__(self, sec=0.0):
                self.sec = float(sec)
                self.nsecs = int((float(sec) % 1.0) * 1e9)

            def to_sec(self):
                return self.sec

        class FakeMsg:
            def __init__(self, stamp=100.0):
                self.header = types.SimpleNamespace(stamp=FakeStamp(stamp), frame_id="map")
                self.pose = types.SimpleNamespace(
                    position=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                    orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                )
                self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)

        class FakeMoveBaseGoal:
            def __init__(self):
                self.target_pose = FakeMsg()

        class FakeGoalStatus:
            SUCCEEDED = 3
            ABORTED = 4

        class FakeClient:
            def __init__(self, next_state=FakeGoalStatus.SUCCEEDED, on_wait=None):
                self.next_state = next_state
                self.on_wait = on_wait
                self.goals = []
                self.cancelled = 0
                self.wait_idx = 0

            def send_goal(self, goal):
                self.goals.append(goal)
                self.wait_idx = 0

            def wait_for_result(self, _dur=None):
                self.wait_idx += 1
                if self.on_wait is not None:
                    return self.on_wait(self, self.wait_idx)
                return True

            def cancel_goal(self):
                self.cancelled += 1

            def cancel_all_goals(self):
                self.cancelled += 1

            def get_state(self):
                return self.next_state

        def run_delivery(
            *,
            robot_xy=(0.4, 0.0),
            basket_xy=(1.2, 0.0),
            front_min=1.0,
            back_min=1.0,
            all_min=1.0,
            nav_state=FakeGoalStatus.SUCCEEDED,
            on_wait=None,
            fresh_rgb=True,
            auto_refresh_rgb=True,
            marker_dist=0.75,
            marker_cx=320.0,
            marker_yaw=0.0,
            has_marker=True,
            drop_ok=True,
            confirm_hits=1,
            on_tick_step=None,
            plan_srv=None,
            points=None,
            yaws=None,
        ):
            scan_time = [100.0]
            seq = [0]
            cmds = []
            drops = []
            latest_lock = threading.Lock()
            tf_lock = threading.Lock()
            tf_edges = {
                ("map", "base_footprint"): (
                    float(robot_xy[0]), float(robot_xy[1]), 0.0, 0.0, 0.0, 0.0, 1.0,
                ),
            }
            rgb_msg = FakeMsg(stamp=100.0 if fresh_rgb else 0.0)
            latest = {gp.ORB_RGB: rgb_msg}
            latest_ts = {
                gp.ORB_RGB: 100.0 if fresh_rgb else 0.0,
                gp.ORB_DEPTH: 100.0 if fresh_rgb else 0.0,
            }
            state = {
                "front_min_m": front_min,
                "back_min_m": back_min,
                "all_min_m": all_min,
            }

            def step_cb(now_t):
                scan_time[0] = now_t
                if auto_refresh_rgb:
                    seq[0] += 1
                    latest[gp.ORB_RGB] = FakeMsg(stamp=now_t + seq[0] * 1e-4)
                    latest_ts[gp.ORB_RGB] = now_t
                    latest_ts[gp.ORB_DEPTH] = now_t
                if on_tick_step is not None:
                    on_tick_step(now_t, latest, latest_ts, tf_edges, scan_time)

            clock = FakeClock(start=100.0, on_step=step_cb)
            rospy_stub = types.SimpleNamespace(
                is_shutdown=lambda: False,
                Duration=lambda x: float(x),
                Time=types.SimpleNamespace(now=lambda: FakeStamp(clock.t)),
            )
            cmd_pub = types.SimpleNamespace(publish=lambda tw: cmds.append((tw.linear.x, tw.angular.z)))
            reg = tm.BasketRegistry(confirm_hits=confirm_hits, max_jump_m=0.45)
            reg.update_from_detections(
                [{"id": 0, "color": "light", "x_base": basket_xy[0] - robot_xy[0], "y_base": basket_xy[1] - robot_xy[1]}],
                robot_xy[0], robot_xy[1], 0.0, now_ts=99.0, frame_token="init",
            )
            mask = np.ones((80, 80), dtype=np.uint8)
            nav_ctx = {"arena_mask": mask, "x0": -1.0, "y0": -1.0, "res": 0.05, "home_x": 0.0, "home_y": 0.0}
            args_stub = types.SimpleNamespace(
                grip=gmb.GRIPPER_MIN,
                marker_size=0.10,
                basket_stop_dist=0.75,
                basket_front_stop=0.22,
                basket_max_yaw_deg=35.0,
                basket_exclude_radius=0.55,
                timeout=10.0,
                no_drive_pick=False,
                drop_preset="basket",
            )

            def fake_detect(_bgr, *_a, **_kw):
                if not has_marker:
                    return []
                bx, by = basket_xy
                rx, ry, _ = tf_edges[("map", "base_footprint")][:3]
                return [{
                    "id": 0,
                    "color": "light",
                    "cx": float(marker_cx),
                    "cy": 240.0,
                    "dist_z": float(marker_dist),
                    "marker_yaw": float(marker_yaw),
                    "x_base": float(bx - rx),
                    "y_base": float(by - ry),
                    "range_src": "depth+pnp",
                }]

            def fake_drop(*_a, **_kw):
                drops.append(True)
                return bool(drop_ok)

            gp_stub = types.SimpleNamespace(
                BASKET_ID_MAP=gp.BASKET_ID_MAP,
                GRIPPER_MIN=gp.GRIPPER_MIN,
                GRIPPER_MAX=gp.GRIPPER_MAX,
                BASKET_SETTLE_HITS=gp.BASKET_SETTLE_HITS,
                DROP_POSES=gp.DROP_POSES,
                ORB_RGB=gp.ORB_RGB,
                ORB_DEPTH=gp.ORB_DEPTH,
                WRIST=gp.WRIST,
                clamp=gp.clamp,
                ros_image_to_bgr=lambda _m: np.zeros((480, 640, 3), dtype=np.uint8),
                ros_depth_to_m=lambda _m: None,
                detect_aruco_markers=fake_detect,
                draw=gp.draw,
                draw_aruco_markers=gp.draw_aruco_markers,
                compute_basket_approach_cmd=gp.compute_basket_approach_cmd,
                compute_basket_strafe_vy=gp.compute_basket_strafe_vy,
                execute_drop_sequence=fake_drop,
                send_arm_pose=lambda *_a, **_kw: None,
            )
            client = FakeClient(next_state=nav_state, on_wait=on_wait)

            clock_elapsed = [0.0]
            with mock.patch.object(tm.time, "monotonic", clock.monotonic), mock.patch.object(tm.time, "sleep", clock.sleep):
                t0 = clock.t
                ok = tm._deliver_to_basket(
                    args_stub, gp_stub, gmb, rospy_stub, cv2, client, plan_srv,
                    FakeMoveBaseGoal, FakeGoalStatus, FakeMsg, FakeMsg, FakeMsg,
                    "light", (points or []), (yaws or []), nav_ctx, None, cmd_pub, None, latest, latest_lock,
                    state, scan_time, tf_edges, tf_lock, {"K": None, "D": None},
                    reg, None, latest_ts=latest_ts,
                )
                clock_elapsed[0] = clock.t - t0
            return ok, drops, cmds, client, reg, clock_elapsed[0]

        # 0. Restore calibrated compact (ID4=290) and observe wrist (ID4=215) defaults
        self.assertEqual(gp.CARRY_POSES["compact"][4], 290)
        self.assertEqual(gmb.POSE_OBSERVE_WRIST[4], 215)
        self.assertEqual(gmb.POSE_UP_CAM_JOINTS[4], 290)

        # 1. Frozen 100s camera frames cannot authorize docking or release
        ok1, drops1, _, _, _, _ = run_delivery(fresh_rgb=False, auto_refresh_rgb=False)
        self.assertFalse(ok1)
        self.assertEqual(len(drops1), 0)

        # 2. Frozen camera frame beginning mid-dock aborts instead of keeping stale settled state
        ok2, drops2, _, _, _, _ = run_delivery(fresh_rgb=True, auto_refresh_rgb=False, marker_dist=0.75)
        self.assertFalse(ok2)
        self.assertEqual(len(drops2), 0)

        # 3. Front LiDAR obstacle cannot trigger an early short drop
        ok3, drops3, cmds3, _, _, _ = run_delivery(front_min=0.10, marker_dist=0.86)
        self.assertFalse(ok3)
        self.assertEqual(len(drops3), 0)
        self.assertEqual([vx for vx, _ in cmds3 if vx > 0.0], [])

        # 4. Failed staging nav far from basket cannot drive forward visually
        ok4, drops4, cmds4, _, _, _ = run_delivery(robot_xy=(0.0, 0.0), basket_xy=(2.0, 0.0), nav_state=FakeGoalStatus.ABORTED)
        self.assertFalse(ok4)
        self.assertEqual(len(drops4), 0)
        self.assertEqual([vx for vx, _ in cmds4 if vx > 0.0], [])

        # 5. Blocked reverse & blocked peek guards block unsafe wheel motion
        ok5a, drops5a, cmds5a, _, _, _ = run_delivery(back_min=0.10, marker_dist=0.55)
        self.assertFalse(ok5a)
        self.assertEqual(len(drops5a), 0)
        self.assertEqual([vx for vx, _ in cmds5a if vx < 0.0], [])

        ok5b, drops5b, cmds5b, _, _, _ = run_delivery(has_marker=False, all_min=0.10)
        self.assertFalse(ok5b)
        self.assertEqual(len(drops5b), 0)
        self.assertEqual([wz for _, wz in cmds5b if abs(wz) > 0.0], [])

        # 6. Failed gripper release propagates False and skips blind reverse
        ok6, drops6, cmds6, _, _, _ = run_delivery(drop_ok=False, marker_dist=0.75)
        self.assertFalse(ok6)
        self.assertEqual(len(drops6), 1)
        self.assertEqual([vx for vx, _ in cmds6 if vx < 0.0], [])

        # 6b. Excessive marker yaw at stop pose aborts cleanly (< 15s) instead of 45s deadlock
        ok6b, drops6b, _, _, _, elapsed6b = run_delivery(
            marker_dist=0.75, marker_cx=320.0, marker_yaw=math.radians(45.0),
        )
        self.assertFalse(ok6b)
        self.assertEqual(len(drops6b), 0)
        self.assertLess(elapsed6b, 15.0)

        # 6c. /move_base/make_plan ServiceException/busy-state skips waypoint cleanly without crashing
        def failing_plan(*_a, **_kw):
            raise RuntimeError("move_base must be in an inactive state to make a plan for an external user")

        ok6c, drops6c, _, _, _, _ = run_delivery(
            has_marker=False, plan_srv=failing_plan, points=[(10, 10)], yaws=[0.0],
        )
        self.assertFalse(ok6c)
        self.assertEqual(len(drops6c), 0)

        # 7. Moved basket mid-transit cancels stale goal via stop_if and replans to updated pose
        moved = [False]

        def on_wait_moved(client_obj, wait_idx):
            g = client_obj.goals[-1].target_pose.pose.position
            if not moved[0] and abs(g.y - 0.0) < 0.1 and wait_idx == 1:
                moved[0] = True
                return False
            return True

        def tick_moved(_t, _latest, _lts, tf_edges, _st):
            if moved[0]:
                # Simulate basket physically moved to (2.0, 0.8) while moving robot onto second staging (1.2, 0.8)
                pass

        # Use basket_xy update via detect + on_wait callback on FakeClient
        step_state = {"basket": [2.0, 0.0], "nav_round": 0}

        def custom_wait(client_obj, wait_idx):
            g = client_obj.goals[-1].target_pose.pose.position
            if step_state["nav_round"] == 0 and wait_idx == 1:
                step_state["nav_round"] = 1
                step_state["basket"] = [2.0, 0.8]
                return False
            if g.y > 0.5:
                return True
            return True

        def run_moved_case():
            scan_time = [100.0]
            seq = [0]
            drops = []
            cmds = []
            latest_lock = threading.Lock()
            tf_lock = threading.Lock()
            tf_edges = {("map", "base_footprint"): (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)}
            latest = {gp.ORB_RGB: FakeMsg(stamp=100.0)}
            latest_ts = {gp.ORB_RGB: 100.0, gp.ORB_DEPTH: 100.0}
            state = {"front_min_m": 1.0, "back_min_m": 1.0, "all_min_m": 1.0}

            def step_cb(now_t):
                scan_time[0] = now_t
                seq[0] += 1
                latest[gp.ORB_RGB] = FakeMsg(stamp=now_t + seq[0] * 1e-4)
                latest_ts[gp.ORB_RGB] = now_t
                latest_ts[gp.ORB_DEPTH] = now_t

            clock = FakeClock(start=100.0, on_step=step_cb)
            rospy_stub = types.SimpleNamespace(
                is_shutdown=lambda: False,
                Duration=lambda x: (clock.sleep(0.02), float(x))[1],
                Time=types.SimpleNamespace(now=lambda: FakeStamp(clock.t)),
            )
            reg = tm.BasketRegistry(confirm_hits=1, max_jump_m=0.45)
            reg.update_from_detections(
                [{"id": 0, "color": "light", "x_base": 2.0, "y_base": 0.0}],
                0.0, 0.0, 0.0, now_ts=99.0, frame_token="init",
            )
            mask = np.ones((80, 80), dtype=np.uint8)
            nav_ctx = {"arena_mask": mask, "x0": -1.0, "y0": -1.0, "res": 0.05, "home_x": 0.0, "home_y": 0.0}
            args_stub = types.SimpleNamespace(
                grip=gmb.GRIPPER_MIN, marker_size=0.10, basket_stop_dist=0.75, basket_front_stop=0.22,
                basket_max_yaw_deg=35.0, basket_exclude_radius=0.55, timeout=10.0, no_drive_pick=False, drop_preset="basket",
            )

            def detect_moved(_bgr, *_a, **_kw):
                seq[0] += 1
                bx, by = step_state["basket"]
                rx, ry, _ = tf_edges[("map", "base_footprint")][:3]
                return [{
                    "id": 0, "color": "light", "cx": 320.0, "cy": 240.0,
                    "dist_z": 0.75, "marker_yaw": 0.0,
                    "x_base": bx - rx, "y_base": by - ry, "range_src": "depth+pnp",
                }]

            class RetargetClient(FakeClient):
                def wait_for_result(self, dur=None):
                    self.wait_idx += 1
                    g = self.goals[-1].target_pose.pose.position
                    if step_state["nav_round"] == 0 and self.wait_idx == 1:
                        step_state["nav_round"] = 1
                        step_state["basket"] = [2.0, 0.8]
                        return False
                    if step_state["nav_round"] >= 1 and g.y > 0.5:
                        tf_edges[("map", "base_footprint")] = (g.x, g.y, 0.0, 0.0, 0.0, 0.0, 1.0)
                        return True
                    return True

            client = RetargetClient(next_state=FakeGoalStatus.SUCCEEDED)
            gp_stub = types.SimpleNamespace(
                BASKET_ID_MAP=gp.BASKET_ID_MAP, GRIPPER_MIN=gp.GRIPPER_MIN, GRIPPER_MAX=gp.GRIPPER_MAX,
                BASKET_SETTLE_HITS=gp.BASKET_SETTLE_HITS, DROP_POSES=gp.DROP_POSES,
                ORB_RGB=gp.ORB_RGB, ORB_DEPTH=gp.ORB_DEPTH, WRIST=gp.WRIST,
                clamp=gp.clamp, ros_image_to_bgr=lambda _m: np.zeros((480, 640, 3), dtype=np.uint8),
                ros_depth_to_m=lambda _m: None, detect_aruco_markers=detect_moved,
                draw=gp.draw, draw_aruco_markers=gp.draw_aruco_markers,
                compute_basket_approach_cmd=gp.compute_basket_approach_cmd,
                execute_drop_sequence=lambda *_a, **_kw: (drops.append(True), True)[1],
                send_arm_pose=lambda *_a, **_kw: None,
            )
            cmd_pub = types.SimpleNamespace(publish=lambda tw: cmds.append((tw.linear.x, tw.angular.z)))
            with mock.patch.object(tm.time, "monotonic", clock.monotonic), mock.patch.object(tm.time, "sleep", clock.sleep):
                ok_mv = tm._deliver_to_basket(
                    args_stub, gp_stub, gmb, rospy_stub, cv2, client, None,
                    FakeMoveBaseGoal, FakeGoalStatus, FakeMsg, FakeMsg, FakeMsg,
                    "light", [], [], nav_ctx, None, cmd_pub, None, latest, latest_lock,
                    state, scan_time, tf_edges, tf_lock, {"K": None, "D": None},
                    reg, None, latest_ts=latest_ts,
                )
            return ok_mv, drops, client, reg

        ok7, drops7, client7, reg7 = run_moved_case()
        self.assertTrue(ok7)
        self.assertEqual(len(drops7), 1)
        self.assertGreaterEqual(len(client7.goals), 2)
        self.assertGreaterEqual(client7.cancelled, 1)
        self.assertAlmostEqual(reg7.get(0)["y"], 0.8, places=2)

    def test_wrist_fine_pulse_and_peek_steps(self):
        # Settled inside stop box -> no pulse
        self.assertEqual(gp.compute_wrist_fine_pulse(10.0, -10.0, 28, 22), (False, 0.0, 0.0))
        # Coarse zone outside fine box -> continuous approach (no pulse)
        self.assertEqual(gp.compute_wrist_fine_pulse(120.0, 0.0, 28, 22), (False, 0.0, 0.0))
        # Fine zone -> monotonic pulse_s, scaled down by flip_scale damping
        u_small, p_small, s_small = gp.compute_wrist_fine_pulse(32.0, 0.0, 28, 22, flip_scale=1.0)
        u_large, p_large, s_large = gp.compute_wrist_fine_pulse(70.0, 0.0, 28, 22, flip_scale=1.0)
        u_damp, p_damp, _ = gp.compute_wrist_fine_pulse(70.0, 0.0, 28, 22, flip_scale=0.6)
        self.assertTrue(u_small and u_large and u_damp)
        self.assertGreater(s_small, 0.0)
        self.assertEqual(s_small, s_large)
        self.assertGreater(p_large, p_small)
        self.assertLess(p_damp, p_large)

        # Peek yaw steps cover >= 360 deg and aim toward rel_yaw first when > 15 deg
        no_hint = tm.build_peek_yaw_steps(rel_yaw=None, step_deg=32.0)
        self.assertGreaterEqual(sum(abs(x) for x in no_hint), 2.0 * math.pi - 1e-6)
        hinted = tm.build_peek_yaw_steps(rel_yaw=1.4, step_deg=32.0)
        self.assertAlmostEqual(hinted[0], 1.4, places=6)
        self.assertGreaterEqual(sum(abs(x) for x in hinted[1:]), 2.0 * math.pi - 1e-6)

        # Lost-garment recovery: pause -> forward creep w/ bearing steer -> peek1 -> opposite peek2 -> timeout
        self.assertEqual(tm.compute_search_lost_cmd(0.2, 0.25), (0.0, 0.0, False, "lost pause"))
        vx_c, wz_c, g_c, _ = tm.compute_search_lost_cmd(1.2, 0.25, front_clear=True, all_clear=True)
        self.assertGreater(vx_c, 0.0)
        self.assertGreater(wz_c, 0.0)
        self.assertFalse(g_c)
        self.assertEqual(tm.compute_search_lost_cmd(1.2, 0.25, front_clear=False)[0], 0.0)
        _, wz_p1, _, _ = tm.compute_search_lost_cmd(3.0, -0.25, front_clear=True, all_clear=True)
        _, wz_p2, _, _ = tm.compute_search_lost_cmd(5.0, -0.25, front_clear=True, all_clear=True)
        self.assertLess(wz_p1, 0.0)
        self.assertGreater(wz_p2, 0.0)
        self.assertEqual(tm.compute_search_lost_cmd(3.0, -0.25, all_clear=False)[1], 0.0)
        self.assertTrue(tm.compute_search_lost_cmd(7.6, 0.0)[2])

    def test_tf_math_and_launch_files(self):
        tm.self_check()
        gp.self_check()
        gmb.self_check()


if __name__ == "__main__":
    unittest.main(verbosity=2)
