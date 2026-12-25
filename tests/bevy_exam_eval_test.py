#!/usr/bin/env python3
"""Unit tests for Bevy ROS FLU geometry, projection, ballistics, and scorer."""
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

EVAL_DIR = Path(__file__).resolve().parents[1] / "eval"
sys.path.insert(0, str(EVAL_DIR))

from ballistics import DRAG_K, judge_shot, solve_ideal_elevation  # noqa: E402
from geometry import (  # noqa: E402
    TruthMeta,
    TruthSample,
    TruthTrace,
    armor_plates_world,
    barrel_direction_world,
    bevy_vec_to_flu,
    m_mul,
    project_world_to_native,
    rot_y,
    rot_z,
    yaw_pitch_from_dir,
)
from score_run import (  # noqa: E402
    compute_rm2027_spread_sigma_m,
    normalize_armor_color,
    normalize_armor_number,
    score_l0_bevy_authoritative,
    score_l0_l3,
    score_l1,
    score_l2,
    score_l4,
)
from run_exam import (  # noqa: E402
    build_exam_summary,
    render_exam_summary_md,
)


def make_meta():
    hw, hh = 0.0675, 0.0625
    core_hw, core_hh = 0.0675, 0.028
    tilt = math.radians(15.0)
    r_tilt = rot_y(tilt)

    def m_vec(m, v):
        return (
            m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
            m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
            m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
        )

    def v_add(a, b):
        return (a[0] + b[0], a[1] + b[1], a[2] + b[2])

    plates = []
    for name, trans, yaw in (
        ("front", (-0.21, 0.0, 0.0), 0.0),
        ("right", (0.0, -0.21, 0.0), 0.5 * math.pi),
        ("back", (0.21, 0.0, 0.0), math.pi),
        ("left", (0.0, 0.21, 0.0), -0.5 * math.pi),
    ):
        r = m_mul(rot_z(yaw), r_tilt)
        # Facing outside normal (-X) from viewer: right = -Y, up = +Z.
        corners = [
            v_add(trans, m_vec(r, (0.0, hw, hh))),
            v_add(trans, m_vec(r, (0.0, hw, -hh))),
            v_add(trans, m_vec(r, (0.0, -hw, -hh))),
            v_add(trans, m_vec(r, (0.0, -hw, hh))),
        ]
        plates.append(
            {
                "name": name,
                "center": list(trans),
                "normal": list(m_vec(r, (-1.0, 0.0, 0.0))),
                "u_axis": list(m_vec(r, (0.0, -1.0, 0.0))),
                "v_axis": list(m_vec(r, (0.0, 0.0, 1.0))),
                "corners": [list(c) for c in corners],
            }
        )

    return TruthMeta(
        {
            "coordinate_frame": "ros_flu_forward_left_up",
            "camera": {
                "width": 1440,
                "height": 1080,
                "fx": 2328.32,
                "fy": 2328.32,
                "cx": 720.0,
                "cy": 540.0,
            },
            "target_color": 1,
            "target_number": 2,
            "strike_half_width_m": hw,
            "strike_half_height_m": hh,
            "core_half_width_m": core_hw,
            "core_half_height_m": core_hh,
            "min_impact_normal_speed_mps": 12.0,
            "min_detection_interval_s": 0.050,
            "plates_local": plates,
        }
    )


class BevyExamEvalTest(unittest.TestCase):
    def test_bevy_vec_to_flu_basis(self):
        # Bevy (X right, Y up, -Z forward) -> ROS FLU (X forward, Y left, Z up)
        self.assertEqual(bevy_vec_to_flu((1.0, 0.0, 0.0)), (0.0, -1.0, 0.0))
        self.assertEqual(bevy_vec_to_flu((0.0, 1.0, 0.0)), (0.0, 0.0, 1.0))
        self.assertEqual(bevy_vec_to_flu((0.0, 0.0, -1.0)), (1.0, 0.0, 0.0))

    def test_projection_and_yaw_pitch_signs(self):
        meta = make_meta()
        cam_pos = (0.0, 0.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        uv_c = project_world_to_native((4.0, 0.0, 0.5), cam_pos, id_rot, meta.camera)
        uv_l = project_world_to_native((4.0, 0.2, 0.5), cam_pos, id_rot, meta.camera)
        uv_r = project_world_to_native((4.0, -0.2, 0.5), cam_pos, id_rot, meta.camera)
        uv_u = project_world_to_native((4.0, 0.0, 0.7), cam_pos, id_rot, meta.camera)
        self.assertAlmostEqual(uv_c[0], 720.0, places=6)
        self.assertAlmostEqual(uv_c[1], 540.0, places=6)
        self.assertLess(uv_l[0], uv_c[0])
        self.assertGreater(uv_r[0], uv_c[0])
        self.assertLess(uv_u[1], uv_c[1])

        yaw_l = 0.25
        sample = TruthSample(0, cam_pos, rot_z(yaw_l), (3.0, 0.0, 0.5), id_rot, (0.0, 0.0, 0.0), 0.0)
        d = barrel_direction_world(sample)
        y, e = yaw_pitch_from_dir(d)
        self.assertAlmostEqual(y, yaw_l, places=6)
        self.assertAlmostEqual(e, 0.0, places=6)

        elev_u = 0.15
        sample_p = TruthSample(0, cam_pos, rot_y(-elev_u), (3.0, 0.0, 0.5), id_rot, (0.0, 0.0, 0.0), 0.0)
        d2 = barrel_direction_world(sample_p)
        y2, e2 = yaw_pitch_from_dir(d2)
        self.assertAlmostEqual(y2, 0.0, places=6)
        self.assertAlmostEqual(e2, elev_u, places=6)

    def test_rk4_hits_static_and_spinning_plates(self):
        meta = make_meta()
        cam_pos = (0.0, 0.0, 0.5)
        veh_pos = (3.5, 0.0, 0.5)
        ideal_elev, ideal_tof = solve_ideal_elevation(22.0, 3.5 - 0.21, 0.0, drag_k=DRAG_K)
        cam_rot = rot_y(-ideal_elev)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        trace_static = TruthTrace(
            [
                TruthSample(0, cam_pos, cam_rot, veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
                TruthSample(1_000_000, cam_pos, cam_rot, veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
            ]
        )
        res = judge_shot(trace_static, meta, 0, 22.0, drag_k=DRAG_K)
        self.assertTrue(res["hit"])
        self.assertTrue(res["core_hit"])
        self.assertEqual(res["plate"], "front")
        self.assertLess(abs(res["muzzle_yaw_err_deg"]), 0.05)
        self.assertLess(abs(res["muzzle_pitch_err_deg"]), 0.1)

        # Spinning (+omega_z and -omega_z)
        for omega in (4.0, -4.0):
            samples = []
            for i in range(0, 1001, 5):
                t = i * 1e-3
                yaw_spin = omega * (t - ideal_tof)
                samples.append(TruthSample(i * 1000, cam_pos, cam_rot, veh_pos, rot_z(yaw_spin), (0.0, 0.0, 0.0), omega))
            trace_spin = TruthTrace(samples)
            res_s = judge_shot(trace_spin, meta, 0, 22.0, drag_k=DRAG_K)
            self.assertTrue(res_s["hit"], f"expected hit for omega={omega}, got {res_s}")

    def test_scorers_l0_l4(self):
        meta = make_meta()
        cam_pos = (0.0, 0.0, 0.5)
        veh_pos = (3.0, 0.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        ideal_elev, _ = solve_ideal_elevation(22.0, 3.0 - 0.21, 0.0, drag_k=DRAG_K)
        sample = TruthSample(0, cam_pos, rot_y(-ideal_elev), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0)
        trace = TruthTrace([sample, TruthSample(1_000_000, cam_pos, rot_y(-ideal_elev), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0)])

        front = next(p for p in armor_plates_world(sample, meta) if p["name"] == "front")
        pts2d = [list(project_world_to_native(c, sample.cam_pos, sample.cam_rot, meta.camera)) for c in front["corners"]]
        l1 = score_l1(trace, meta, [{"sim_us": 0, "armors": [{"c": 1, "n": 2, "pts": pts2d}]}])
        self.assertAlmostEqual(l1["recall"], 1.0)
        self.assertAlmostEqual(l1["precision"], 1.0)
        self.assertAlmostEqual(l1["number_accuracy"], 1.0)
        self.assertAlmostEqual(l1["corner_rmse_px"], 0.0, places=6)

        # Legacy QDU state log is still expressed in RFU (x right, y forward, z up).
        l2 = score_l2(
            trace,
            meta,
            [{
                "sim_us": 0, "trk": True, "n": 4,
                "pos": [0.0, 3.0, 0.0], "vel": [0.0, 0.0, 0.0],
                "yaw": 0.0, "vyaw": 0.0, "r1": 0.21, "r2": 0.21, "dz": 0.0,
                "axis": [0.0, 0.0, 1.0],
            }],
        )
        self.assertEqual(l2["eval_mode"], "legacy_state")
        self.assertAlmostEqual(l2["track_continuity"], 1.0)
        self.assertLess(l2["horizons"]["0ms"]["rmse_m"], 1e-4)

        l0, l3, _ = score_l0_l3(trace, meta, [{"id": 1, "fire_us": 0, "v": 22.0}], 1.0)
        self.assertEqual(l0["hits"], 1)
        self.assertEqual(l0["core_hits"], 1)
        self.assertEqual(l0["shots"], 1)
        self.assertLess(abs(l3["muzzle_pitch_err_mean_deg"]), 0.1)

        l4 = score_l4({"d": [{"lat_us": 5000}], "k": [{"lat_us": 6000}], "cmd": [{"lat_us": 7000, "finite": True}]}, {"nonfinite_cmds": 0, "errors": 0})
        self.assertTrue(l4["safety_pass"])

    def test_rm2027_panel_vs_core_and_panel_coords(self):
        meta = make_meta()
        cam_pos = (0.0, 0.0, 0.5)
        veh_pos = (3.0, 0.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        horiz = 3.0 - 0.21
        # Target v = +0.045 m on 15-deg tilted plate -> dz = 0.045 * cos(15), dx = +0.045 * sin(15).
        target_z = 0.045 * math.cos(math.radians(15.0))
        target_x = horiz + 0.045 * math.sin(math.radians(15.0))
        ideal_elev, _ = solve_ideal_elevation(22.0, target_x, target_z, drag_k=DRAG_K)
        cam_rot = rot_y(-ideal_elev)
        trace = TruthTrace(
            [
                TruthSample(0, cam_pos, cam_rot, veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
                TruthSample(1_000_000, cam_pos, cam_rot, veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
            ]
        )
        res = judge_shot(trace, meta, 0, 22.0, drag_k=DRAG_K)
        self.assertTrue(res["hit"])
        self.assertFalse(res["core_hit"])
        self.assertAlmostEqual(res["panel_x_m"], 0.0675, delta=0.005)
        self.assertAlmostEqual(res["panel_y_m"], 0.0625 + 0.045, delta=0.005)

    def test_rm2027_low_normal_velocity_rejected(self):
        meta = make_meta()
        cam_pos = (0.0, 0.0, 0.5)
        veh_pos = (3.0, 0.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        # 1) Slow head-on shot (10 m/s < 12 m/s)
        elev_slow, _ = solve_ideal_elevation(10.0, 3.0 - 0.21, 0.0, drag_k=DRAG_K)
        trace_slow = TruthTrace(
            [
                TruthSample(0, cam_pos, rot_y(-elev_slow), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
                TruthSample(1_000_000, cam_pos, rot_y(-elev_slow), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
            ]
        )
        res_slow = judge_shot(trace_slow, meta, 0, 10.0, drag_k=DRAG_K)
        self.assertFalse(res_slow["hit"])
        self.assertEqual(res_slow["reject_reason"], "low_vn")
        self.assertLessEqual(res_slow["impact_normal_speed_mps"], 12.0)

        # 2) Fast 22 m/s shot striking a front plate yawed 65 deg (v_n < 12 m/s)
        yaw_rot = rot_z(math.radians(65.0))
        front_c = (-0.21 * math.cos(math.radians(65.0)), -0.21 * math.sin(math.radians(65.0)), 0.0)
        tgt_pos = (veh_pos[0] + front_c[0], veh_pos[1] + front_c[1], veh_pos[2])
        horiz = math.hypot(tgt_pos[0], tgt_pos[1])
        elev_ob, _ = solve_ideal_elevation(22.0, horiz, 0.0, drag_k=DRAG_K)
        aim_yaw = math.atan2(tgt_pos[1], tgt_pos[0])
        cam_rot_ob = m_mul(rot_z(aim_yaw), rot_y(-elev_ob))
        trace_ob = TruthTrace(
            [
                TruthSample(0, cam_pos, cam_rot_ob, veh_pos, yaw_rot, (0.0, 0.0, 0.0), 0.0),
                TruthSample(1_000_000, cam_pos, cam_rot_ob, veh_pos, yaw_rot, (0.0, 0.0, 0.0), 0.0),
            ]
        )
        res_ob = judge_shot(trace_ob, meta, 0, 22.0, drag_k=DRAG_K)
        self.assertFalse(res_ob["hit"])
        self.assertEqual(res_ob["reject_reason"], "low_vn")
        self.assertLessEqual(res_ob["impact_normal_speed_mps"], 12.0)

        l0, _, _ = score_l0_l3(trace_slow, meta, [{"id": 1, "fire_us": 0, "v": 10.0}], 1.0)
        self.assertEqual(l0["hits"], 0)
        self.assertEqual(l0["low_vn_rejected"], 1)

    def test_rm2027_cooldown_and_spread_sigma(self):
        meta = make_meta()
        cam_pos = (0.0, 0.0, 0.5)
        veh_pos = (3.0, 0.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        ideal_elev, _ = solve_ideal_elevation(22.0, 3.0 - 0.21, 0.0, drag_k=DRAG_K)
        trace = TruthTrace(
            [
                TruthSample(0, cam_pos, rot_y(-ideal_elev), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
                TruthSample(1_000_000, cam_pos, rot_y(-ideal_elev), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
            ]
        )
        shots = [
            {"id": 1, "fire_us": 0, "v": 22.0},
            {"id": 2, "fire_us": 30_000, "v": 22.0},
            {"id": 3, "fire_us": 90_000, "v": 22.0},
        ]
        l0, _, _ = score_l0_l3(trace, meta, shots, 1.0)
        self.assertEqual(l0["shots"], 3)
        self.assertEqual(l0["hits"], 2)
        self.assertEqual(l0["cooldown_rejected"], 1)

        # Analytical RM 2027 Section 5.2 spread sigma:
        # pts -> median_x = 0.06, median_y = 0.06; distances = [0.00, 0.03, 0.05] -> median = 0.03.
        pts = [(0.06, 0.06), (0.09, 0.06), (0.06, 0.01)]
        self.assertAlmostEqual(compute_rm2027_spread_sigma_m(pts), 0.03, places=9)
        self.assertIsNone(compute_rm2027_spread_sigma_m([]))

    def test_paradigm_a_authoritative_bevy_events(self):
        meta = make_meta()
        cam_pos = (0.0, 0.0, 0.5)
        veh_pos = (3.0, 0.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        ideal_elev, _ = solve_ideal_elevation(22.0, 3.0 - 0.21, 0.0, drag_k=DRAG_K)
        trace = TruthTrace(
            [
                TruthSample(0, cam_pos, rot_y(-ideal_elev), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
                TruthSample(1_000_000, cam_pos, rot_y(-ideal_elev), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
            ]
        )
        muzzle_dir = [math.cos(ideal_elev), 0.0, math.sin(ideal_elev)]
        bevy_events = {
            "launch": [
                {"t": "launch", "shot_id": 1, "fire_us": 0, "v": 22.0, "muzzle_pos": list(cam_pos), "muzzle_dir": muzzle_dir},
                {"t": "launch", "shot_id": 2, "fire_us": 52_000, "v": 22.0, "muzzle_pos": list(cam_pos), "muzzle_dir": muzzle_dir},
                {"t": "launch", "shot_id": 3, "fire_us": 104_000, "v": 22.0, "muzzle_pos": list(cam_pos), "muzzle_dir": muzzle_dir},
                {"t": "launch", "shot_id": 4, "fire_us": 156_000, "v": 22.0, "muzzle_pos": list(cam_pos), "muzzle_dir": muzzle_dir},
                {"t": "launch", "shot_id": 5, "fire_us": 208_000, "v": 22.0, "muzzle_pos": list(cam_pos), "muzzle_dir": muzzle_dir},
            ],
            "impact": [
                {"t": "impact", "shot_id": 1, "plate": "front", "hit": True, "core_hit": True, "outcome": "accepted", "t_hit_us": 130_000, "u_m": 0.0, "v_m": 0.0, "panel_x_m": 0.06, "panel_y_m": 0.06},
                {"t": "impact", "shot_id": 2, "plate": "front", "hit": True, "core_hit": False, "outcome": "accepted", "t_hit_us": 182_000, "u_m": 0.03, "v_m": 0.04, "panel_x_m": 0.09, "panel_y_m": 0.06},
                {"t": "impact", "shot_id": 3, "plate": "front", "hit": True, "core_hit": True, "outcome": "accepted", "t_hit_us": 234_000, "u_m": 0.0, "v_m": -0.05, "panel_x_m": 0.06, "panel_y_m": 0.01},
                {"t": "impact", "shot_id": 4, "plate": "front", "hit": False, "core_hit": False, "outcome": "low_vn", "t_hit_us": 286_000, "u_m": 0.0, "v_m": 0.0, "panel_x_m": 0.06, "panel_y_m": 0.06},
                {"t": "impact", "shot_id": 5, "plate": "front", "hit": False, "core_hit": False, "outcome": "cooldown", "t_hit_us": 310_000, "u_m": 0.0, "v_m": 0.0, "panel_x_m": 0.06, "panel_y_m": 0.06},
            ],
        }
        l0, launches = score_l0_bevy_authoritative(trace, meta, bevy_events, 1.0)
        self.assertEqual(l0["referee"], "bevy_physics_toi")
        self.assertEqual(l0["shots"], 5)
        self.assertEqual(l0["hits"], 3)
        self.assertEqual(l0["core_hits"], 2)
        self.assertEqual(l0["low_vn_rejected"], 1)
        self.assertEqual(l0["cooldown_rejected"], 1)
        self.assertAlmostEqual(l0["ttfh_s"], 0.130, places=6)
        self.assertAlmostEqual(l0["spread_sigma_cm"], 3.0, places=6)
        self.assertEqual(len(launches), 5)

        # Explicit muzzle_pos/muzzle_dir ray in judge_shot hits front plate cleanly.
        res_ray = judge_shot(trace, meta, 0, 22.0, drag_k=DRAG_K, muzzle_pos=cam_pos, muzzle_dir=muzzle_dir)
        self.assertTrue(res_ray["hit"])
        self.assertTrue(res_ray["core_hit"])

    def test_l1_color_number_formats_and_frame_coverage(self):
        self.assertEqual(normalize_armor_color("BLUE"), "blue")
        self.assertEqual(normalize_armor_color(1), "blue")
        self.assertEqual(normalize_armor_color("red"), "red")
        self.assertEqual(normalize_armor_color(0), "red")
        self.assertIsNone(normalize_armor_color(True))
        self.assertEqual(normalize_armor_number(2), "2")
        self.assertEqual(normalize_armor_number("2"), "2")
        self.assertEqual(normalize_armor_number("engineer"), "2")
        self.assertIsNone(normalize_armor_number(False))

        meta = make_meta()
        cam_pos = (0.0, 0.0, 0.5)
        veh_pos = (3.0, 0.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        sample = TruthSample(0, cam_pos, id_rot, veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0)
        trace = TruthTrace([sample, TruthSample(1_000_000, cam_pos, id_rot, veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0)])
        front = next(p for p in armor_plates_world(sample, meta) if p["name"] == "front")
        pts2d = [list(project_world_to_native(c, sample.cam_pos, sample.cam_rot, meta.camera)) for c in front["corners"]]

        det_events = [
            {"sim_us": 0, "armors": [{"c": "blue", "n": "2", "pts": pts2d}]},
            {"sim_us": 0, "armors": [{"c": 1, "n": "engineer", "pts": pts2d}]},  # duplicate sim_us
            {"sim_us": 500_000, "armors": [{"c": "red", "n": 3, "pts": pts2d}]},
        ]
        l1 = score_l1(trace, meta, det_events, expected_frames=4)
        self.assertTrue(l1["available"])
        self.assertEqual(l1["frames"], 3)
        self.assertEqual(l1["unique_frames"], 2)
        self.assertAlmostEqual(l1["frame_coverage"], 0.5, places=6)
        self.assertAlmostEqual(l1["recall"], 1.0, places=6)
        self.assertAlmostEqual(l1["effective_recall"], 0.5, places=6)
        self.assertAlmostEqual(l1["color_accuracy"], 2.0 / 3.0, places=6)
        self.assertAlmostEqual(l1["number_accuracy"], 2.0 / 3.0, places=6)

    def test_l2_direct_pred_rfu_and_flu_and_coverage(self):
        meta = make_meta()
        cam_pos = (0.0, 0.0, 0.5)
        veh_pos = (3.0, 0.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        samples = [
            TruthSample(t_us, cam_pos, id_rot, veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0)
            for t_us in (0, 100_000, 200_000, 300_000, 500_000)
        ]
        trace = TruthTrace(samples)
        # Front plate center relative to camera: FLU = (2.79, 0.0, 0.0); RFU = (0.0, 2.79, 0.0).
        trk_events = [
            {
                "sim_us": 0,
                "trk": True,
                "frame": "cam_rfu",
                "pred": {
                    "0": [0.0, 2.79, 0.0],
                    "100": [[0.0, 2.79, 0.0], [0.0, 3.21, 0.0]],
                    "200": [0.0, 2.79, 0.0],
                },
            },
            {
                "sim_us": 100_000,
                "trk": True,
                # Omit "frame" to verify default is now camera-origin ROS FLU.
                "pred": {
                    "0": [2.79, 0.0, 0.0],
                    "100": [2.79, 0.0, 0.0],
                    "300": [2.79, 0.0, 0.0],
                },
            },
            {"sim_us": 200_000, "trk": False},
        ]
        l2 = score_l2(trace, meta, trk_events, expected_frames=10)
        self.assertTrue(l2["available"])
        self.assertEqual(l2["eval_mode"], "direct_pred")
        self.assertEqual(l2["unique_frames"], 3)
        self.assertEqual(l2["unique_tracking_frames"], 2)
        self.assertAlmostEqual(l2["frame_coverage"], 0.3, places=6)
        self.assertAlmostEqual(l2["track_continuity"], 2.0 / 3.0, places=6)
        self.assertAlmostEqual(l2["effective_continuity"], 0.2, places=6)
        self.assertAlmostEqual(l2["convergence_time_s"], 0.0, places=6)
        self.assertEqual(l2["horizons"]["0ms"]["samples"], 2)
        self.assertLess(l2["horizons"]["0ms"]["rmse_m"], 1e-6)
        self.assertEqual(l2["horizons"]["100ms"]["samples"], 2)
        self.assertLess(l2["horizons"]["100ms"]["rmse_m"], 1e-6)
        self.assertEqual(l2["horizons"]["200ms"]["samples"], 1)
        self.assertEqual(l2["horizons"]["300ms"]["samples"], 1)

    def test_l4_simulator_side_safety_and_latency(self):
        l4_bad = score_l4(
            {"d": [], "k": [], "cmd": []},
            summary={},
            bevy_stats={
                "cmd_count": 42,
                "nonfinite_cmds": 2,
                "cmd_lat_p50_ms": 3.5,
                "cmd_lat_p95_ms": 7.2,
            },
        )
        self.assertFalse(l4_bad["safety_pass"])
        self.assertEqual(l4_bad["sim_nonfinite_cmds"], 2)
        self.assertEqual(l4_bad["student_nonfinite_cmds"], 0)
        self.assertEqual(l4_bad["nonfinite_cmds"], 2)
        self.assertEqual(l4_bad["sim_cmd_count"], 42)
        self.assertAlmostEqual(l4_bad["e2e_lat_p50_ms"], 3.5, places=6)
        self.assertAlmostEqual(l4_bad["e2e_lat_p95_ms"], 7.2, places=6)

        l4_ok = score_l4(
            {"d": [], "k": [], "cmd": []},
            summary=None,
            bevy_stats={"cmd_count": 10, "nonfinite_cmds": 0, "cmd_lat_p50_ms": 2.1, "cmd_lat_p95_ms": 4.8},
        )
        self.assertTrue(l4_ok["safety_pass"])

    def test_score_run_cli_without_student_logs(self):
        meta = make_meta()
        meta_dict = {
            "coordinate_frame": "ros_flu_forward_left_up",
            "scenario_id": "s_test",
            "mode": "static",
            "camera": {
                "width": meta.camera["width"],
                "height": meta.camera["height"],
                "fx": meta.camera["fx"],
                "fy": meta.camera["fy"],
                "cx": meta.camera["cx"],
                "cy": meta.camera["cy"],
            },
            "target_color": meta.target_color,
            "target_number": meta.target_number,
            "strike_half_width_m": meta.strike_half_width_m,
            "strike_half_height_m": meta.strike_half_height_m,
            "core_half_width_m": meta.core_half_width_m,
            "core_half_height_m": meta.core_half_height_m,
            "min_impact_normal_speed_mps": meta.min_impact_normal_speed_mps,
            "min_detection_interval_s": meta.min_detection_interval_s,
            "plates_local": [
                {
                    "name": name,
                    "center": list(center),
                    "normal": list(normal),
                    "u_axis": list(u_axis),
                    "v_axis": list(v_axis),
                    "corners": [list(c) for c in corners],
                }
                for name, center, normal, u_axis, v_axis, corners in meta.plates_local
            ],
        }
        ideal_elev, _ = solve_ideal_elevation(22.0, 3.0 - 0.21, 0.0, drag_k=DRAG_K)
        cam_rot = rot_y(-ideal_elev)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        muzzle_dir = [math.cos(ideal_elev), 0.0, math.sin(ideal_elev)]
        header = (
            "sim_us\tcam_x\tcam_y\tcam_z\t"
            + "\t".join(f"cam_r{i}" for i in range(9))
            + "\tveh_x\tveh_y\tveh_z\t"
            + "\t".join(f"veh_r{i}" for i in range(9))
            + "\tvx\tvy\tvz\tomega_z\n"
        )
        def fmt_row(t_us):
            vals = (
                [t_us, 0.0, 0.0, 0.5]
                + list(cam_rot)
                + [3.0, 0.0, 0.5]
                + list(id_rot)
                + [0.0, 0.0, 0.0, 0.0]
            )
            return "\t".join(str(v) for v in vals) + "\n"

        with tempfile.TemporaryDirectory() as tmp:
            td = Path(tmp)
            truth = td / "truth_trace.tsv"
            meta_p = td / "truth_trace.tsv.meta.json"
            bev = td / "truth_trace.tsv.bevy_events.jsonl"
            stats = td / "truth_trace.tsv.bevy_stats.json"
            scen = td / "s_test.json"
            out = td / "eval_report.json"

            truth.write_text(header + fmt_row(0) + fmt_row(1_000_000), encoding="utf-8")
            meta_p.write_text(json.dumps(meta_dict), encoding="utf-8")
            bev.write_text(
                "\n".join(
                    [
                        json.dumps({"t": "launch", "shot_id": 1, "fire_us": 0, "v": 22.0, "muzzle_pos": [0.0, 0.0, 0.5], "muzzle_dir": muzzle_dir}),
                        json.dumps({"t": "impact", "shot_id": 1, "plate": "front", "hit": True, "core_hit": True, "outcome": "accepted", "t_hit_us": 130_000, "u_m": 0.0, "v_m": 0.0, "panel_x_m": 0.0675, "panel_y_m": 0.0625}),
                    ]
                ) + "\n",
                encoding="utf-8",
            )
            stats.write_text(
                json.dumps(
                    {
                        "launches": 1,
                        "accurate_hits": 1,
                        "low_vn_rejected": 0,
                        "cooldown_rejected": 0,
                        "rendered_frames": 250,
                        "published_frames": 250,
                        "cmd_count": 100,
                        "nonfinite_cmds": 0,
                        "cmd_lat_p50_ms": 2.0,
                        "cmd_lat_p95_ms": 4.5,
                    }
                ),
                encoding="utf-8",
            )
            scen.write_text(json.dumps({"id": "s_test", "mode": "static"}), encoding="utf-8")

            proc = subprocess.run(
                [
                    sys.executable,
                    str(EVAL_DIR / "score_run.py"),
                    "--truth", str(truth),
                    "--scenario", str(scen),
                    "--out", str(out),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, f"stdout={proc.stdout} stderr={proc.stderr}")
            report = json.loads(out.read_text(encoding="utf-8"))
            self.assertEqual(report["L0"]["hits"], 1)
            self.assertEqual(report["L0"]["shots"], 1)
            self.assertFalse(report["L1"]["available"])
            self.assertFalse(report["L2"]["available"])
            self.assertTrue(report["L4"]["safety_pass"])
            self.assertAlmostEqual(report["L4"]["sim_lat_p95_ms"], 4.5, places=6)

    def test_exam_summary_overall_scoring(self):
        cherry_pick = 10 * math.sqrt(1.0)
        high_volume = 80 * math.sqrt(0.8)
        self.assertGreater(high_volume, cherry_pick)

        reports = [
            {
                "scenario_id": "s1_public",
                "sim_duration_s": 6.0,
                "anti_cheat_gt_zero": True,
                "L0": {"shots": 10, "hits": 10, "core_hits": 8, "hit_rate": 1.0, "combat_score": cherry_pick, "spread_sigma_cm": 1.2, "low_vn_rejected": 0, "cooldown_rejected": 0},
                "L1": {"available": False, "frames": 0},
                "L2": {"available": False, "frames": 0},
                "L4": {"sim_lat_p95_ms": 4.2, "e2e_lat_p95_ms": 4.2, "safety_pass": True},
            },
            {
                "scenario_id": "s3_public",
                "sim_duration_s": 6.0,
                "anti_cheat_gt_zero": True,
                "L0": {"shots": 100, "hits": 80, "core_hits": 50, "hit_rate": 0.8, "combat_score": high_volume, "spread_sigma_cm": 2.0, "low_vn_rejected": 1, "cooldown_rejected": 0},
                "L1": {
                    "available": True, "frames": 100, "recall": 0.9, "frame_coverage": 0.8,
                    "precision": 0.95, "number_accuracy": 0.98, "corner_rmse_px": 1.5,
                },
                "L2": {
                    "available": True, "frames": 100, "track_continuity": 0.95, "frame_coverage": 0.8,
                    "horizons": {"0ms": {"rmse_m": 0.03}, "200ms": {"rmse_m": 0.08}},
                },
                "L4": {"sim_lat_p95_ms": 5.0, "e2e_lat_p95_ms": 6.5, "safety_pass": True},
            },
        ]
        overall = build_exam_summary(reports)
        self.assertEqual(overall["scenario_count"], 2)
        self.assertEqual(overall["total_shots"], 110)
        self.assertEqual(overall["total_hits"], 90)
        self.assertEqual(overall["total_core_hits"], 58)
        self.assertAlmostEqual(overall["total_combat_score"], cherry_pick + high_volume, places=6)
        self.assertAlmostEqual(overall["mean_combat_score"], 0.5 * (cherry_pick + high_volume), places=6)
        self.assertTrue(overall["all_anti_cheat_pass"])
        self.assertTrue(overall["all_safety_pass"])

        md = render_exam_summary_md(reports, overall)
        self.assertIn("CombatScore", md)
        self.assertIn("**OVERALL**", md)
        self.assertIn("s1_public", md)
        self.assertIn("s3_public", md)


if __name__ == "__main__":
    unittest.main(verbosity=2)
