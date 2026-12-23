#!/usr/bin/env python3
"""Unit tests for Bevy W_aim geometry, projection, ballistics, and L0-L4 scorer."""
import math
from pathlib import Path
import sys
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
    bevy_vec_to_aim,
    m_mul,
    project_world_to_native,
    rot_x,
    rot_z,
    yaw_pitch_from_dir_aim,
)
from score_run import (  # noqa: E402
    compute_rm2027_spread_sigma_m,
    score_l0_bevy_authoritative,
    score_l0_l3,
    score_l1,
    score_l2,
    score_l4,
)


def make_meta():
    hw, hh = 0.0675, 0.0625
    core_hw, core_hh = 0.0675, 0.028
    tilt = math.radians(-15.0)
    r_tilt = rot_x(tilt)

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
        ("front", (0.0, -0.21, 0.0), 0.0),
        ("right", (0.21, 0.0, 0.0), 0.5 * math.pi),
        ("back", (0.0, 0.21, 0.0), math.pi),
        ("left", (-0.21, 0.0, 0.0), -0.5 * math.pi),
    ):
        r = m_mul(rot_z(yaw), r_tilt)
        corners = [
            v_add(trans, m_vec(r, (-hw, 0.0, hh))),
            v_add(trans, m_vec(r, (-hw, 0.0, -hh))),
            v_add(trans, m_vec(r, (hw, 0.0, -hh))),
            v_add(trans, m_vec(r, (hw, 0.0, hh))),
        ]
        plates.append(
            {
                "name": name,
                "center": list(trans),
                "normal": list(m_vec(r, (0.0, -1.0, 0.0))),
                "u_axis": list(m_vec(r, (1.0, 0.0, 0.0))),
                "v_axis": list(m_vec(r, (0.0, 0.0, 1.0))),
                "corners": [list(c) for c in corners],
            }
        )

    return TruthMeta(
        {
            "coordinate_frame": "W_aim_right_forward_up",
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
    def test_bevy_vec_to_aim_basis(self):
        self.assertEqual(bevy_vec_to_aim((1.0, 0.0, 0.0)), (1.0, 0.0, 0.0))
        self.assertEqual(bevy_vec_to_aim((0.0, 1.0, 0.0)), (0.0, 0.0, 1.0))
        self.assertEqual(bevy_vec_to_aim((0.0, 0.0, -1.0)), (0.0, 1.0, 0.0))

    def test_projection_and_yaw_pitch_signs(self):
        meta = make_meta()
        cam_pos = (0.0, 0.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        uv_c = project_world_to_native((0.0, 4.0, 0.5), cam_pos, id_rot, meta.camera)
        uv_r = project_world_to_native((0.2, 4.0, 0.5), cam_pos, id_rot, meta.camera)
        uv_u = project_world_to_native((0.0, 4.0, 0.7), cam_pos, id_rot, meta.camera)
        self.assertAlmostEqual(uv_c[0], 720.0, places=6)
        self.assertAlmostEqual(uv_c[1], 540.0, places=6)
        self.assertGreater(uv_r[0], uv_c[0])
        self.assertLess(uv_u[1], uv_c[1])

        yaw_l = 0.25
        sample = TruthSample(0, cam_pos, rot_z(yaw_l), (0.0, 3.0, 0.5), id_rot, (0.0, 0.0, 0.0), 0.0)
        d = barrel_direction_world(sample)
        y, e = yaw_pitch_from_dir_aim(d)
        self.assertAlmostEqual(y, yaw_l, places=6)
        self.assertAlmostEqual(e, 0.0, places=6)

        elev_u = 0.15
        sample_p = TruthSample(0, cam_pos, rot_x(elev_u), (0.0, 3.0, 0.5), id_rot, (0.0, 0.0, 0.0), 0.0)
        d2 = barrel_direction_world(sample_p)
        y2, e2 = yaw_pitch_from_dir_aim(d2)
        self.assertAlmostEqual(y2, 0.0, places=6)
        self.assertAlmostEqual(e2, elev_u, places=6)

    def test_rk4_hits_static_and_spinning_plates(self):
        meta = make_meta()
        cam_pos = (0.0, 0.0, 0.5)
        veh_pos = (0.0, 3.5, 0.5)
        ideal_elev, ideal_tof = solve_ideal_elevation(22.0, 3.5 - 0.21, 0.0, drag_k=DRAG_K)
        cam_rot = rot_x(ideal_elev)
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
        veh_pos = (0.0, 3.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        ideal_elev, _ = solve_ideal_elevation(22.0, 3.0 - 0.21, 0.0, drag_k=DRAG_K)
        sample = TruthSample(0, cam_pos, rot_x(ideal_elev), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0)
        trace = TruthTrace([sample, TruthSample(1_000_000, cam_pos, rot_x(ideal_elev), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0)])

        front = next(p for p in armor_plates_world(sample, meta) if p["name"] == "front")
        pts2d = [list(project_world_to_native(c, sample.cam_pos, sample.cam_rot, meta.camera)) for c in front["corners"]]
        l1 = score_l1(trace, meta, [{"sim_us": 0, "armors": [{"c": 1, "n": 2, "pts": pts2d}]}])
        self.assertAlmostEqual(l1["recall"], 1.0)
        self.assertAlmostEqual(l1["precision"], 1.0)
        self.assertAlmostEqual(l1["number_accuracy"], 1.0)
        self.assertAlmostEqual(l1["corner_rmse_px"], 0.0, places=6)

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
        veh_pos = (0.0, 3.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        horiz = 3.0 - 0.21
        # Target v = +0.045 m on 15-deg tilted plate -> dz = 0.045 * cos(15), dy = 0.045 * sin(15).
        target_z = 0.045 * math.cos(math.radians(15.0))
        target_y = horiz + 0.045 * math.sin(math.radians(15.0))
        ideal_elev, _ = solve_ideal_elevation(22.0, target_y, target_z, drag_k=DRAG_K)
        cam_rot = rot_x(ideal_elev)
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
        veh_pos = (0.0, 3.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        # 1) Slow head-on shot (10 m/s < 12 m/s)
        elev_slow, _ = solve_ideal_elevation(10.0, 3.0 - 0.21, 0.0, drag_k=DRAG_K)
        trace_slow = TruthTrace(
            [
                TruthSample(0, cam_pos, rot_x(elev_slow), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
                TruthSample(1_000_000, cam_pos, rot_x(elev_slow), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
            ]
        )
        res_slow = judge_shot(trace_slow, meta, 0, 10.0, drag_k=DRAG_K)
        self.assertFalse(res_slow["hit"])
        self.assertEqual(res_slow["reject_reason"], "low_vn")
        self.assertLessEqual(res_slow["impact_normal_speed_mps"], 12.0)

        # 2) Fast 22 m/s shot striking a front plate yawed 65 deg (v_n < 12 m/s)
        yaw_rot = rot_z(math.radians(65.0))
        front_c = (0.21 * math.sin(math.radians(65.0)), -0.21 * math.cos(math.radians(65.0)), 0.0)
        tgt_pos = (veh_pos[0] + front_c[0], veh_pos[1] + front_c[1], veh_pos[2])
        horiz = math.hypot(tgt_pos[0], tgt_pos[1])
        elev_ob, _ = solve_ideal_elevation(22.0, horiz, 0.0, drag_k=DRAG_K)
        aim_yaw = math.atan2(-tgt_pos[0], tgt_pos[1])
        cam_rot_ob = m_mul(rot_z(aim_yaw), rot_x(elev_ob))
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
        veh_pos = (0.0, 3.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        ideal_elev, _ = solve_ideal_elevation(22.0, 3.0 - 0.21, 0.0, drag_k=DRAG_K)
        trace = TruthTrace(
            [
                TruthSample(0, cam_pos, rot_x(ideal_elev), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
                TruthSample(1_000_000, cam_pos, rot_x(ideal_elev), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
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
        veh_pos = (0.0, 3.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        ideal_elev, _ = solve_ideal_elevation(22.0, 3.0 - 0.21, 0.0, drag_k=DRAG_K)
        trace = TruthTrace(
            [
                TruthSample(0, cam_pos, rot_x(ideal_elev), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
                TruthSample(1_000_000, cam_pos, rot_x(ideal_elev), veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
            ]
        )
        muzzle_dir = [0.0, math.cos(ideal_elev), math.sin(ideal_elev)]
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


if __name__ == "__main__":
    unittest.main(verbosity=2)
