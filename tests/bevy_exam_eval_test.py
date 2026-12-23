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
from score_run import score_l0_l3, score_l1, score_l2, score_l4  # noqa: E402


def make_meta():
    hw, hh = 0.0675, 0.028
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
        ideal_elev, _ = solve_ideal_elevation(23.0, 3.5 - 0.21, 0.0, drag_k=DRAG_K)
        cam_rot = rot_x(ideal_elev)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        trace_static = TruthTrace(
            [
                TruthSample(0, cam_pos, cam_rot, veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
                TruthSample(1_000_000, cam_pos, cam_rot, veh_pos, id_rot, (0.0, 0.0, 0.0), 0.0),
            ]
        )
        res = judge_shot(trace_static, meta, 0, 23.0, drag_k=DRAG_K)
        self.assertTrue(res["hit"])
        self.assertEqual(res["plate"], "front")
        self.assertLess(abs(res["muzzle_yaw_err_deg"]), 0.05)
        self.assertLess(abs(res["muzzle_pitch_err_deg"]), 0.1)

        # Spinning (+omega_z and -omega_z)
        for omega in (4.0, -4.0):
            samples = []
            for i in range(0, 1001, 5):
                t = i * 1e-3
                yaw_spin = omega * (t - 0.145)
                samples.append(TruthSample(i * 1000, cam_pos, cam_rot, veh_pos, rot_z(yaw_spin), (0.0, 0.0, 0.0), omega))
            trace_spin = TruthTrace(samples)
            res_s = judge_shot(trace_spin, meta, 0, 23.0, drag_k=DRAG_K)
            self.assertTrue(res_s["hit"], f"expected hit for omega={omega}, got {res_s}")

    def test_scorers_l0_l4(self):
        meta = make_meta()
        cam_pos = (0.0, 0.0, 0.5)
        veh_pos = (0.0, 3.0, 0.5)
        id_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        ideal_elev, _ = solve_ideal_elevation(23.0, 3.0 - 0.21, 0.0, drag_k=DRAG_K)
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

        l0, l3, _ = score_l0_l3(trace, meta, [{"id": 1, "fire_us": 0, "v": 23.0}], 1.0)
        self.assertEqual(l0["hits"], 1)
        self.assertEqual(l0["shots"], 1)
        self.assertLess(abs(l3["muzzle_pitch_err_mean_deg"]), 0.1)

        l4 = score_l4({"d": [{"lat_us": 5000}], "k": [{"lat_us": 6000}], "cmd": [{"lat_us": 7000, "finite": True}]}, {"nonfinite_cmds": 0, "errors": 0})
        self.assertTrue(l4["safety_pass"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
