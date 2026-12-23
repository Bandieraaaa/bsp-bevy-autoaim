#!/usr/bin/env python3
"""Offline L0-L4 scorer for Bevy S1-S3 closed-loop exam runs."""
import argparse
import json
import math
from pathlib import Path
import sys

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from ballistics import DRAG_K, judge_shot  # noqa: E402
from geometry import (  # noqa: E402
    TruthMeta,
    TruthTrace,
    armor_plates_world,
    plate_of_target_aim,
    v_norm,
    v_sub,
    visible_armor_plates,
    world_to_aim_point,
)

MATCH_DIST_PX = 40.0
CONVERGENCE_THRESH_M = 0.05
HORIZONS_MS = (0, 100, 200, 300)


def percentile(values, p):
    if not values:
        return None
    s = sorted(values)
    idx = p * (len(s) - 1)
    lo = int(math.floor(idx))
    hi = int(math.ceil(idx))
    if lo == hi:
        return s[lo]
    return s[lo] + (idx - lo) * (s[hi] - s[lo])


def mean(values):
    return sum(values) / len(values) if values else None


def rmse(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else None


def load_events(path):
    grouped = {"s": [], "d": [], "k": [], "a": [], "cmd": [], "shot": []}
    lines = Path(path).read_text(encoding="utf-8").splitlines()
    last_idx = len(lines) - 1
    for idx, line in enumerate(lines):
        line = line.strip()
        if not line:
            continue
        try:
            ev = json.loads(line)
        except json.JSONDecodeError:
            if idx == last_idx:
                print(f"[score] ignoring truncated final JSONL line in {path}", file=sys.stderr)
                break
            raise
        kind = ev.get("t")
        if kind in grouped:
            grouped[kind].append(ev)
    return grouped


def compute_rm2027_spread_sigma_m(panel_xy_pts):
    """RM 2027 Rule Manual Section 5.2 spread radius sigma (m).

    Median Euclidean distance of hit coordinates (x, y) from (median(x), median(y)).
    """
    if not panel_xy_pts:
        return None
    mx = percentile([p[0] for p in panel_xy_pts], 0.5)
    my = percentile([p[1] for p in panel_xy_pts], 0.5)
    return percentile([math.hypot(x - mx, y - my) for x, y in panel_xy_pts], 0.5)


def load_bevy_events(path):
    grouped = {"launch": [], "impact": []}
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        ev = json.loads(line)
        kind = ev.get("t")
        if kind in grouped:
            grouped[kind].append(ev)
    return grouped


def score_l0_bevy_authoritative(trace, meta, bevy_events, duration_s):
    """Paradigm A authoritative L0 scoring directly from Bevy's launch and sub-step ToI events."""
    launches = sorted(
        bevy_events.get("launch", []),
        key=lambda e: (int(e["fire_us"]), int(e["shot_id"])),
    )
    impacts_by_id = {int(e["shot_id"]): e for e in bevy_events.get("impact", [])}

    hits = 0
    core_hits = 0
    low_vn_rejected = 0
    cooldown_rejected = 0
    hit_dists_cm = []
    hit_panel_xy = []
    hit_times_us = []
    first_us = trace.min_us

    launches_for_l3 = []
    for lch in launches:
        sid = int(lch["shot_id"])
        launches_for_l3.append(
            {
                "id": sid,
                "fire_us": int(lch["fire_us"]),
                "v": float(lch["v"]),
                "muzzle_pos": lch.get("muzzle_pos"),
                "muzzle_dir": lch.get("muzzle_dir"),
            }
        )
        imp = impacts_by_id.get(sid)
        if imp is None:
            continue
        if imp.get("hit"):
            hits += 1
            if imp.get("core_hit"):
                core_hits += 1
            hit_dists_cm.append(math.hypot(float(imp["u_m"]), float(imp["v_m"])) * 100.0)
            hit_panel_xy.append((float(imp["panel_x_m"]), float(imp["panel_y_m"])))
            hit_times_us.append(int(imp["t_hit_us"]))
        else:
            outcome = imp.get("outcome")
            if outcome == "low_vn":
                low_vn_rejected += 1
            elif outcome == "cooldown":
                cooldown_rejected += 1

    n_shots = len(launches)
    hit_rate = (hits / n_shots) if n_shots > 0 else 0.0
    core_hit_rate = (core_hits / n_shots) if n_shots > 0 else 0.0
    hits_per_sec = hits / max(1e-6, duration_s)
    combat_score = hits * math.sqrt(hit_rate)
    ttfh_s = ((min(hit_times_us) - first_us) * 1e-6) if hit_times_us else None
    sigma_m = compute_rm2027_spread_sigma_m(hit_panel_xy)
    l0 = {
        "referee": "bevy_physics_toi",
        "shots": n_shots,
        "hits": hits,
        "core_hits": core_hits,
        "shots_truncated_in_flight": 0,
        "low_vn_rejected": low_vn_rejected,
        "cooldown_rejected": cooldown_rejected,
        "hit_rate": hit_rate,
        "core_hit_rate": core_hit_rate,
        "hits_per_sec": hits_per_sec,
        "ttfh_s": ttfh_s,
        "combat_score": combat_score,
        "hit_center_dist_p50_cm": percentile(hit_dists_cm, 0.5),
        "spread_sigma_cm": (sigma_m * 100.0) if sigma_m is not None else None,
        "strike_panel_mm": [
            round(meta.strike_half_width_m * 2000.0, 1),
            round(meta.strike_half_height_m * 2000.0, 1),
        ],
        "core_panel_mm": [
            round(meta.core_half_width_m * 2000.0, 1),
            round(meta.core_half_height_m * 2000.0, 1),
        ],
    }
    return l0, launches_for_l3


def score_l0_l3(trace, meta, shots, duration_s, drag_k=DRAG_K):
    shot_results = []
    truncated_shots = 0

    for s in shots:
        fire_us = int(s["fire_us"])
        if fire_us > trace.max_us:
            truncated_shots += 1
            continue
        res = judge_shot(
            trace,
            meta,
            fire_us,
            float(s["v"]),
            drag_k=drag_k,
            muzzle_pos=s.get("muzzle_pos"),
            muzzle_dir=s.get("muzzle_dir"),
        )
        if res.get("truncated"):
            truncated_shots += 1
            continue
        res["shot_id"] = s["id"]
        res["fire_us"] = fire_us
        shot_results.append(res)

    min_interval_us = int(round(meta.min_detection_interval_s * 1e6))
    plate_last_hit_us = {}
    hits = 0
    core_hits = 0
    low_vn_rejected = 0
    cooldown_rejected = 0
    ttfh_s = None
    first_us = trace.min_us
    yaw_errs, pitch_errs = [], []
    miss_dists_cm, miss_lat_cm, miss_vert_cm = [], [], []
    hit_dists_cm = []
    hit_panel_xy = []

    for res in sorted(shot_results, key=lambda r: (r["impact_us"], r["shot_id"])):
        if res["hit"]:
            last_us = plate_last_hit_us.get(res["plate"])
            if last_us is not None and (res["impact_us"] - last_us) < min_interval_us - 1:
                res["hit"] = False
                res["core_hit"] = False
                res["reject_reason"] = "cooldown"
                cooldown_rejected += 1
                miss_dists_cm.append(res["miss_dist_m"] * 100.0)
                miss_lat_cm.append(res["miss_lat_m"] * 100.0)
                miss_vert_cm.append(res["miss_vert_m"] * 100.0)
            else:
                plate_last_hit_us[res["plate"]] = res["impact_us"]
                hits += 1
                if res.get("core_hit"):
                    core_hits += 1
                if res.get("panel_x_m") is not None and res.get("panel_y_m") is not None:
                    hit_panel_xy.append((res["panel_x_m"], res["panel_y_m"]))
                hit_dists_cm.append(res["miss_dist_m"] * 100.0)
                if ttfh_s is None:
                    ttfh_s = (res["impact_us"] - first_us) * 1e-6
        else:
            if res.get("reject_reason") == "low_vn":
                low_vn_rejected += 1
            miss_dists_cm.append(res["miss_dist_m"] * 100.0)
            miss_lat_cm.append(res["miss_lat_m"] * 100.0)
            miss_vert_cm.append(res["miss_vert_m"] * 100.0)
        if res.get("muzzle_yaw_err_deg") is not None:
            yaw_errs.append(res["muzzle_yaw_err_deg"])
        if res.get("muzzle_pitch_err_deg") is not None:
            pitch_errs.append(res["muzzle_pitch_err_deg"])

    n_shots = len(shot_results)
    hit_rate = (hits / n_shots) if n_shots > 0 else 0.0
    core_hit_rate = (core_hits / n_shots) if n_shots > 0 else 0.0
    hits_per_sec = hits / max(1e-6, duration_s)
    combat_score = hits * math.sqrt(hit_rate)
    sigma_m = compute_rm2027_spread_sigma_m(hit_panel_xy)
    l0 = {
        "shots": n_shots,
        "hits": hits,
        "core_hits": core_hits,
        "shots_truncated_in_flight": truncated_shots,
        "low_vn_rejected": low_vn_rejected,
        "cooldown_rejected": cooldown_rejected,
        "hit_rate": hit_rate,
        "core_hit_rate": core_hit_rate,
        "hits_per_sec": hits_per_sec,
        "ttfh_s": ttfh_s,
        "combat_score": combat_score,
        "hit_center_dist_p50_cm": percentile(hit_dists_cm, 0.5),
        "spread_sigma_cm": (sigma_m * 100.0) if sigma_m is not None else None,
        "strike_panel_mm": [
            round(meta.strike_half_width_m * 2000.0, 1),
            round(meta.strike_half_height_m * 2000.0, 1),
        ],
        "core_panel_mm": [
            round(meta.core_half_width_m * 2000.0, 1),
            round(meta.core_half_height_m * 2000.0, 1),
        ],
    }
    all_dists_cm = hit_dists_cm + miss_dists_cm
    l3 = {
        "muzzle_yaw_err_mean_deg": mean(yaw_errs),
        "muzzle_yaw_err_rmse_deg": rmse(yaw_errs),
        "muzzle_pitch_err_mean_deg": mean(pitch_errs),
        "muzzle_pitch_err_rmse_deg": rmse(pitch_errs),
        "miss_dist_p50_cm": percentile(all_dists_cm, 0.5),
        "miss_dist_p95_cm": percentile(all_dists_cm, 0.95),
        "miss_lat_bias_cm": mean(miss_lat_cm),
        "miss_vert_bias_cm": mean(miss_vert_cm),
    }
    return l0, l3, shot_results


def score_l1(trace, meta, det_events, target_color=None, target_number=None):
    if target_color is None:
        target_color = meta.target_color
    if target_number is None:
        target_number = meta.target_number
    total_gt = 0
    total_pred = 0
    tp = 0
    num_correct = 0
    color_correct = 0
    corner_errors = []

    for ev in det_events:
        sim_us = int(ev["sim_us"])
        if sim_us < trace.min_us or sim_us > trace.max_us:
            continue
        sample = trace.at(sim_us)
        gt_plates = visible_armor_plates(sample, meta, max_view_deg=70.0)
        preds = ev.get("armors", [])
        total_gt += len(gt_plates)
        total_pred += len(preds)

        pairs = []
        for pi, pred in enumerate(preds):
            pts = pred.get("pts", [])
            if len(pts) != 4:
                continue
            for gi, gt in enumerate(gt_plates):
                dists = [
                    math.hypot(pts[k][0] - gt["corners_2d"][k][0], pts[k][1] - gt["corners_2d"][k][1])
                    for k in range(4)
                ]
                mean_d = sum(dists) / 4.0
                if mean_d <= MATCH_DIST_PX:
                    pairs.append((mean_d, pi, gi, dists))
        pairs.sort(key=lambda x: x[0])
        used_p = set()
        used_g = set()
        for _, pi, gi, dists in pairs:
            if pi in used_p or gi in used_g:
                continue
            used_p.add(pi)
            used_g.add(gi)
            tp += 1
            pred = preds[pi]
            if pred.get("c") == target_color:
                color_correct += 1
            if pred.get("n") == target_number:
                num_correct += 1
            corner_errors.extend(dists)

    n_frames = len(det_events)
    fp = total_pred - tp
    return {
        "frames": n_frames,
        "visible_gt_armors": total_gt,
        "predicted_armors": total_pred,
        "true_positives": tp,
        "recall": (tp / total_gt) if total_gt > 0 else 0.0,
        "precision": (tp / total_pred) if total_pred > 0 else 0.0,
        "fppi": (fp / n_frames) if n_frames > 0 else 0.0,
        "color_accuracy": (color_correct / tp) if tp > 0 else 0.0,
        "number_accuracy": (num_correct / tp) if tp > 0 else 0.0,
        "corner_rmse_px": rmse(corner_errors),
        "corner_p95_px": percentile(corner_errors, 0.95),
    }


def score_l2(trace, meta, trk_events):
    valid_frames = [ev for ev in trk_events if trace.min_us <= int(ev["sim_us"]) <= trace.max_us]
    tracking_frames = sum(1 for ev in valid_frames if ev.get("trk"))
    continuity = (tracking_frames / len(valid_frames)) if valid_frames else 0.0

    horizon_errs = {h: [] for h in HORIZONS_MS}
    convergence_time_s = None
    first_us = trace.min_us

    for ev in valid_frames:
        if not ev.get("trk"):
            continue
        pos = ev.get("pos") or []
        vel = ev.get("vel") or []
        if len(pos) != 3 or len(vel) != 3 or not all(v is not None for v in pos + vel):
            continue
        sim_us = int(ev["sim_us"])
        sample_now = trace.at(sim_us)
        armors_num = max(1, int(ev.get("n", 4)))

        for h_ms in HORIZONS_MS:
            fut_us = sim_us + h_ms * 1000
            if fut_us > trace.max_us:
                continue
            dt_s = h_ms * 1e-3
            sample_fut = trace.at(fut_us)
            gt_plates_aim = [
                world_to_aim_point(p["center"], sample_now.cam_pos)
                for p in armor_plates_world(sample_fut, meta)
            ]
            pred_plates = [plate_of_target_aim(ev, idx, dt_s) for idx in range(armors_num)]
            if armors_num == 1:
                chosen_pred = pred_plates[0]
            else:
                chosen_pred = min(pred_plates, key=lambda p: math.hypot(p[0], p[1]))
            err_m = min(v_norm(v_sub(chosen_pred, g)) for g in gt_plates_aim)
            horizon_errs[h_ms].append(err_m)
            if h_ms == 0 and convergence_time_s is None and err_m <= CONVERGENCE_THRESH_M:
                convergence_time_s = (sim_us - first_us) * 1e-6

    horizons = {
        f"{h}ms": {"rmse_m": rmse(vals), "p95_m": percentile(vals, 0.95), "samples": len(vals)}
        for h, vals in horizon_errs.items()
    }
    return {
        "frames": len(valid_frames),
        "tracking_frames": tracking_frames,
        "track_continuity": continuity,
        "convergence_time_s": convergence_time_s,
        "horizons": horizons,
    }


def score_l4(events, summary):
    det_lats = [ev["lat_us"] * 1e-3 for ev in events["d"] if ev.get("lat_us", -1) >= 0]
    trk_lats = [ev["lat_us"] * 1e-3 for ev in events["k"] if ev.get("lat_us", -1) >= 0]
    cmd_lats = [ev["lat_us"] * 1e-3 for ev in events["cmd"] if ev.get("lat_us", -1) >= 0]
    nonfinite = int(summary.get("nonfinite_cmds", 0)) + sum(
        1 for ev in events["cmd"] if not ev.get("finite", True)
    )
    errors = int(summary.get("errors", 0))
    return {
        "det_lat_p50_ms": percentile(det_lats, 0.5),
        "det_lat_p95_ms": percentile(det_lats, 0.95),
        "trk_lat_p50_ms": percentile(trk_lats, 0.5),
        "trk_lat_p95_ms": percentile(trk_lats, 0.95),
        "e2e_lat_p50_ms": percentile(cmd_lats, 0.5),
        "e2e_lat_p95_ms": percentile(cmd_lats, 0.95),
        "nonfinite_cmds": nonfinite,
        "errors": errors,
        "safety_pass": (nonfinite == 0 and errors == 0),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--truth", type=Path, required=True)
    parser.add_argument("--meta", type=Path)
    parser.add_argument("--bevy-stats", type=Path)
    parser.add_argument("--bevy-events", type=Path)
    parser.add_argument("--events", type=Path, required=True)
    parser.add_argument("--summary", type=Path, required=True)
    parser.add_argument("--scenario", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--baseline", type=Path)
    args = parser.parse_args()

    meta_path = args.meta if args.meta else Path(str(args.truth) + ".meta.json")
    stats_path = args.bevy_stats if args.bevy_stats else Path(str(args.truth) + ".bevy_stats.json")
    bevy_events_path = args.bevy_events if args.bevy_events else Path(str(args.truth) + ".bevy_events.jsonl")
    if not meta_path.is_file():
        raise FileNotFoundError(f"missing truth metadata: {meta_path}")

    scenario = json.loads(args.scenario.read_text(encoding="utf-8"))
    summary = json.loads(args.summary.read_text(encoding="utf-8"))
    trace = TruthTrace.from_tsv(args.truth)
    meta = TruthMeta.from_json(meta_path)
    events = load_events(args.events)
    duration_s = max(1e-3, (trace.max_us - trace.min_us) * 1e-6)

    rk4_crosscheck = None
    if bevy_events_path.is_file():
        bevy_events = load_bevy_events(bevy_events_path)
        l0, launches_for_l3 = score_l0_bevy_authoritative(trace, meta, bevy_events, duration_s)
        rk4_l0, l3, shot_results = score_l0_l3(trace, meta, launches_for_l3, duration_s)
        rk4_crosscheck = {
            "shots": rk4_l0["shots"],
            "hits": rk4_l0["hits"],
            "core_hits": rk4_l0["core_hits"],
            "shots_truncated_in_flight": rk4_l0["shots_truncated_in_flight"],
            "low_vn_rejected": rk4_l0["low_vn_rejected"],
            "cooldown_rejected": rk4_l0["cooldown_rejected"],
            "spread_sigma_cm": rk4_l0["spread_sigma_cm"],
        }
    else:
        l0, l3, shot_results = score_l0_l3(trace, meta, events["shot"], duration_s)
        l0["referee"] = "rk4_legacy"

    l1 = score_l1(trace, meta, events["d"])
    l2 = score_l2(trace, meta, events["k"])
    l4 = score_l4(events, summary)

    if args.baseline and args.baseline.is_file():
        base = json.loads(args.baseline.read_text(encoding="utf-8"))
        base_cs = base.get("L0", {}).get("combat_score", 0.0)
        l0["combat_score_norm_100"] = (100.0 * l0["combat_score"] / base_cs) if base_cs > 0 else None

    report = {
        "scenario_id": scenario.get("id", args.scenario.stem),
        "mode": scenario.get("mode", ""),
        "sim_duration_s": duration_s,
        "L0": l0,
        "L1": l1,
        "L2": l2,
        "L3": l3,
        "L4": l4,
        "shot_count_logged": len(shot_results),
    }
    if rk4_crosscheck is not None:
        report["rk4_crosscheck"] = rk4_crosscheck
    if stats_path.is_file():
        report["bevy_physics"] = json.loads(stats_path.read_text(encoding="utf-8"))

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    aux_str = ""
    if rk4_crosscheck is not None:
        aux_str = (
            f" rk4={rk4_crosscheck['hits']}/{rk4_crosscheck['shots']}"
            f"(lv={rk4_crosscheck['low_vn_rejected']},cd={rk4_crosscheck['cooldown_rejected']})"
        )
    elif "bevy_physics" in report:
        bp = report["bevy_physics"]
        aux_str = f" bevy={bp.get('accurate_hits', 0)}/{bp.get('launches', 0)}"
    sigma_str = f"{l0['spread_sigma_cm']:.2f}cm" if l0["spread_sigma_cm"] is not None else "n/a"
    print(
        f"[score] {report['scenario_id']} ref={l0.get('referee')} dur={duration_s:.2f}s "
        f"L0: hits={l0['hits']}/{l0['shots']} ({l0['hit_rate']*100:.1f}%) "
        f"core={l0['core_hits']}/{l0['shots']} rej(lv={l0['low_vn_rejected']},cd={l0['cooldown_rejected']}) "
        f"sigma={sigma_str} cs={l0['combat_score']:.2f}{aux_str} | "
        f"L1: rec={l1['recall']*100:.1f}% prec={l1['precision']*100:.1f}% "
        f"num={l1['number_accuracy']*100:.1f}% rmse={l1['corner_rmse_px'] or -1:.2f}px | "
        f"L2: cont={l2['track_continuity']*100:.1f}% "
        f"0ms={l2['horizons']['0ms']['rmse_m'] or -1:.3f}m "
        f"200ms={l2['horizons']['200ms']['rmse_m'] or -1:.3f}m | "
        f"L4: e2e_p95={l4['e2e_lat_p95_ms'] or -1:.2f}ms safe={l4['safety_pass']}"
    )


if __name__ == "__main__":
    main()
