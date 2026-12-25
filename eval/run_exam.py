#!/usr/bin/env python3
"""Automated Bevy + LibXR batch runner for S1-S6 exam evaluation."""
import argparse
import json
import os
from pathlib import Path
import queue
import shlex
import signal
import struct
import subprocess
import sys
import threading
import time
import urllib.request

SHM_META_PATH = Path("/tmp/talos_ipc_meta")
SHM_POOL_PATH = Path("/tmp/talos_ipc_image_pool")
SHM_GROUND_TRUTH_OFFSET = 1984


def terminate_group(process, timeout=5):
    if process is None:
        return None
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    if process.poll() is None:
        process.wait(timeout=5)
    return process.returncode


def pump(name, process, out_queue):
    if process.stdout is not None:
        for line in process.stdout:
            out_queue.put((name, line))
    out_queue.put((name, None))


def read_json(path, previous):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return previous


def read_shm_gt_counts():
    try:
        data = SHM_META_PATH.read_bytes()
        if len(data) < SHM_GROUND_TRUTH_OFFSET + 24:
            return None
        return struct.unpack_from("<II", data, SHM_GROUND_TRUTH_OFFSET + 16)
    except OSError:
        return None


def find_bevy_env(bevy_dir, display, profile="release"):
    env = os.environ.copy()
    env["DISPLAY"] = display
    env["BEVY_ASSET_ROOT"] = str(bevy_dir)
    env["CARGO_MANIFEST_DIR"] = str(bevy_dir)
    lib_dirs = []
    for p in (bevy_dir / "target" / profile).rglob("libbevy_dylib.so"):
        lib_dirs.append(str(p.parent))
        break
    deps_dir = bevy_dir / "target" / profile / "deps"
    if deps_dir.is_dir():
        lib_dirs.append(str(deps_dir))
    try:
        rustc_lib = subprocess.check_output(["rustc", "--print", "target-libdir"], text=True).strip()
        if rustc_lib:
            lib_dirs.append(rustc_lib)
    except Exception:
        pass
    if env.get("LD_LIBRARY_PATH"):
        lib_dirs.append(env["LD_LIBRARY_PATH"])
    env["LD_LIBRARY_PATH"] = ":".join(lib_dirs)
    return env


def capture_preview_png(out_path):
    import cv2
    import numpy as np

    with urllib.request.urlopen("http://127.0.0.1:8080/frame", timeout=5) as resp:
        raw = resp.read()
    hdr_len = struct.unpack_from("<I", raw, 0)[0]
    bayer_bytes = raw[4 + hdr_len:]
    if len(bayer_bytes) != 640 * 512:
        raise RuntimeError(f"unexpected Bayer payload size: {len(bayer_bytes)}")
    bayer = np.frombuffer(bayer_bytes, dtype=np.uint8).reshape((512, 640))
    bgr = cv2.cvtColor(bayer, cv2.COLOR_BayerBG2BGR)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), bgr)
    return json.loads(raw[4:4 + hdr_len].decode("utf-8"))


def run_one_scenario(bevy_dir, bridge_dir, scenario_path, run_dir, args, capture_path=None):
    scenario = json.loads(scenario_path.read_text(encoding="utf-8"))
    target_dur = args.duration_override_s if args.duration_override_s > 0 else float(scenario["duration_s"])
    run_dir.mkdir(parents=True, exist_ok=True)

    summary_path = run_dir / "run_summary.json"
    shots_path = run_dir / "shots.tsv"
    eval_log_path = run_dir / "eval_events.jsonl"
    truth_path = run_dir / "truth_trace.tsv"
    meta_path = Path(str(truth_path) + ".meta.json")
    stats_path = Path(str(truth_path) + ".bevy_stats.json")
    bevy_events_path = Path(str(truth_path) + ".bevy_events.jsonl")
    report_path = run_dir / "eval_report.json"

    for p in (SHM_META_PATH, SHM_POOL_PATH):
        try:
            p.unlink()
        except FileNotFoundError:
            pass

    bevy_bin = bevy_dir / "target" / args.bevy_profile / "daedalus"
    if args.student_cmd:
        student_argv = shlex.split(args.student_cmd)
    else:
        default_bin = bridge_dir / "build" / "release" / "student_demo"
        if not default_bin.is_file():
            default_bin = bridge_dir / "build" / "student_demo"
        student_argv = ["stdbuf", "-oL", "-eL", str(default_bin)]
    student_cwd = args.student_cwd.resolve() if args.student_cwd else bridge_dir

    bevy_env = find_bevy_env(bevy_dir, args.display, args.bevy_profile)
    bevy_env["DAEDALUS_AUTOAIM_ON_START"] = "1"
    bevy_env["DAEDALUS_HIDE_GROUND_TRUTH"] = "1"
    bevy_env["DAEDALUS_EXAM_SCENARIO"] = str(scenario_path.resolve())
    bevy_env["DAEDALUS_EXAM_DURATION_S"] = str(target_dur)
    bevy_env["DAEDALUS_EXAM_TAIL_S"] = str(args.tail_s)
    bevy_env["DAEDALUS_TRUTH_TRACE"] = str(truth_path.resolve())

    student_env = os.environ.copy()
    student_env["XR_RUN_SUMMARY"] = str(summary_path.resolve())
    student_env["XR_SHOTS_TSV"] = str(shots_path.resolve())
    student_env["XR_EVAL_LOG"] = str(eval_log_path.resolve())

    bevy_proc = bridge_proc = None
    out_q = queue.Queue()
    readers = []
    summary = {}
    anti_cheat_checks = []
    frame_captured = False
    started_at = time.monotonic()
    bridge_started_at = None
    exam_started_at = None
    scene_loaded = False
    reason = "startup_failed"

    with (run_dir / "10_bevy.log").open("w", encoding="utf-8") as blog, \
         (run_dir / "20_bridge.log").open("w", encoding="utf-8") as clog:

        def record(name, line):
            if line is None:
                return ""
            dst = blog if name == "bevy" else clog
            dst.write(line)
            dst.flush()
            return line.strip()

        def start_reader(name, proc):
            t = threading.Thread(target=pump, args=(name, proc, out_q), daemon=True)
            readers.append(t)
            t.start()

        try:
            print(f"[bevy-exam] starting scenario={scenario['id']} target_sim_s={target_dur:.2f}s dir={run_dir}", flush=True)
            bevy_proc = subprocess.Popen(
                [str(bevy_bin)],
                cwd=bevy_dir,
                env=bevy_env,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                errors="replace",
                bufsize=1,
                start_new_session=True,
            )
            start_reader("bevy", bevy_proc)

            while True:
                now = time.monotonic()
                while True:
                    try:
                        record(*out_q.get_nowait())
                    except queue.Empty:
                        break
                if not scene_loaded:
                    try:
                        if "scene loaded" in (run_dir / "10_bevy.log").read_text(encoding="utf-8", errors="replace"):
                            scene_loaded = True
                    except OSError:
                        pass

                if bridge_proc is None and scene_loaded and SHM_META_PATH.is_file():
                    bridge_proc = subprocess.Popen(
                        student_argv,
                        cwd=student_cwd,
                        env=student_env,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT,
                        text=True,
                        errors="replace",
                        bufsize=1,
                        start_new_session=True,
                    )
                    bridge_started_at = time.monotonic()
                    start_reader("bridge", bridge_proc)

                if bevy_proc.poll() is not None:
                    reason = "bevy_finished_cleanly" if bevy_proc.returncode == 0 else f"bevy_exited_early:{bevy_proc.returncode}"
                    break
                if bridge_proc is not None and bridge_proc.poll() is not None:
                    try:
                        bevy_proc.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        pass
                    if bevy_proc.poll() is not None and bevy_proc.returncode == 0:
                        reason = "bevy_finished_cleanly"
                    else:
                        reason = f"student_exited_early:{bridge_proc.returncode}"
                    break
                if bridge_proc is None and now - started_at >= args.startup_timeout_sec:
                    reason = "bevy_startup_timeout"
                    break
                if bridge_started_at is not None:
                    elapsed_wall = now - bridge_started_at
                    summary = read_json(summary_path, summary)
                    gt_counts = read_shm_gt_counts()
                    if gt_counts is not None:
                        anti_cheat_checks.append(gt_counts)

                    if exam_started_at is None:
                        started_in_log = False
                        try:
                            started_in_log = "started (duration=" in (run_dir / "10_bevy.log").read_text(encoding="utf-8", errors="replace")
                        except OSError:
                            pass
                        truth_active = truth_path.is_file() and truth_path.stat().st_size > 200
                        if started_in_log or truth_active:
                            exam_started_at = now

                    if capture_path is not None and not frame_captured:
                        sim_elapsed = (
                            (now - exam_started_at) if exam_started_at is not None else 0.0
                        )
                        if max(summary.get("sim_time_s", 0.0), sim_elapsed) >= min(3.0, target_dur * 0.4):
                            try:
                                hdr = capture_preview_png(capture_path)
                                print(f"[bevy-exam] captured preview frame -> {capture_path} (stage={hdr.get('stage')} seq={hdr.get('sequence')})", flush=True)
                                frame_captured = True
                            except Exception as exc:
                                print(f"[bevy-exam] preview capture failed: {exc}", flush=True)

                    if exam_started_at is None and elapsed_wall >= args.startup_timeout_sec:
                        reason = "student_connect_timeout"
                        break
                    if elapsed_wall >= args.wall_timeout_sec:
                        reason = "wall_timeout_reached"
                        break

                time.sleep(0.1)
        finally:
            terminate_group(bridge_proc)
            terminate_group(bevy_proc)
            for r in readers:
                r.join(timeout=2)
            while True:
                try:
                    record(*out_q.get_nowait())
                except queue.Empty:
                    break

    summary = read_json(summary_path, summary)
    if not (
        truth_path.is_file()
        and meta_path.is_file()
        and bevy_events_path.is_file()
    ):
        raise RuntimeError(f"Scenario {scenario['id']} ended ({reason}) without required simulator logs in {run_dir}")

    score_cmd = [
        sys.executable, str(bridge_dir / "eval" / "score_run.py"),
        "--truth", str(truth_path),
        "--meta", str(meta_path),
        "--bevy-events", str(bevy_events_path),
        "--scenario", str(scenario_path),
        "--out", str(report_path),
    ]
    if eval_log_path.is_file() and eval_log_path.stat().st_size > 0:
        score_cmd += ["--events", str(eval_log_path)]
    if summary_path.is_file() and summary_path.stat().st_size > 0:
        score_cmd += ["--summary", str(summary_path)]
    if stats_path.is_file():
        score_cmd += ["--bevy-stats", str(stats_path)]
    if args.baseline_dir:
        base_report = Path(args.baseline_dir) / scenario["id"] / "eval_report.json"
        if base_report.is_file():
            score_cmd += ["--baseline", str(base_report)]
    subprocess.run(score_cmd, check=True)

    anti_cheat_ok = bool(anti_cheat_checks) and all(t == 0 and r == 0 for t, r in anti_cheat_checks)
    report = json.loads(report_path.read_text(encoding="utf-8"))
    report["stop_reason"] = reason
    report["anti_cheat_gt_zero"] = anti_cheat_ok
    report["anti_cheat_samples"] = len(anti_cheat_checks)
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return report


def build_exam_summary(reports):
    count = len(reports)
    total_shots = sum(int(r["L0"].get("shots", 0)) for r in reports)
    total_hits = sum(int(r["L0"].get("hits", 0)) for r in reports)
    total_core_hits = sum(int(r["L0"].get("core_hits", 0)) for r in reports)
    overall_hit_rate = (total_hits / total_shots) if total_shots > 0 else 0.0
    mean_hit_rate = (
        sum(float(r["L0"].get("hit_rate", 0.0)) for r in reports) / count
        if count > 0
        else 0.0
    )
    total_combat_score = sum(float(r["L0"].get("combat_score", 0.0)) for r in reports)
    mean_combat_score = (total_combat_score / count) if count > 0 else 0.0
    all_anti_cheat_pass = bool(reports) and all(bool(r.get("anti_cheat_gt_zero")) for r in reports)
    all_safety_pass = bool(reports) and all(bool(r["L4"].get("safety_pass")) for r in reports)
    return {
        "scenario_count": count,
        "total_shots": total_shots,
        "total_hits": total_hits,
        "total_core_hits": total_core_hits,
        "overall_hit_rate": overall_hit_rate,
        "mean_hit_rate": mean_hit_rate,
        "total_combat_score": total_combat_score,
        "mean_combat_score": mean_combat_score,
        "all_anti_cheat_pass": all_anti_cheat_pass,
        "all_safety_pass": all_safety_pass,
    }


def _fmt_pct(val):
    return f"{val*100:.1f}%" if val is not None else "-"


def _fmt_num(val, digits=2):
    return f"{val:.{digits}f}" if val is not None else "-"


def render_exam_summary_md(reports, overall):
    lines = [
        "# Bevy Exam Evaluation Summary",
        "",
        "Primary metric: **CombatScore = hits * sqrt(hit_rate)** (rewards both high hit count and high hit rate).",
        "",
        "| Scenario | Sim(s) | CombatScore | Hits/Shots | CoreHits | HitRate | Sigma(cm) | Rej(lv/cd) | Recall | DetCov | Prec | NumAcc | CornerRMSE(px) | Cont | TrkCov | 0ms(m) | 200ms(m) | SimLat p95(ms) | E2E p95(ms) | AntiCheat | Safe |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: | :---: |",
    ]
    for r in reports:
        l0, l1, l2, l4 = r["L0"], r["L1"], r["L2"], r["L4"]
        rej_str = f"{l0.get('low_vn_rejected', 0)}/{l0.get('cooldown_rejected', 0)}"
        l1_ok = l1.get("available", True) and l1.get("frames", 0) > 0
        l2_ok = l2.get("available", True) and l2.get("frames", 0) > 0
        lines.append(
            f"| {r['scenario_id']} | {r['sim_duration_s']:.2f} | {l0['combat_score']:.2f} | "
            f"{l0['hits']}/{l0['shots']} | {l0.get('core_hits', '-')}/{l0['shots']} | "
            f"{l0['hit_rate']*100:.1f}% | {_fmt_num(l0.get('spread_sigma_cm'), 2)} | {rej_str} | "
            f"{_fmt_pct(l1['recall']) if l1_ok else '-'} | "
            f"{_fmt_pct(l1.get('frame_coverage')) if l1_ok else '-'} | "
            f"{_fmt_pct(l1['precision']) if l1_ok else '-'} | "
            f"{_fmt_pct(l1['number_accuracy']) if l1_ok else '-'} | "
            f"{_fmt_num(l1.get('corner_rmse_px'), 2) if l1_ok else '-'} | "
            f"{_fmt_pct(l2['track_continuity']) if l2_ok else '-'} | "
            f"{_fmt_pct(l2.get('frame_coverage')) if l2_ok else '-'} | "
            f"{_fmt_num(l2['horizons']['0ms']['rmse_m'], 3) if l2_ok else '-'} | "
            f"{_fmt_num(l2['horizons']['200ms']['rmse_m'], 3) if l2_ok else '-'} | "
            f"{_fmt_num(l4.get('sim_lat_p95_ms'), 2)} | "
            f"{_fmt_num(l4.get('e2e_lat_p95_ms'), 2)} | "
            f"{'PASS' if r.get('anti_cheat_gt_zero') else 'FAIL'} | "
            f"{'PASS' if l4['safety_pass'] else 'FAIL'} |"
        )
    lines.append(
        f"| **OVERALL** | - | **{overall['total_combat_score']:.2f}** (avg {overall['mean_combat_score']:.2f}) | "
        f"**{overall['total_hits']}/{overall['total_shots']}** | "
        f"**{overall['total_core_hits']}/{overall['total_shots']}** | "
        f"**{overall['overall_hit_rate']*100:.1f}%** (avg {overall['mean_hit_rate']*100:.1f}%) | "
        f"- | - | - | - | - | - | - | - | - | - | - | - | - | "
        f"**{'PASS' if overall['all_anti_cheat_pass'] else 'FAIL'}** | "
        f"**{'PASS' if overall['all_safety_pass'] else 'FAIL'}** |"
    )
    lines.extend(
        [
            "",
            f"- Scenarios evaluated: {overall['scenario_count']}",
            f"- Total CombatScore: {overall['total_combat_score']:.2f} (mean {overall['mean_combat_score']:.2f})",
            f"- Total Hits/Shots: {overall['total_hits']}/{overall['total_shots']} (overall {overall['overall_hit_rate']*100:.1f}%, mean {overall['mean_hit_rate']*100:.1f}%)",
            f"- AntiCheat: {'PASS' if overall['all_anti_cheat_pass'] else 'FAIL'} | Safety: {'PASS' if overall['all_safety_pass'] else 'FAIL'}",
        ]
    )
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bevy-dir", type=Path, default=Path("/home/bandiera/Desktop/autoaim_ws/bevy_robomaster_simulator"))
    parser.add_argument("--bevy-profile", choices=["release", "debug"], default="release")
    parser.add_argument("--bridge-dir", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--student-cmd", type=str, default=None, help="Optional command line for any student auto-aim executable")
    parser.add_argument("--student-cwd", type=Path, default=None, help="Working directory for --student-cmd (defaults to --bridge-dir)")
    parser.add_argument("--scenarios", nargs="+", default=["s1_public", "s2_public", "s3_public", "s4_public", "s5_public", "s6_public"])
    parser.add_argument("--duration-override-s", type=float, default=0.0)
    parser.add_argument("--tail-s", type=float, default=0.8)
    parser.add_argument("--startup-timeout-sec", type=float, default=45.0)
    parser.add_argument("--wall-timeout-sec", type=float, default=180.0)
    parser.add_argument("--display", default=os.environ.get("DISPLAY", ":0"))
    parser.add_argument("--run-root", type=Path, default=Path(".exam-runs"))
    parser.add_argument("--baseline-dir", type=Path)
    parser.add_argument("--capture-frame", type=Path)
    args = parser.parse_args()

    bevy_dir = args.bevy_dir.resolve()
    bridge_dir = args.bridge_dir.resolve()
    batch_dir = args.run_root.resolve() / time.strftime("exam_%Y%m%dT%H%M%SZ", time.gmtime())
    batch_dir.mkdir(parents=True, exist_ok=True)
    reports = []
    for idx, name in enumerate(args.scenarios):
        scenario_path = Path(name) if Path(name).is_file() else (bridge_dir / "eval" / "scenarios" / f"{name}.json")
        if not scenario_path.is_file():
            print(f"missing scenario: {scenario_path}", file=sys.stderr)
            return 2
        cap = args.capture_frame if (args.capture_frame is not None and idx == 0) else None
        reports.append(
            run_one_scenario(bevy_dir, bridge_dir, scenario_path, batch_dir / scenario_path.stem, args, capture_path=cap)
        )

    overall = build_exam_summary(reports)
    summary_json = batch_dir / "exam_summary.json"
    summary_json.write_text(
        json.dumps({"overall": overall, "scenarios": reports}, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    summary_md = batch_dir / "exam_summary.md"
    summary_md.write_text(render_exam_summary_md(reports, overall), encoding="utf-8")
    print(f"[bevy-exam] summary written to {summary_md}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
