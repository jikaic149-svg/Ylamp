"""Finite J1 baseline through the ordinary reference/PD path, not Speed PI.

--execute is mandatory for USB/motion. No firmware/preset writes, enable,
fault clear, retry or tuning. The one scoped wrist-model mismatch requires
the user's explicit no-contact confirmation; other CAD checks remain.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time

import numpy as np

from j1_low_speed_baseline import ROOT, IMAGE_SHA, sha, save
from five_trajectory import RuckigTrajectory, DEFAULT_NATIVE, normalize_points, trajectory_hash


def make_points(origin, cruise_seconds=(2., 2.), *, joint=1):
    """17 complete states: prepare, then .02/-.02/.08/-.08 rad/s with holds."""
    q = np.asarray(origin, float).copy()
    if q.shape != (5,) or not np.isfinite(q).all():
        raise ValueError("Five finite software angles required")
    if type(joint) is not int or not 1 <= joint <= 5:
        raise ValueError("Joint must be 1..5")
    axis = joint-1
    if len(cruise_seconds) != 2 or any(not math.isfinite(s) or s <= 0 for s in cruise_seconds):
        raise ValueError("Two positive finite uniform durations required")
    cruise_ms = [round(s*1000) for s in cruise_seconds]
    if any(ms % 2 or abs(ms-s*1000) > 1e-6 for ms, s in zip(cruise_ms, cruise_seconds)):
        raise ValueError("Uniform durations must align to the native 2ms timebase")
    points, legs = [], []
    at = 500

    def append(position, speed=0.):
        velocity = [0.]*5
        velocity[axis] = speed
        points.append(dict(at_ms=at, position_deg=position.tolist(),
            velocity_rad_s=velocity, acceleration_rad_s2=[0.]*5))
        return len(points)-1

    append(q)
    for index, speed in enumerate((.02, -.02, .08, -.08)):
        beginning = len(points)-1
        at += 500
        q[axis] += math.degrees(speed*.25)
        ramp_end = append(q, speed)
        at += cruise_ms[index//2]
        q[axis] += math.degrees(speed*cruise_ms[index//2]*.001)
        cruise_end = append(q, speed)
        at += 500
        q[axis] += math.degrees(speed*.25)
        stop = append(q)
        at += 500
        hold = append(q)
        legs.append(dict(reference_rad_s=speed, begin_index=beginning,
            ramp_end_index=ramp_end, cruise_end_index=cruise_end,
            stop_index=stop, hold_end_index=hold))
    return normalize_points(points), legs


class ScopedGeometry:
    """Retain original checker; annotate only the user-confirmed static pair."""
    def __init__(self):
        from five_friction_campaign import GEOMETRY
        original = "const hits=[...m.collisions(q),...m.floorHits()]; checked++;"
        if GEOMETRY.count(original) != 1:
            raise ValueError("Original geometry checker changed")
        code = GEOMETRY.replace("let checked=0, witness=null;",
                                "let checked=0, witness=null, wristIgnored=0;")
        code = code.replace(original,
            "const allHits=[...m.collisions(q),...m.floorHits()]; "
            "wristIgnored+=allHits.filter(h=>h==='part0/part1').length; "
            "const hits=allHits.filter(h=>h!=='part0/part1'); checked++;")
        code = code.replace("{checked,witness,finite_step_deg:3}",
                            "{checked,witness,wristIgnored,finite_step_deg:3}")
        self.script_sha256 = hashlib.sha256(code.encode()).hexdigest()
        self.process = subprocess.Popen(["node", "--input-type=module", "-e", code],
            cwd=ROOT/"tools/urdf_collision", stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            text=True, encoding="utf-8")
        while True:
            row = self.process.stdout.readline()
            if not row:
                raise RuntimeError("Original CAD loader failed")
            if row.startswith("{"):
                self.source = json.loads(row)
                break

    def check(self, paths):
        self.process.stdin.write(json.dumps(paths)+chr(10))
        self.process.stdin.flush()
        result = json.loads(self.process.stdout.readline())
        if result["witness"]:
            raise ValueError("Additional CAD intersection: "+str(result["witness"]))
        return result

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.process.stdin.close()
        self.process.wait(timeout=10)


def prepare(origin, velocity, geometry, cruise_seconds=(2., 2.), *, joint=1):
    from five_continuous_motion import check_curve
    points, legs = make_points(origin, cruise_seconds, joint=joint)
    axis = joint-1
    check = check_curve(origin, points, geometry, velocity)
    curve = RuckigTrajectory(origin, points, origin_velocity_rad_s=velocity)
    # The diagnostic must actually contain a constant-speed core. Do not
    # assume sparse through-states automatically preserve this property.
    for leg in legs:
        begin = curve.knot_ms[leg["ramp_end_index"]]
        end = curve.knot_ms[leg["cruise_end_index"]]
        _, v, a = curve.sample(np.arange(begin, end+1, 2)*.001)
        if (np.max(abs(v[:, axis]-leg["reference_rad_s"])) > 5e-6 or
                np.max(abs(a[:, axis])) > 1e-4):
            raise ValueError("Native planner did not preserve the requested uniform core")
        leg["planned_cruise_ms"] = [begin, end]
    return points, legs, check


def summarize(rows, active, legs, *, joint=1):
    a = np.asarray(rows, float)
    if a.ndim != 2 or a.shape[1] != 10 or len(a) < 10:
        return dict(failure=f"Insufficient actual J{joint} observations")
    results = []
    for leg in legs:
        knots = active["knot_ms"]
        intervals = dict(
            acceleration=(knots[leg["begin_index"]], knots[leg["ramp_end_index"]]),
            uniform=(knots[leg["ramp_end_index"]], knots[leg["cruise_end_index"]]),
            deceleration=(knots[leg["cruise_end_index"]], knots[leg["stop_index"]]),
            hold=(knots[leg["stop_index"]], knots[leg["hold_end_index"]]))
        phases = {}
        for name, (begin, end) in intervals.items():
            selected = a[(a[:, 2]*1000 >= begin) & (a[:, 2]*1000 <= end)]
            if len(selected) < 5:
                phases[name] = dict(samples=len(selected), insufficient=True)
                continue
            dt = np.diff(selected[:, 2])
            intervals_ok = (dt > 0) & (dt <= .1+1e-9)
            velocity_from_position = np.divide(np.radians(np.diff(selected[:, 4])), dt,
                out=np.full_like(dt, np.nan), where=dt > 0)
            same_code = (abs(np.diff(selected[:, 4])) < 1e-10) & intervals_ok
            run = longest = target_during_longest = 0.
            first = 0
            for k, unchanged in enumerate(same_code):
                if unchanged:
                    if run == 0:
                        first = k
                    run += dt[k]
                    if run > longest:
                        longest = run
                        target_during_longest = abs(selected[k+1, 3]-selected[first, 3])
                else:
                    run = 0.
            phases[name] = dict(samples=len(selected),
                observed_ms=[float(selected[0, 2]*1000), float(selected[-1, 2]*1000)],
                max_source_gap_ms=float(max(dt)*1000),
                position_rmse_deg=float(np.sqrt(np.mean(selected[:, 5]**2))),
                position_peak_error_deg=float(max(abs(selected[:, 5]))),
                drive_velocity_rmse_rad_s=float(np.sqrt(np.mean((selected[:, 7]-selected[:, 6])**2))),
                mean_drive_velocity_rad_s=float(np.mean(selected[:, 7])),
                mean_encoder_velocity_rad_s=float(np.radians(selected[-1, 4]-selected[0, 4])/
                                                       (selected[-1, 2]-selected[0, 2])),
                longest_same_code_ms=longest*1000,
                target_travel_during_longest_same_code_deg=target_during_longest,
                peak_estimated_torque_nm=float(max(abs(selected[:, 8]))),
                encoder_velocity_rms_rad_s=float(np.sqrt(np.mean(
                    velocity_from_position[intervals_ok]**2))) if intervals_ok.any() else None)
        results.append(dict(reference_rad_s=leg["reference_rad_s"], phases=phases))
    result = dict(joint=joint, samples=len(a), stages=results)
    if joint == 1:
        result["j1_samples"] = len(a)  # Preserve existing J1 consumers.
    return result


def execute(out, geometry, cruise_seconds=(2., 2.), *, operator_denied_wrist_contact=False, joint=1):
    from five_control import Board, idle_output_confirmed, gravity_output_confirmed
    from five_identify import REFS
    from five_impedance_test import drain_observation
    from usb_monitor import serial_port

    if type(joint) is not int or not 1 <= joint <= 5:
        raise ValueError("Joint must be 1..5")
    index = joint-1
    active = curve = None
    committing = owned = success = False
    rows, pending, seen, statuses = [], [], set(), []
    failure, handover = None, None
    with (out/"capture.jsonl").open("x", encoding="utf-8") as log:
        def note(**record):
            print(json.dumps(record, allow_nan=False), file=log, flush=True)

        def consume(sample):
            if active is None:
                pending.append(sample)
                return
            axis = sample["joints"][index]
            elapsed = ((axis["received_tick_ms"]-active["start_ms"]) & 0xffffffff)*.001
            if not 0 <= elapsed <= active["duration_ms"]*.001+.8 or axis["received_count"] in seen:
                return
            seen.add(axis["received_count"])
            q, v, acc = curve.sample(elapsed)
            raw = math.degrees(axis["position_rad"])
            reference_raw = active["origin_deg"][index]+math.degrees(REFS[index, 0])
            raw += 360*round((reference_raw-raw)/360)
            actual = raw-math.degrees(REFS[index, 0])
            rows.append([axis["received_tick_ms"], axis["received_count"], elapsed,
                float(q[index]), actual, float(q[index]-actual), float(v[index]),
                axis["velocity_rad_s"], axis["torque_nm"], float(acc[index])])

        def feedback(sample):
            note(stage="feedback", telemetry=sample)
            if committing:
                consume(sample)

        with serial_port("COM36") as port, ThreadPoolExecutor(max_workers=1) as pool:
            board = Board(port)
            board.on_feedback = feedback
            try:
                board.connect()
                initial = board.status()
                _, path = board.motion_query()
                if (not idle_output_confirmed(initial) or path["active"] or path["uploading"]):
                    raise RuntimeError("Existing healthy idle absent; no recovery or takeover")
                refs = [[board.scalar(f, j, op=15) for f in (1, 2, 3)] for j in range(1, 6)]
                if not np.allclose(refs, REFS, atol=2e-6, rtol=0):
                    raise ValueError("Live joint references differ")
                history = board.history()
                origin = np.array([x["reference_deg"] for x in history["joints"]])-np.degrees(REFS[:, 0])
                velocity = [x["velocity_rad_s"] for x in board.latest["joints"]]
                note(stage="initial", state=initial, history=history,
                     operator_confirmed_no_wrist_contact=operator_denied_wrist_contact,
                     whole_run_free_space_proven=False)
                job = pool.submit(prepare, origin, velocity, geometry, cruise_seconds, joint=joint)
                while not job.done():
                    board.pump()
                points, legs, checked = job.result()
                plan = dict(joint=joint, points=points, legs=legs, check=checked,
                    requested_cruise_seconds=list(cruise_seconds),
                    origin_deg=origin.tolist(), velocity_rad_s=velocity, checksum=trajectory_hash(points),
                    controller="ordinary reference G/dynamics/F/PD; NOT Speed PI; no added integral",
                    scoped_model_annotation=(
                        "user denies actual part0/part1 contact; other CAD checks retained"
                        if operator_denied_wrist_contact else "No operator contact exemption claimed"),
                    geometry_source=geometry.source, scoped_geometry_script_sha256=geometry.script_sha256,
                    firmware_sha256=IMAGE_SHA, native_library_sha256=sha(DEFAULT_NATIVE))
                save(out/"plan.json", plan)
                drain_observation(board)
                if not idle_output_confirmed(board.status()):
                    raise RuntimeError("Idle changed before upload; no commit")
                board.trajectory_upload(points)
                note(stage="upload_verified", checksum=plan["checksum"], count=len(points))
                drain_observation(board)
                committing = owned = True
                active = board.trajectory_start()
                curve = RuckigTrajectory(active["origin_deg"], points,
                    origin_velocity_rad_s=active["origin_velocity_rad_s"])
                if (active["checksum"] != plan["checksum"] or
                        active["duration_ms"] != curve.duration_ms or active["knot_ms"] != curve.knot_ms):
                    raise RuntimeError("Actual committed trajectory identity/timing differs")
                note(stage="committed", trajectory=active)
                print(f"J{joint} MOTION COMMITTED: "+str(active["duration_ms"])+" ms", flush=True)
                for sample in pending:
                    consume(sample)
                pending.clear()
                deadline = time.monotonic()+active["duration_ms"]*.001+3
                next_status = 0.
                while True:
                    board.pump()
                    if time.monotonic() >= next_status:
                        state = board.status()
                        statuses.append(state)
                        note(stage="status", state=state)
                        if (state["fault"] or state["limited"] or
                                any(state[k] != 31 for k in ("fresh", "enabled", "submitted")) or
                                state["phase"] not in ("MOTION", "POSITION")):
                            raise RuntimeError("Motion interrupted; no clear/enable/retry")
                        elapsed = (state["tick_ms"]-active["start_ms"]) & 0xffffffff
                        if elapsed >= active["duration_ms"]+500 and state["phase"] == "POSITION":
                            success = True
                            break
                        print(f"J{joint} elapsed_ms="+str(elapsed), flush=True)
                        next_status = time.monotonic()+.25
                    if time.monotonic() > deadline:
                        raise TimeoutError("Finite completion unconfirmed; no replay")
            except BaseException as error:
                failure = repr(error)
                note(stage="abort", error=failure)
            finally:
                committing = False
                if owned:
                    try:
                        board.rpc(7)  # Original cancel-to-G; never clears faults or disables.
                        handover = board.observe_transition(("MOTION", "POSITION", "DRAG"))
                        note(stage="gravity_handover", state=handover)
                        if not gravity_output_confirmed(handover):
                            raise RuntimeError("Healthy pure-G handover not confirmed")
                    except BaseException as error:
                        success = False
                        failure = (failure or "")+"; handover="+repr(error)
                port.dtr = False
        if active is not None:
            analysis = summarize(rows, active, legs, joint=joint)
        else:
            analysis = dict(failure="No motion committed")
        note(stage="end", success=success, failure=failure)
    with (out/f"tracking_j{joint}.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["source_tick_ms", "source_count", "elapsed_s", "reference_deg",
            "actual_software_deg", "error_deg", "reference_rad_s", "drive_rad_s",
            "drive_estimated_nm", "reference_rad_s2"])
        writer.writerows(rows)
    result = dict(joint=joint, success=success, failure=failure, active=active, gravity_handover=handover,
        analysis=analysis, hardware_motion_committed=active is not None,
        start_attempted=owned, no_enable_reset_clear_or_firmware_preset_write=True,
        reference_is_native_at_source_time_not_atomic_emitted_CAN=True,
        free_space_proven=False, operator_denied_wrist_contact=operator_denied_wrist_contact,
        script_sha256=sha(__file__), evidence_sha256={
            p.name: sha(p) for p in out.iterdir() if p.is_file()})
    save(out/"results.json", result)
    print(json.dumps({k: v for k, v in result.items() if k not in ("gravity_handover",)}, indent=2),
          flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--operator-confirmed-no-wrist-contact", action="store_true", required=True)
    parser.add_argument("--preflight", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--cruise-seconds", type=float, nargs=2, default=(2., 2.),
                        metavar=("LOW", "HIGH"), help="Uniform seconds per direction at .02/.08 rad/s")
    parser.add_argument("--user-statement", default="执行", help="Record the current explicit request")
    args = parser.parse_args()
    if not args.execute:
        parser.error("No default action; --execute is required for this bounded operator trial")
    make_points([0.]*5, args.cruise_seconds)  # Validate native time bounds before USB access.
    before = json.loads(args.preflight.read_text(encoding="utf-8"))
    if before["firmware_sha256"] != IMAGE_SHA or not before["healthy_existing_idle"]:
        raise ValueError("Verified fresh existing idle absent")
    if sha(args.preflight.parent/"running.bin") != IMAGE_SHA:
        raise ValueError("Preflight running image evidence differs")
    out = args.out.resolve()
    if not out.is_relative_to((ROOT/"build").resolve()):
        parser.error("Evidence must stay in code/build")
    out.mkdir(parents=True, exist_ok=False)
    save(out/"authorization.json", dict(
        user_statement=args.user_statement, prior_wrist_contact_confirmation="否，开始运动",
        operator_denied_actual_wrist_contact=True,
        scope="J1 finite low-speed ordinary-reference baseline only",
        whole_run_free_space_proven=False, preflight_sha256=sha(args.preflight),
        generated_utc=datetime.now(timezone.utc).isoformat()))
    with ScopedGeometry() as geometry:
        result = execute(out, geometry, args.cruise_seconds,
                         operator_denied_wrist_contact=args.operator_confirmed_no_wrist_contact)
    if not result["success"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
