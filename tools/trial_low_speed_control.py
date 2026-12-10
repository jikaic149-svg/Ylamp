"""Isolated low-speed integral experiment; NEVER sends hardware commands.

Uses the existing MuJoCo/native-C bench and the unchanged 16-second fitted
idle reference. Candidate settings below are experiments, not firmware config.
Run: python -B tools/trial_low_speed_control.py --output build/NEW_TRIAL_DIRECTORY
"""
from __future__ import annotations

import argparse
import ctypes as ct
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PRESET = ROOT / "config/idle_learned_16s.json"
ORIGIN = np.array([129.85, 7.13, 8.38, 116.74, 4.29])


class LowSpeedIntegral:
    """One bounded OUTPUT state, no hidden accumulator behind saturation.

    All settings are caller-owned SI values. Reference speed prevents a stuck
    high-speed command from being mistaken for a normal low-speed request.
    This prototype does NOT implement or change the MCU mode lifecycle.
    """
    def __init__(self, ki, caps, torque_caps, half_position_code,
                 speed_band=(.02, .06), release_s=.25, slew_time_s=.4):
        values = [np.asarray(x, dtype=float) for x in
                  (ki, caps, torque_caps, half_position_code)]
        if any(x.shape != (5,) or not np.isfinite(x).all() for x in values):
            raise ValueError("Expected five finite per-axis settings")
        if (np.any(values[0] < 0) or np.any(values[1] < 0) or
                np.any(values[2] <= 0) or np.any(values[3] < 0) or
                np.any(values[1] > values[2]) or
                not all(map(math.isfinite, (*speed_band, release_s, slew_time_s))) or
                not 0 <= speed_band[0] < speed_band[1] or
                release_s <= 0 or slew_time_s <= 0):
            raise ValueError("Invalid trial limits")
        self.ki, self.caps, self.torque_caps, self.deadband = [x.copy() for x in values]
        self.speed_band = speed_band
        self.release_s = release_s
        self.slew = self.caps / slew_time_s
        self.bias = np.zeros(5)

    def reset(self):
        """Only for an inactive/new experiment, never a live bumpless transfer."""
        self.bias.fill(0)

    def step(self, error, reference_velocity, measured_velocity, baseline_torque, dt):
        inputs = [np.asarray(x, dtype=float) for x in
                  (error, reference_velocity, measured_velocity, baseline_torque)]
        if (any(x.shape != (5,) or not np.isfinite(x).all() for x in inputs) or
                not math.isfinite(dt) or not 0 < dt <= .02):
            raise ValueError("Invalid trial observation/time step")
        error, ref, velocity, base = inputs
        if np.any(abs(base) > self.torque_caps):
            raise ValueError("Original total-torque budget rejects baseline")
        lo, hi = self.speed_band
        phase = np.clip((hi-np.maximum(abs(ref), abs(velocity)))/(hi-lo), 0, 1)
        weight = phase**3 * (10 + phase*(-15 + 6*phase))
        effective_error = np.sign(error)*np.maximum(abs(error)-self.deadband, 0)
        target = (self.bias + weight*self.ki*effective_error*dt -
                  (1-weight)*self.bias*min(dt/self.release_s, 1))
        lower = np.maximum(-self.caps, -self.torque_caps-base)
        upper = np.minimum(self.caps, self.torque_caps-base)
        target = np.clip(target, lower, upper)
        candidate = self.bias + np.clip(target-self.bias, -self.slew*dt, self.slew*dt)
        # Never clip the baseline or jump a stored bias to hide infeasibility.
        if np.any(abs(base+candidate) > self.torque_caps+1e-12):
            raise ValueError("Budget and continuous residual output are incompatible")
        self.bias = candidate
        return candidate.copy()


def run_case(native, info, reference, scenario, ki_ratio, *, dt=.002, elapsed_offset_s=0.):
    import export_mujoco_identified as ex
    from reproduce_mujoco_stutter import XML, vector

    dll, model = ex.load_native(XML)
    data = dll.mj_makeData(model)
    name = "PD" if ki_ratio == 0 else f"PD_I{ki_ratio:g}"
    result = dict(controller=name, ki_over_kp_per_s=ki_ratio, scenario=scenario,
                  whole_trajectory_elapsed_offset_s=elapsed_offset_s,
                  complete=False, failure=None)
    rows = []
    try:
        if not native.ys_setup(model, dt, 0, 0):
            raise ValueError("Unexpected model layout")
        t, qr, vr, ar = reference
        cad = np.radians(info[:, 4])
        q0 = np.radians(qr[0])+cad
        dll.mj_setState(model, data, vector(q0), 2)
        dll.mj_setState(model, data, vector(vr[0]), 4)
        dll.mj_forward(model, data)
        integral = LowSpeedIntegral(info[:, 5]*ki_ratio, info[:, 7]*.1,
                                    info[:, 7], info[:, 0]/65535)
        read, command, wire = np.zeros(18), np.zeros(40), np.zeros(5)
        ctrl, history = np.zeros((5, 3)), []
        lagged = None
        delay = round(scenario.get("delay_ms", 0)*.001/dt)
        for k, seconds in enumerate(t):
            native.yi_read(model, data, vector(read))
            q, v = read[:5].copy(), read[5:10].copy()
            if not np.isfinite(read).all() or read[17]:
                raise ValueError("Invalid simulated state or MuJoCo warning")
            raw = q-cad+info[:, 3]
            if np.any(raw < info[:, 8]-.0004) or np.any(raw > info[:, 9]+.0004):
                raise ValueError("Simulated actual position outside recorded range")
            history.append((q, v))
            past_q, past_v = history[max(0, k-delay)]
            quantized = scenario.get("quantized", 1)
            if not native.ys_control(vector(past_q), vector(past_v), vector(qr[k]),
                    vector(vr[k]), vector(ar[k]), float(seconds+elapsed_offset_s),
                    quantized, 1, vector(command)):
                raise ValueError("Production C baseline rejected a sample")
            bias = integral.step(np.radians(qr[k]-command[20:25]), vr[k],
                                  command[25:30], command[5:10], dt)
            requested = command[5:10]+bias
            if not native.ys_encode_torque(vector(requested), vector(wire)):
                raise ValueError("Combined torque rejected by original C encoder/budget")
            if ki_ratio == 0 and quantized:
                np.testing.assert_array_equal(wire, command[:5])
            effort = wire.copy() if quantized else requested.copy()
            tau = scenario.get("torque_lag_ms", 0)*.001
            lagged = effort if lagged is None else lagged + (effort-lagged)*dt/(dt+tau)
            ctrl[:, 2] = lagged
            dll.mj_setState(model, data, vector(ctrl.ravel()), 64)
            rows.append(np.r_[seconds, np.degrees(q-cad), v, requested, wire, bias,
                              command[20:25]])
            if k+1 < len(t):
                if not native.ys_plant(model, data, scenario["dry_scale"], 1):
                    raise ValueError("Assumed friction/gravity plant failed")
                dll.mj_step(model, data)
        result["complete"] = True
    except (ValueError, RuntimeError, AssertionError) as error:
        result["failure"] = str(error)
    finally:
        dll.mj_deleteData(data)
        dll.mj_deleteModel(model)
    if rows:
        trace = np.array(rows)
        n = len(rows)
        error = qr[:n]-trace[:, 1:6]
        moving = abs(vr[:n]) > .0001
        stalled = abs(trace[:, 6:11]) < np.maximum(.00001, abs(vr[:n])*.1)
        encoder = trace[:, 26:31]
        longest, current = np.zeros(5), np.zeros(5)
        for k in range(1, n):
            current = np.where((encoder[k] == encoder[k-1]) & moving[k] & moving[k-1],
                               current+dt, 0)
            longest = np.maximum(longest, current)
        result.update(samples=n, body_seconds=float(trace[-1, 0]),
            rms_error_deg=np.sqrt(np.mean(error**2, axis=0)).tolist(),
            max_abs_error_deg=np.max(abs(error), axis=0).tolist(),
            peak_requested_nm=np.max(abs(trace[:, 11:16]), axis=0).tolist(),
            peak_wire_nm=np.max(abs(trace[:, 16:21]), axis=0).tolist(),
            peak_integral_nm=np.max(abs(trace[:, 21:26]), axis=0).tolist(),
            peak_integral_rate_nm_s=np.max(abs(np.diff(trace[:, 21:26], axis=0))/dt,
                                         axis=0).tolist() if n > 1 else [0]*5,
            longest_same_code_while_reference_moves_s=longest.tolist(),
            true_near_stall_fraction=[
                float(np.mean(stalled[moving[:, i], i])) if moving[:, i].any() else None
                for i in range(5)],
            maximum_requested_over_original_cap_ratio=float(
                np.max(abs(trace[:, 11:16])/info[:, 7])),
            # Compact evidence, not a generated plot or a simulated sensor capture.
            trace_100ms=trace[::max(1, round(.1/dt))].tolist())
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    out = args.output.resolve()
    if not out.is_relative_to((ROOT/"build").resolve()):
        parser.error("Experiment outputs must stay inside code/build")
    out.mkdir(parents=True, exist_ok=False)
    from reproduce_mujoco_stutter import build_native, SDK, GCC, vector, sha, XML, P
    from five_trajectory import RuckigTrajectory, DEFAULT_NATIVE
    from lookaround_preset import load_preset

    directories = [os.add_dll_directory(str(p)) for p in (SDK/"bin", GCC.parent)]
    try:
        start = time.monotonic()
        pinned = [ROOT/name for name in (
            "Mode/five_mit.c", "Mode/five_mit.h", "Mode/five_support.c",
            "Mode/five_support.h", "Model/five_dynamics.c", "Model/five_dynamics.h",
            "Model/five_workspace.c", "config/five_mit.c", "config/motor_config.c",
            "config/five_scene.inc", "config/five_coordinates.h",
            "config/joint_references.def", "Device/DM_Motor/Common/dm_motor.c",
            "tools/mujoco_stutter_native.c", "tools/mujoco_impedance_native.c")]
        pinned += [Path(__file__), PRESET, XML, DEFAULT_NATIVE]
        before = {str(p): sha(p) for p in pinned}
        native, library, sources = build_native(out)
        native.ys_encode_torque.argtypes = [P, P]
        native.ys_encode_torque.restype = ct.c_int
        info = np.zeros((5, 10))
        native.ys_info(vector(info))
        points, program = load_preset(PRESET)
        curve = RuckigTrajectory(ORIGIN, points, program=program)
        body_start = curve.knot_ms[0]*.001
        times = np.arange(8001)*.002
        qr, vr, ar = curve.sample(times+body_start)
        scenarios = [
            dict(name="no_dry_ideal_IO", dry_scale=0., quantized=0),
            dict(name="dry_half_quantized", dry_scale=.5),
            dict(name="dry_nominal_quantized", dry_scale=1.),
            dict(name="dry_stronger_delay_lag", dry_scale=1.2,
                 delay_ms=4, torque_lag_ms=5),
        ]
        cases = []
        for scenario in scenarios:
            for ratio in (0., .1, .3):
                result = run_case(native, info, (times, qr, vr, ar), scenario, ratio,
                                  elapsed_offset_s=body_start)
                cases.append(result)
                print(json.dumps({k: v for k, v in result.items() if k != "trace_100ms"}),
                      flush=True)
        tracked = [ROOT/name for name in sources]
        tracked += [Path(__file__), PRESET, XML, DEFAULT_NATIVE, library,
                    ROOT/"config/five_scene.inc", ROOT/"config/five_coordinates.h",
                    ROOT/"config/joint_references.def"]
        if any(sha(p) != expected for p, expected in before.items()):
            raise RuntimeError("Trial inputs changed during compilation/simulation")
        report = dict(schema="ylamp-low-speed-integral-trial-1", simulation_only=True,
            hardware_access=False, candidate_in_firmware=False, deployed=False,
            generated_utc=datetime.now(timezone.utc).isoformat(),
            sources={str(p): sha(p) for p in tracked},
            pinned_inputs_before_and_after_match=before,
            original_active_kp_kd_caps=info[:, 5:8].tolist(),
            trial=dict(ki_ratios_per_s=[.1, .3], integral_cap_fraction_of_active_budget=.1,
                low_speed_full_rad_s=.02, low_speed_zero_rad_s=.06,
                high_speed_release_s=.25, integral_full_scale_slew_s=.4,
                error_deadband="half a position feedback code; original PD unchanged",
                derivative_estimator_changed=False),
            reference=dict(preset=str(PRESET), origin_software_deg=ORIGIN.tolist(),
                body_start_ms=curve.knot_ms[0], body_seconds=16,
                control_elapsed_clock="whole trajectory; do not restart PD blend at body entry",
                native_dll_sha256=sha(DEFAULT_NATIVE),
                identical_reference_all_cases=True, reset_and_end_handover_simulated=False),
            trace_columns=["time_s"]+[f"{name}_J{i+1}" for name in
                ("true_q_deg", "true_v_rad_s", "requested_nm", "wire_nm",
                 "integral_nm", "encoder_q_deg") for i in range(5)],
            cases=cases, elapsed_seconds=time.monotonic()-start,
            limitations=[
                "Assumed static-friction threshold scales the adopted MOVING-F amplitude; not identified stiction.",
                "Matched gravity cancels accepted/nominal mismatch to isolate friction; not a physical G validation.",
                "Contacts disabled; no CAD clearance, cable, thermal, backlash or real current-loop validation.",
                "Ideal torque or labelled 5ms torque lag; nearest measurement rounding and 4ms delay are assumptions.",
                "Only existing fitted idle BODY; no KEY/reset, pure-G handover or firmware lifecycle integration.",
                "Original C PD/dynamics/F and original MIT encoding; trial integral is Python only.",
                "Trial thresholds/gains/caps are hypotheses, not accepted production settings.",
                "Any failed scenario stays failed; no automatic retuning or discarded failures.",
            ])
        with (out/"report.json").open("x", encoding="utf-8") as stream:
            json.dump(report, stream, indent=2, ensure_ascii=False, allow_nan=False)
            stream.write("\n")
        print("REPORT:", out/"report.json", flush=True)
    finally:
        for directory in directories:
            directory.close()


if __name__ == "__main__":
    main()
