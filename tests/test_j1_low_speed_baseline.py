"""Synthetic ABI/idle evidence checks. Never attaches a probe or USB port."""
from pathlib import Path
from concurrent.futures import Future
from contextlib import redirect_stdout
import io
import json
import math
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from j1_low_speed_baseline import decode_snapshots, IMAGE_SHA
from run_j1_low_speed_baseline import make_points, prepare, summarize
import run_j1_low_speed_baseline as trial


class PreflightDecodeTests(unittest.TestCase):
    def decode(self, *, phases=(1, 1, 1), submitted=(31, 0, 31),
               moving=False, fault=0, age=1, digest=IMAGE_SHA):
        fields = dict(
            phase=(0, "I"), fresh=(1, "B"), enabled=(2, "B"),
            submitted=(3, "B"), limited=(4, "B"), fault=(8, "I"),
            gravity_valid=(12, "?"), init=(13, "?"), moving=(14, "?"),
            at_target=(15, "?"), cold=(16, "I"), j3_read=(20, "I"),
            test_joint=(24, "I"), local_trajectory=(28, "?"))
        offsets = {k: x[0] for k, x in fields.items()}
        offsets.update(phase_size=1, feedback=32, feedback_size=12,
                       feedback_state=0, feedback_count=4, feedback_at=8)
        members = {k: ("fake."+k, x[1]) for k, x in fields.items()}
        captures = {}
        for i in range(3):
            raw = bytearray(96)
            raw[0:4] = bytes((phases[i], 31, 31, submitted[i]))
            struct.pack_into("<I", raw, 8, fault)
            raw[12:15] = bytes((1, 1, int(moving)))
            for axis in range(5):
                start = 32+12*axis
                raw[start] = 1
                struct.pack_into("<II", raw, start+4, 100+i, 5000-age)
            captures[f"control_{i}.bin"] = bytes(raw)
        text = "\n".join(f"TICK_{i}_0x1388" for i in range(3))
        with patch("j1_low_speed_baseline.sha", return_value=digest), \
                patch.object(Path, "read_bytes", lambda p: captures[p.name]):
            return decode_snapshots(Path("unused"), {"c": (0, 96)},
                                    members, offsets, text)

    def test_phase_width_is_not_combined_with_three_adjacent_mask_bytes(self):
        rows, ready = self.decode()
        self.assertEqual([row["phase"] for row in rows], [1, 1, 1])
        self.assertTrue(ready)

    def test_a_transient_submitted_zero_is_not_called_a_persistent_fault(self):
        rows, ready = self.decode(submitted=(31, 0, 31))
        self.assertTrue(ready)
        self.assertEqual(rows[1]["submitted"], 0)

    def test_all_incomplete_submissions_do_not_establish_healthy_output(self):
        _, ready = self.decode(submitted=(0, 0, 0))
        self.assertFalse(ready)

    def test_active_phase_or_owner_prevents_motion_readiness(self):
        self.assertFalse(self.decode(phases=(1, 2, 1))[1])
        self.assertFalse(self.decode(moving=True)[1])

    def test_fault_or_stale_feedback_prevents_readiness(self):
        self.assertFalse(self.decode(fault=32)[1])
        self.assertFalse(self.decode(age=101)[1])

    def test_existing_drag_can_be_observed_without_selecting_it(self):
        self.assertTrue(self.decode(phases=(7, 7, 7))[1])

    def test_wrong_firmware_is_rejected_before_raw_state_is_decoded(self):
        with self.assertRaisesRegex(ValueError, "RAM not decoded"):
            self.decode(digest="different")


class BaselinePlanTests(unittest.TestCase):
    origin = np.array([91.0778337, -10.5477792, 58.016665, 120.781459, -17.933645])

    def test_only_j1_has_test_travel_and_all_future_states_are_complete(self):
        points, legs = make_points(self.origin)
        self.assertEqual(len(points), 17)
        self.assertEqual([x["reference_rad_s"] for x in legs], [.02, -.02, .08, -.08])
        q = np.array([x["position_deg"] for x in points])
        np.testing.assert_array_equal(q[:, 1:], np.tile(q[0, 1:], (17, 1)))
        np.testing.assert_allclose(q[-1], self.origin, atol=1e-5, rtol=0)
        self.assertEqual(points[-1]["velocity_rad_s"], [0.]*5)
        self.assertEqual(points[-1]["acceleration_rad_s2"], [0.]*5)
        self.assertLess(float(np.ptp(q[:, 0])), 11.46)

    def test_native_core_is_uniform_in_both_directions_not_speed_pi(self):
        class NoCAD:
            def check(self, paths):
                return dict(unit_test_only=True, witness=None)
        for velocity in ([0.]*5, [-.002442, -.002442, -.007326, -.007326, -.021978]):
            _, legs, check = prepare(self.origin, velocity, NoCAD())
            self.assertEqual(check["duration_ms"], 14500)
            self.assertTrue(all(b-a == 2000 for a, b in
                                [leg["planned_cruise_ms"] for leg in legs]))
            self.assertLess(check["peak_velocity_rad_s"][0], .08001)

    def test_analysis_reports_target_moving_across_a_stationary_encoder(self):
        _, legs = make_points(self.origin)
        knots = [500, 1000, 3000, 3500, 4000, 4500, 6500, 7000, 7500,
                 8000, 10000, 10500, 11000, 11500, 13500, 14000, 14500]
        rows = []
        for k, t in enumerate(np.linspace(1., 3., 21)):
            qref = math.degrees(.02*(t-1))
            rows.append([int(t*1000), k, t, qref, 0., qref, .02, 0., .1, 0.])
        result = summarize(rows, dict(knot_ms=knots), legs)
        core = result["stages"][0]["phases"]["uniform"]
        self.assertAlmostEqual(core["longest_same_code_ms"], 2000)
        self.assertAlmostEqual(core["target_travel_during_longest_same_code_deg"],
                               math.degrees(.04))
        self.assertEqual(core["mean_encoder_velocity_rad_s"], 0)

    def test_longer_cores_increase_travel_without_increasing_speed(self):
        class NoCAD:
            def check(self, paths):
                return dict(unit_test_only=True, witness=None)
        points, legs, check = prepare(self.origin, [0.]*5, NoCAD(), (20., 12.))
        self.assertEqual(len(points), 17)
        self.assertEqual(check["duration_ms"], 70500)
        self.assertEqual([leg["planned_cruise_ms"][1]-leg["planned_cruise_ms"][0]
                          for leg in legs], [20000, 20000, 12000, 12000])
        self.assertLess(check["peak_velocity_rad_s"][0], .08001)
        q = np.array([point["position_deg"] for point in points])
        np.testing.assert_allclose(q[-1], self.origin, atol=1e-5, rtol=0)
        np.testing.assert_array_equal(q[:, 1:], np.tile(q[0, 1:], (17, 1)))
        self.assertAlmostEqual(float(np.ptp(q[:, 0])), math.degrees(.08*12.5), places=4)

    def test_invalid_or_out_of_native_horizon_durations_are_rejected(self):
        for seconds in ((1.,), (-1., 2.), (math.nan, 2.), (.001, 2.), (60., 60.)):
            with self.subTest(seconds=seconds), self.assertRaises(ValueError):
                make_points(self.origin, seconds)

    def test_other_joints_use_only_the_selected_reference_and_uniform_core(self):
        class NoCAD:
            def check(self, paths):
                return dict(unit_test_only=True, witness=None)
        for joint in range(2, 6):
            with self.subTest(joint=joint):
                points, legs, checked = prepare(self.origin, [0.]*5, NoCAD(), (6., 2.), joint=joint)
                self.assertEqual(checked["duration_ms"], 22500)
                q = np.array([p["position_deg"] for p in points])
                other = [i for i in range(5) if i != joint-1]
                np.testing.assert_array_equal(q[:, other], np.tile(q[0, other], (17, 1)))
                np.testing.assert_allclose(q[-1], self.origin, atol=1e-5, rtol=0)
                self.assertTrue(all(leg["planned_cruise_ms"][1]-leg["planned_cruise_ms"][0] ==
                                    (6000 if abs(leg["reference_rad_s"]) == .02 else 2000)
                                    for leg in legs))
        for joint in (0, 6, 1.5, True):
            with self.assertRaises(ValueError):
                make_points(self.origin, (6., 2.), joint=joint)


class ExecutionLifecycleTests(unittest.TestCase):
    """Exercise the real executor with no serial, probe, CAD process or motion."""
    def run_fake(self, failure=None, joint=1):
        from five_identify import REFS
        origin = BaselinePlanTests.origin.copy()
        points, legs = make_points(origin, joint=joint)
        curve = trial.RuckigTrajectory(origin, points)
        port = MagicMock()
        port.__enter__.return_value = port
        port.in_waiting = 0
        port.dtr = True

        class FakeBoard:
            def __init__(self):
                self.port = port
                self.latest = dict(joints=[dict(velocity_rad_s=0.) for _ in range(5)])
                self.elapsed = self.starts = self.uploads = 0
                self.active = False
                self.rpcs = []

            def connect(self):
                pass

            def status(self):
                phase = ("MOTION" if self.elapsed < curve.duration_ms else "POSITION"
                         ) if self.active else "IDLE"
                return dict(phase=phase, fresh=31, enabled=31, submitted=31,
                            fault=0, limited=0, gravity_age_ms=1,
                            tick_ms=10000+self.elapsed)

            def motion_query(self):
                return self.status(), dict(active=False, uploading=False)

            def scalar(self, field, joint, op):
                return float(REFS[joint-1, field-1])

            def history(self):
                return dict(joints=[dict(reference_deg=float(q+math.degrees(z)))
                                    for q, z in zip(origin, REFS[:, 0])])

            def trajectory_upload(self, uploaded):
                self.uploads += 1
                self.checksum = trial.trajectory_hash(uploaded)

            def trajectory_start(self):
                self.starts += 1
                self.active = True
                self.emit()  # Telemetry may arrive while START is awaiting its reply.
                if failure == "start":
                    raise TimeoutError("Synthetic unconfirmed START; no replay")
                return dict(stage=0, plan_id=54, start_id=72, checksum=self.checksum,
                            start_ms=10000, duration_ms=curve.duration_ms,
                            origin_deg=origin.tolist(), origin_velocity_rad_s=[0.]*5,
                            knot_ms=curve.knot_ms)

            def emit(self):
                q, v, _ = curve.sample(self.elapsed*.001)
                joints = [dict(received_tick_ms=10000+self.elapsed,
                               received_count=self.elapsed+1,
                               position_rad=float(math.radians(q[j])+REFS[j, 0]),
                               velocity_rad_s=float(v[j]), torque_nm=.1)
                          for j in range(5)]
                self.on_feedback(dict(joints=joints))

            def pump(self):
                if self.active:
                    if failure == "telemetry" and self.elapsed >= 100:
                        raise RuntimeError("Synthetic telemetry read failure")
                    self.elapsed += 50
                    self.emit()

            def rpc(self, op):
                self.rpcs.append(op)
                self.active = False

            def observe_transition(self, previous):
                return self.status()

        board = FakeBoard()
        pool = MagicMock()
        pool.__enter__.return_value = pool
        ready = Future()
        ready.set_result((points, legs, dict(unit_test_only=True)))
        pool.submit.return_value = ready
        clock = iter(np.arange(0., 100., .01))
        geometry = SimpleNamespace(source={"unit_test_only": True}, script_sha256="fake")
        with tempfile.TemporaryDirectory() as directory, \
                patch("five_control.Board", return_value=board), \
                patch("usb_monitor.serial_port", return_value=port), \
                patch.object(trial, "ThreadPoolExecutor", return_value=pool), \
                patch.object(trial, "time", SimpleNamespace(monotonic=lambda: next(clock))), \
                redirect_stdout(io.StringIO()):
            result = trial.execute(Path(directory), geometry, joint=joint)
            records = [json.loads(row) for row in
                       (Path(directory)/"capture.jsonl").read_text(encoding="utf-8").splitlines()]
            trace_path = Path(directory)/f"tracking_j{joint}.csv"
            if result["hardware_motion_committed"]:
                trace = np.loadtxt(trace_path, delimiter=",", skiprows=1, ndmin=2)
                self.assertGreater(len(trace), 0)
                np.testing.assert_allclose(trace[:, 4], curve.sample(trace[:, 2])[0][:, joint-1],
                                           atol=1e-10, rtol=0)
            else:
                self.assertEqual(len(trace_path.read_text(encoding="utf-8").splitlines()), 1)
        self.assertEqual((board.uploads, board.starts, board.rpcs), (1, 1, [7]))
        self.assertFalse(port.dtr)
        self.assertEqual(result["gravity_handover"]["phase"], "IDLE")
        self.assertEqual(result["gravity_handover"]["fault"], 0)
        self.assertFalse(result["operator_denied_wrist_contact"])
        return result, records

    def test_complete_lifecycle_preserves_nested_device_stage(self):
        result, records = self.run_fake()
        self.assertTrue(result["success"], result["failure"])
        self.assertGreater(result["analysis"]["j1_samples"], 100)
        committed = [row for row in records if row["stage"] == "committed"]
        self.assertEqual(len(committed), 1)
        self.assertEqual(committed[0]["trajectory"]["stage"], 0)
        self.assertEqual(committed[0]["trajectory"], result["active"])
        self.assertEqual(records[-1]["stage"], "end")

    def test_post_start_observation_error_cancels_once_without_replay(self):
        result, _ = self.run_fake("telemetry")
        self.assertFalse(result["success"])
        self.assertTrue(result["hardware_motion_committed"])
        self.assertIn("Synthetic telemetry read failure", result["failure"])

    def test_unconfirmed_start_is_not_replayed_and_still_hands_over(self):
        result, _ = self.run_fake("start")
        self.assertFalse(result["success"])
        self.assertTrue(result["start_attempted"])
        self.assertFalse(result["hardware_motion_committed"])
        self.assertIn("Synthetic unconfirmed START", result["failure"])

    def test_selected_other_joint_feedback_is_not_mislabelled_as_j1(self):
        for joint in range(2, 6):
            with self.subTest(joint=joint):
                result, _ = self.run_fake(joint=joint)
                self.assertTrue(result["success"])
                self.assertEqual(result["joint"], joint)
                self.assertEqual(result["analysis"]["joint"], joint)
                self.assertNotIn("j1_samples", result["analysis"])


if __name__ == "__main__":
    unittest.main()
