"""No hardware: full CSV fit, same MCU execution kernel, wide wire contract."""
from pathlib import Path
import csv
import hashlib
import io
import json
import struct
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from dm_serial import (TRAJ_ACK, TRAJ_WIDE_PROGRAM, TRAJ_WIDE_POINT,
                       PRESET_QUERY, PRESET_WIDE_PROGRAM, PRESET_WIDE_POINT,
                       PRESET_SAVE, PRESET_ACK, PRESET_STATE, encode, Parser)
from five_control import Board, decode_motion
from five_identify import REFS
from five_trajectory import RuckigTrajectory, normalize_points, pack_point, trajectory_hash
from lookaround_preset import VERSION, load_preset, provision, decode
from optimize_lookaround import read_source, verify, coefficients, evaluate

ROOT = Path(__file__).resolve().parents[1]
ORIGIN = np.array([129.85, 7.13, 8.38, 116.74, 4.29])


class SourceTests(unittest.TestCase):
    @staticmethod
    def source(position="position_offset_deg", moving=False):
        output = io.StringIO()
        fields = ["time_s"]+[f"J{j}_{name}" for j in range(1, 6) for name in
                            (position, "velocity_deg_s", "acceleration_deg_s2")]
        writer = csv.DictWriter(output, fields)
        writer.writeheader()
        for k in range(3):
            row = dict.fromkeys(fields, 0.)
            row["time_s"] = k*.5
            for j in range(1, 6):
                row[f"J{j}_{position}"] = j*k
                row[f"J{j}_velocity_deg_s"] = j if moving and k == 2 else 0.
            writer.writerow(row)
        return output.getvalue()

    def read(self, text, **options):
        with patch.object(Path, "open", return_value=io.StringIO(text)):
            return read_source("unused.csv", **options)

    def test_offset_and_absolute_columns_preserve_same_values_without_new_zero(self):
        offset = self.read(self.source())
        absolute = self.read(self.source("position_deg"))
        for a, b in zip(offset, absolute):
            np.testing.assert_array_equal(a, b)
        np.testing.assert_allclose(np.degrees(offset[1][-1]), [2, 4, 6, 8, 10])

    def test_moving_endpoints_need_opt_in_and_source_derivatives_are_not_overwritten(self):
        text = self.source(moving=True)
        with self.assertRaisesRegex(ValueError, "--fit-rest-endpoints"):
            self.read(text)
        source = self.read(text, fit_rest_endpoints=True)
        np.testing.assert_allclose(np.degrees(source[2][-1]), [1, 2, 3, 4, 5])

    def test_incomplete_or_ambiguous_position_columns_are_rejected(self):
        text = self.source()
        with self.assertRaisesRegex(ValueError, "one complete"):
            self.read(text.replace("J5_position_offset_deg", "unknown"))
        with self.assertRaisesRegex(ValueError, "one complete"):
            self.read(text.replace("time_s", "time_s,"+','.join(
                f"J{j}_position_deg" for j in range(1, 6)), 1))


class IdleMotionTests(unittest.TestCase):
    def test_shared_idle_is_full_duration_rest_fitted_and_native_equivalent(self):
        preset = ROOT/"config/idle_learned_16s.json"
        record = json.loads(preset.read_text(encoding="utf-8"))
        source = next(ROOT.parent.glob("*/learned-idle-zero-reference.csv"))
        self.assertEqual(record["source_sha256"], hashlib.sha256(source.read_bytes()).hexdigest())
        self.assertEqual(record["source_frames"], 481)
        self.assertEqual(record["endpoint_policy"], "fit-rest-q-preserved-v-a-j-zero")
        points, program = load_preset(preset)
        self.assertEqual((len(points), points[-1]["at_ms"]-points[0]["at_ms"]), (161, 16000))
        self.assertEqual((program["kind"], program["cycles"]), (2, 1))
        self.assertTrue(any(record["source_endpoint_velocity_deg_s"][-1]))
        for point in (points[0], points[-1]):
            self.assertEqual(point["velocity_rad_s"], [0.]*5)
            self.assertEqual(point["acceleration_rad_s2"], [0.]*5)
        original = read_source(source, fit_rest_endpoints=True)
        np.testing.assert_allclose(np.radians([p["position_deg"] for p in (points[0], points[-1])]),
                                   original[1][[0, -1]], atol=1e-9, rtol=0)
        curve = RuckigTrajectory(ORIGIN, points, program=program)
        times = np.array([p["at_ms"]-2 for p in points])*.001
        c = coefficients(np.radians([p["position_deg"] for p in points]),
                         np.array([p["velocity_rad_s"] for p in points]),
                         np.array([p["acceleration_rad_s2"] for p in points]), times)
        t = np.arange(16001)*.001
        actual = curve.sample(t+curve.knot_ms[0]*.001)
        for derivative in range(3):
            expected = evaluate(c, times, t, derivative)
            if derivative == 0:
                expected = np.degrees(expected)+ORIGIN-points[0]["position_deg"]
            np.testing.assert_allclose(actual[derivative], expected, atol=1e-7, rtol=0)
        result = verify(points, original)
        self.assertTrue(np.all(np.array(result["admission_v_a_j"]) <= curve.limits))
        self.assertLess(max(result["max_reference_error_deg"]), .60)


class OptimizedTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.points, cls.program = load_preset(ROOT/"config/idle_learned_16s.json")
        cls.curve = RuckigTrajectory(ORIGIN, cls.points, program=cls.program)
        cls.duration_ms = cls.points[-1]["at_ms"]-cls.points[0]["at_ms"]
        cls.end_offset = np.array(cls.points[-1]["position_deg"])-cls.points[0]["position_deg"]

    def test_verifier_uses_the_selected_native_limits_not_a_python_copy(self):
        source = (np.array([0., .5, 1.]), *(np.zeros((3, 5)) for _ in range(3)))
        points = [dict(at_ms=at, position_deg=[0.]*5,
                       velocity_rad_s=[0.]*5, acceleration_rad_s2=[0.]*5)
                  for at in (2, 1002)]
        selected = tuple((.1+i, 3.+i, 20.+i) for i in range(5))
        with patch("optimize_lookaround.motion_limits", return_value=selected) as read:
            result = verify(points, source, library="selected-native.dll")
        read.assert_called_once_with("selected-native.dll")
        self.assertEqual(result["limits_v_a_j"], [list(axis) for axis in selected])

    def test_full_reference_and_float32_continuous_bounds(self):
        source = read_source(next(ROOT.parent.glob("*/learned-idle-zero-reference.csv")),
                             fit_rest_endpoints=True)
        result = verify(self.points, source)
        self.assertEqual(len(self.points), 161)
        self.assertEqual(self.duration_ms, 16000)
        np.testing.assert_array_equal(result["limits_v_a_j"], self.curve.limits)
        self.assertTrue(np.all(np.array(result["admission_v_a_j"]) <= self.curve.limits))
        self.assertLess(max(result["max_interior_jerk_jump_rad_s3"]), .02)
        self.assertLess(max(result["max_reference_error_deg"]), .60)
        np.testing.assert_allclose(result["position_extent_deg"], result["source_extent_deg"],
                                   atol=.02)

    def test_same_native_qva_at_every_millisecond_and_preserved_small_motion(self):
        times = np.array([p["at_ms"]-2 for p in self.points])*.001
        q = np.radians([p["position_deg"] for p in self.points])
        v, a = [np.array([p[key] for p in self.points])
                for key in ("velocity_rad_s", "acceleration_rad_s2")]
        c = coefficients(q, v, a, times)
        t = np.arange(self.duration_ms+1)*.001
        offset = self.curve.knot_ms[0]*.001
        actual = self.curve.sample(t+offset)
        for d in range(3):
            expected = evaluate(c, times, t, d)
            if d == 0:
                expected = np.degrees(expected)+ORIGIN-self.points[0]["position_deg"]
            np.testing.assert_allclose(actual[d], expected, atol=1e-7, rtol=0)
        np.testing.assert_allclose(np.ptp(actual[0], axis=0),
                                   [7.33345149, .152072818, .423293613, 3.660059347, 2.165652407],
                                   atol=.02)

    def test_feedback_hold_restarts_not_action_clock_and_keeps_fixed_target(self):
        curve = RuckigTrajectory(ORIGIN, self.points, program=self.program)
        self.assertEqual(curve.tick(2, ORIGIN, [0]*5)["stage"], 3)
        disturbed = ORIGIN.copy()
        disturbed[0] += 3
        waiting = curve.tick(502, disturbed, [0]*5)
        self.assertEqual(waiting["stage"], 2)
        np.testing.assert_allclose(waiting["position_deg"], ORIGIN, atol=1e-6)
        self.assertEqual(curve.tick(802, ORIGIN, [0]*5)["stage"], 3)
        self.assertFalse(curve.tick(1800, ORIGIN, [0]*5)["timing_confirmed"])
        playing = curve.tick(1802, ORIGIN, [0]*5)
        finish_ms = 1802+self.duration_ms
        self.assertEqual((playing["stage"], playing["duration_ms"]), (4, finish_ms))
        self.assertEqual((curve.knot_ms[0], curve.knot_ms[-1]), (1802, finish_ms))
        np.testing.assert_allclose(curve.sample(finish_ms*.001)[0],
                                   ORIGIN+self.end_offset, atol=1e-6)
        self.assertFalse(curve.tick(finish_ms-2, ORIGIN, [0]*5)["finished"])
        self.assertTrue(curve.tick(finish_ms, ORIGIN, [0]*5)["finished"])

    def test_single_velocity_spikes_no_longer_reset_the_one_second_hold(self):
        curve = RuckigTrajectory(ORIGIN, self.points, program=self.program)
        for ms in range(2, 1003, 2):
            velocity = [0, 0, 0, .021978020668029785 if ms % 100 == 0 else 0, 0]
            state = curve.tick(ms, ORIGIN, velocity)
            self.assertEqual(state["timing_confirmed"], ms == 1002)
            np.testing.assert_allclose(state["position_deg"], ORIGIN, atol=1e-6)
        self.assertEqual(curve.knot_ms[0], 1002)

    def test_quantized_speed_noise_and_one_encoder_step_allow_play(self):
        # Synthetic 500Hz cadence at observed quantization levels; this is NOT
        # a reconstruction of the earlier ~100ms non-atomic SWD snapshots.
        levels = [.007326, .021978, .007326, .036630, .007326,
                  .007326, .021978, .007326, .051282, .007326]
        curve = RuckigTrajectory(ORIGIN, self.points, program=self.program)
        for ms in range(2, 2503, 2):
            k = ms//2
            velocity = [0, 0, (-1)**k*levels[k % 10],
                        (-1)**k*(.021978 if k % 4 == 0 else .007326),
                        (-1)**k*(.036630 if k % 8 == 0 else .007326)]
            position = ORIGIN.copy()
            position[4] += .02186*(k % 2)
            state = curve.tick(ms, position, velocity)
            if state["timing_confirmed"]:
                break
        self.assertTrue(state["timing_confirmed"])
        self.assertGreaterEqual(curve.knot_ms[0], 1002)
        self.assertLess(curve.knot_ms[0], 2502)

    def test_sustained_speed_and_reversals_cannot_cancel_to_false_rest(self):
        for axis in range(5):
            for reversing in (False, True):
                with self.subTest(axis=axis, reversing=reversing):
                    curve = RuckigTrajectory(ORIGIN, self.points, program=self.program)
                    for ms in range(2, 2003, 2):
                        velocity = [0]*5
                        velocity[axis] = .08*(-1 if reversing and ms % 4 == 0 else 1)
                        self.assertFalse(curve.tick(ms, ORIGIN, velocity)["timing_confirmed"])
                    # Decay after a real stop is intentional, not zero priming.
                    for ms in range(2004, 4005, 2):
                        state = curve.tick(ms, ORIGIN, [0]*5)
                        if state["timing_confirmed"]:
                            break
                    self.assertTrue(state["timing_confirmed"])
                    self.assertGreater(curve.knot_ms[0], 3002)

    def test_position_span_blocks_drift_even_if_reported_speed_is_zero(self):
        for axis in range(5):
            with self.subTest(axis=axis):
                curve = RuckigTrajectory(ORIGIN, self.points, program=self.program)
                for ms in range(2, 2503, 2):
                    position = ORIGIN.copy()
                    position[axis] += .0003*ms  # .3 deg/s; inside old 2deg target tolerance.
                    self.assertFalse(curve.tick(ms, position, [0]*5)["timing_confirmed"])
                for ms in range(2504, 4005, 2):
                    state = curve.tick(ms, position, [0]*5)
                self.assertTrue(state["timing_confirmed"])

    def test_position_disturbance_restarts_full_hold_and_keeps_fixed_target(self):
        curve = RuckigTrajectory(ORIGIN, self.points, program=self.program)
        for ms in range(2, 602, 2):
            self.assertFalse(curve.tick(ms, ORIGIN, [0]*5)["timing_confirmed"])
        position = ORIGIN.copy()
        position[2] += .2
        disturbed = curve.tick(602, position, [0]*5)
        self.assertEqual(disturbed["stage"], 2)
        np.testing.assert_allclose(disturbed["position_deg"], ORIGIN, atol=1e-6)
        for ms in range(604, 1605, 2):
            state = curve.tick(ms, position, [0]*5)
            self.assertEqual(state["timing_confirmed"], ms == 1604)

    def test_feedback_time_cannot_go_backwards_and_restart_clears_filter(self):
        curve = RuckigTrajectory(ORIGIN, self.points, program=self.program)
        curve.tick(2, ORIGIN, [.08]*5)
        curve.tick(4, ORIGIN, [.08]*5)
        with self.assertRaisesRegex(ValueError, "lifecycle"):
            curve.tick(3, ORIGIN, [0]*5)
        # New independently prepared state must not inherit a previous speed.
        fresh = RuckigTrajectory(ORIGIN, self.points, program=self.program)
        self.assertEqual(fresh.tick(2, ORIGIN, [0]*5)["stage"], 3)
        self.assertTrue(fresh.tick(1002, ORIGIN, [0]*5)["timing_confirmed"])

    def test_moving_reset_captures_velocity_and_whole_envelope_including_first(self):
        low = np.degrees(REFS[:, 1]-REFS[:, 0])
        high = np.degrees(REFS[:, 2]-REFS[:, 0])
        origin = high-2
        origin[1], origin[2] = 10., 15.  # Keep J2/J3 in collision-free posture while testing J1/J4 envelope shift.
        velocity = [.05, -.02, .01, -.01, 0]
        curve = RuckigTrajectory(origin, self.points, program=self.program,
                                 origin_velocity_rad_s=velocity)
        np.testing.assert_allclose(curve.sample(0)[1], velocity, atol=1e-8)
        q, _, _ = curve.sample(np.arange(curve.duration_ms+1)*.001)
        self.assertTrue(np.all(q >= low-1e-5))
        self.assertTrue(np.all(q <= high+1e-5))
        qbody, _, _ = curve.sample((curve.knot_ms[0]+np.arange(self.duration_ms+1))*.001)
        self.assertTrue(np.all(qbody >= low+1-1e-5))
        self.assertTrue(np.all(qbody <= high-1+1e-5))
        self.assertLess(qbody[0, 0], origin[0]-1)  # First point also moved.
        np.testing.assert_allclose(qbody[-1], qbody[0]+self.end_offset, atol=1e-5)

    def test_hidden_jerk_or_bad_seams_rejected_before_start(self):
        for delta in (1., .0001):
            # Same endpoint q/v/a does not prove a valid continuous jerk.
            points = [dict(p) for p in self.points]
            points[1] = dict(points[1], position_deg=list(points[1]["position_deg"]))
            points[1]["position_deg"][0] += delta
            with self.assertRaisesRegex(ValueError, "infeasible"):
                RuckigTrajectory(ORIGIN, points, program=self.program)

    def test_512_native_nodes_without_enlarging_legacy_planner(self):
        points = normalize_points([dict(at_ms=2+20*k, position_deg=[0]*5,
            velocity_rad_s=[0]*5, acceleration_rad_s2=[0]*5) for k in range(512)])
        curve = RuckigTrajectory(ORIGIN, points, program=self.program)
        self.assertEqual(len(curve.knot_ms), 512)
        with self.assertRaisesRegex(ValueError, "32-point"):
            RuckigTrajectory(ORIGIN, points)
        with self.assertRaises(ValueError):
            normalize_points(points+[dict(points[-1], at_ms=12000)])

    def test_wide_upload_and_storage_never_start_or_enable(self):
        points = normalize_points([dict(at_ms=2+20*k, position_deg=[0]*5,
            velocity_rad_s=[0]*5, acceleration_rad_s2=[0]*5) for k in range(512)])
        checksum = trajectory_hash(points, self.program)
        for storage in (False, True):
            board = Board(Mock())
            board.latest, board.at, board.motion_bundle = {"tick_ms": 1000}, float("inf"), True
            board.rpc = Mock(return_value=VERSION)
            staged = 0
            saved = False
            def exchange(kind, payload, expected, prefix):
                nonlocal staged, saved
                if kind in (TRAJ_WIDE_PROGRAM, PRESET_WIDE_PROGRAM):
                    self.assertEqual(struct.unpack_from("<H", payload, 16)[0], 512)
                elif kind in (TRAJ_WIDE_POINT, PRESET_WIDE_POINT):
                    self.assertEqual(struct.unpack_from("<IH", payload, 16), (1, staged))
                    self.assertEqual(payload[22:], pack_point(points[staged]))
                    staged += 1
                elif kind == PRESET_SAVE:
                    saved = True
                else:
                    self.assertEqual(kind, PRESET_QUERY)
                if storage:
                    self.assertIn(expected, (PRESET_ACK, PRESET_STATE))
                    flags = (3 if saved else 5) | ((staged >> 8) << 8) | (2 << 10)
                    if saved:
                        flags |= 2 << 12
                    return prefix+struct.pack("<4B6I", 0, staged & 255, 0, 0, flags,
                        2 if saved else 1, checksum if saved else 0, checksum, 1, 0)
                self.assertEqual(expected, TRAJ_ACK)
                flags = 1 | ((staged >> 8) << 2) | (2 << 4)
                return prefix+struct.pack("<4B2I", 0, staged & 255, 0, flags, 1, checksum)
            board.exchange = Mock(side_effect=exchange)
            if storage:
                self.assertEqual(provision(board, points, self.program)["count"], 512)
            else:
                board.trajectory_upload(points, self.program)
                self.assertEqual(board._trajectory_plan, (1, checksum))
            self.assertEqual(staged, 512)
            sent = [c.args[0] for c in board.exchange.call_args_list]
            self.assertTrue(set(sent) <= {TRAJ_WIDE_PROGRAM, TRAJ_WIDE_POINT,
                PRESET_WIDE_PROGRAM, PRESET_WIDE_POINT, PRESET_SAVE, PRESET_QUERY})
            self.assertEqual([c.args for c in board.rpc.call_args_list], [(246,)] if storage else [])

    def test_wide_status_and_fragmented_wire(self):
        payload = bytearray(244)
        payload[12:24] = bytes([0, 2, 31, 31, 31, 0, 2 | (2 << 2) | (2 << 4),
                               0, 0, 2, 1, 4])
        _, status = decode_motion(payload)
        self.assertEqual((status["count"], status["expected"]), (512, 512))
        self.assertEqual(len(status["knot_ms"]), 32)
        self.assertTrue(status["knot_ms_truncated"])
        frame = encode(TRAJ_WIDE_POINT, bytes(86))
        parser = Parser()
        self.assertEqual(parser.feed(frame[:64]), [])
        self.assertEqual(parser.feed(frame[64:]), [(TRAJ_WIDE_POINT, bytes(86))])
        reply = bytearray(40)
        struct.pack_into("<I", reply, 16, 3 | 2 << 8 | 2 << 10 | 2 << 12)
        self.assertEqual(decode(reply)["count"], 512)

    def test_adaptive_fit_preserves_music_body_and_bounds(self):
        from optimize_lookaround import optimize
        source_path = next(ROOT.parent.glob("*/learned-music-zero-reference.csv"))
        record = optimize(source_path, fit_rest_endpoints=True)
        self.assertEqual(record["jerk_weight"], "adaptive")
        rep = record["validation"]
        self.assertTrue(np.all(np.array(rep["admission_v_a_j"]) <= np.array(rep["limits_v_a_j"])))
        self.assertLessEqual(max(rep["max_interior_jerk_jump_rad_s3"]), .02)
        self.assertTrue(all(v > .06 for v in np.array(rep["peak_v_a_j"])[:, 0]))
        t, q, _, _ = read_source(source_path, fit_rest_endpoints=True)
        pts = record["points"]
        times = np.array([p["at_ms"]-2 for p in pts])*.001
        c = coefficients(np.radians([p["position_deg"] for p in pts]),
                         np.array([p["velocity_rad_s"] for p in pts]),
                         np.array([p["acceleration_rad_s2"] for p in pts]), times)
        body = (t > 1.) & (t < 23.)
        rms_deg = np.sqrt(np.mean((np.degrees(evaluate(c, times, t[body], 0)-q[body]))**2, axis=0))
        self.assertTrue(np.all(rms_deg < .20), f"Unexpected body RMS deg: {rms_deg}")


if __name__ == "__main__":
    unittest.main()
