"""Synthetic post-flash sequences only. Never opens hardware."""
import copy
from contextlib import nullcontext
import hashlib
from itertools import count
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch, call

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from five_control import Board, ReplyTimeout
import five_control
import deploy_j1_kd3 as deployer


def state(*, ready=False, fault=None):
    joints = [dict(fresh=ready or i != 2, state=1 if ready or i != 2 else None,
                   velocity_rad_s=0., received_count=10 if ready or i != 2 else 0)
              for i in range(5)]
    return dict(phase="DRAG" if ready else "DEGRADED", fresh=31 if ready else 27,
                enabled=31 if ready else 27, submitted=31 if ready else 0,
                limited=0, fault=(0 if ready else 1) if fault is None else fault,
                gravity_age_ms=1 if ready else None, telemetry=dict(joints=joints))


class PostFlashRecoveryTests(unittest.TestCase):
    def board(self, states):
        board = Board(Mock())
        board.status = Mock(side_effect=states)
        board.rpc = Mock(return_value=0x594c4a02)
        board.pump = Mock()
        return board

    def test_success_waits_for_real_feedback_then_ack_and_final_idle(self):
        missing, acquired, ready = state(), state(ready=True, fault=1), state(ready=True)
        acquired["phase"] = "DEGRADED"
        board = self.board([missing, missing, acquired, acquired, ready])
        result = board.recover_after_flash(authorized=True)
        self.assertEqual(result["outcome"], "recovered")
        self.assertEqual(board.rpc.call_args_list, [
            call(245), call(43, scope=3, value=0x4a335253)])
        self.assertEqual(result["final"], ready)
        with self.assertRaisesRegex(RuntimeError, "already attempted"):
            board.recover_after_flash(authorized=True)
        self.assertEqual(board.rpc.call_count, 2)

    def test_authorization_and_healthy_noop_do_not_touch_actuators(self):
        board = self.board([state(ready=True)])
        with self.assertRaisesRegex(RuntimeError, "not authorized"):
            board.recover_after_flash()
        board.status.assert_not_called()
        board.rpc.assert_not_called()
        result = board.recover_after_flash(authorized=True)
        self.assertEqual(result["outcome"], "already_ready")
        board.rpc.assert_not_called()

    def test_healthy_flags_without_real_j3_feedback_are_not_completion(self):
        for field, value in (("received_count", 0), ("fresh", False), ("state", 0)):
            current = state(ready=True)
            current["telemetry"]["joints"][2][field] = value
            with self.subTest(field=field):
                board = self.board([current])
                with self.assertRaisesRegex(RuntimeError, "original J3-only"):
                    board.recover_after_flash(authorized=True)
                board.rpc.assert_not_called()

    def test_query_polling_leaves_receive_time_for_a_fresh_telemetry_cohort(self):
        board = self.board([])
        board.status.side_effect = None
        board.status.return_value = state()
        stale_cohort = state(ready=True, fault=1)
        stale_cohort["telemetry"] = state()["telemetry"]
        def rpc(field, **kwargs):
            if field == 43:
                board.status.return_value = stale_cohort
            return 0x594c4a02
        board.rpc.side_effect = rpc
        board.pump.side_effect = lambda: setattr(board.status, "return_value", state(ready=True))
        clock = count(0., .001)
        with patch("five_control.time.monotonic", side_effect=lambda: next(clock)):
            result = board.recover_after_flash(authorized=True)
        self.assertEqual(result["outcome"], "recovered")
        self.assertTrue(board.pump.called)
        self.assertEqual([c.args[0] for c in board.rpc.call_args_list], [245, 43])

    def test_ineligible_conditions_never_send_even_the_legacy_request(self):
        # A previously failed capture is not permission for a new session to ACK.
        bad = [state(ready=True, fault=1)]
        for field, value in (("fresh", 26), ("enabled", 0), ("submitted", 27),
                             ("limited", 4), ("fault", 3), ("gravity_age_ms", 1),
                             ("phase", "MOTION")):
            changed = state()
            changed[field] = value
            bad.append(changed)
        for field, value in (("received_count", 1),):
            changed = state()
            changed["telemetry"]["joints"][2][field] = value
            bad.append(changed)
        for field, value in (("fresh", False), ("state", 0),
                             ("velocity_rad_s", .041), ("velocity_rad_s", float("nan"))):
            changed = state()
            changed["telemetry"]["joints"][0][field] = value
            bad.append(changed)
        for changed in bad:
            with self.subTest(state=changed):
                board = self.board([changed])
                with self.assertRaisesRegex(RuntimeError, "original J3-only"):
                    board.recover_after_flash(authorized=True)
                board.rpc.assert_not_called()

    def test_timeout_and_wrong_capability_never_ack_or_replay(self):
        board = self.board([state()])
        board.rpc.return_value = 0
        with self.assertRaises(ValueError):
            board.recover_after_flash(authorized=True)
        board.rpc.assert_called_once_with(245)
        board = self.board([])
        board.status.side_effect = None
        board.status.return_value = state()
        clock = count(0., .1)
        with patch("five_control.time.monotonic", side_effect=lambda: next(clock)):
            with self.assertRaises(TimeoutError):
                board.recover_after_flash(authorized=True)
        self.assertEqual(board.rpc.call_args_list, [call(245), call(43, scope=3, value=0x4a335253)])

    def test_new_fault_or_source_loss_aborts_without_ack(self):
        for changed in (state(fault=65), dict(state(), fresh=23), dict(state(), limited=1)):
            board = self.board([state(), changed])
            with self.assertRaisesRegex(RuntimeError, "condition lost"):
                board.recover_after_flash(authorized=True)
            self.assertEqual([c.args[0] for c in board.rpc.call_args_list], [245, 43])

    def test_lost_request_or_observation_reply_is_never_replayed(self):
        for fail_at in ("request", "observation"):
            board = self.board([state(), ReplyTimeout("synthetic observation loss")])
            def rpc(field, **kwargs):
                if field == 43 and fail_at == "request":
                    raise ReplyTimeout("synthetic unknown outcome")
                return 0x594c4a02
            board.rpc.side_effect = rpc
            with self.assertRaises(ReplyTimeout):
                board.recover_after_flash(authorized=True)
            self.assertEqual([c.args[0] for c in board.rpc.call_args_list], [245, 43])
            with self.assertRaises(RuntimeError):
                board.recover_after_flash(authorized=True)

    def test_missing_G_or_j3_count_cannot_be_substituted_by_rpc_acceptance(self):
        for field in ("G", "count", "fault"):
            current = state(ready=True)
            if field == "G":
                current["gravity_age_ms"] = None
            elif field == "count":
                current["telemetry"]["joints"][2]["received_count"] = 0
            else:
                current["fault"] = 1
            board = self.board([])
            board.status.side_effect = [state()] + [copy.deepcopy(current) for _ in range(20)]
            clock = count(0., .1)
            with patch("five_control.time.monotonic", side_effect=lambda: next(clock)):
                with self.assertRaises(TimeoutError):
                    board.recover_after_flash(authorized=True)
            self.assertEqual([c.args[0] for c in board.rpc.call_args_list], [245, 43])

    def test_cli_missing_j3_is_rejected_before_any_ack_write(self):
        board = self.board([state()])
        argv = ["five_control.py", "--port", "SYNTHETIC", "--seconds", "0", "acknowledge"]
        with patch.object(sys, "argv", argv), patch.object(five_control, "Board", return_value=board), \
                patch.object(five_control, "serial_port", return_value=nullcontext(Mock())):
            board.connect = Mock()
            with self.assertRaisesRegex(RuntimeError, "no ACK sent"):
                five_control.main()
        board.rpc.assert_not_called()

    def test_mcu_restart_during_the_same_session_never_replays_recovery(self):
        board = self.board([state(), state(ready=True, fault=1)])
        board.pump.side_effect = RuntimeError("MCU restarted; session invalid")
        with self.assertRaisesRegex(RuntimeError, "MCU restarted"):
            board.recover_after_flash(authorized=True)
        self.assertEqual([c.args[0] for c in board.rpc.call_args_list], [245, 43])


class DeploymentRecoveryTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        self.folder = root/"deployment01"
        self.folder.mkdir()
        self.image = root/"firmware.bin"
        self.image.write_bytes(b"synthetic image, not firmware")
        self.image.with_suffix(".elf").write_bytes(b"synthetic ELF")
        digest = hashlib.sha256(self.image.read_bytes()).hexdigest()
        for name in ("read_running.bin", "writeback.bin"):
            (self.folder/name).write_bytes(self.image.read_bytes())
        report = dict(firmware_sha256=digest, running_sha256=digest, writeback_sha256=digest,
                      elf_sha256=deployer.sha(self.image.with_suffix(".elf")),
                      board_uid="00420030-31345106-38373332")
        (self.folder/"result.json").write_text(json.dumps(report), encoding="utf-8")
        self.original_report = (self.folder/"result.json").read_bytes()
        self.board = Mock()
        self.board.stream.malformed = self.board.collector.incomplete = 0
        self.board.status.return_value = state(ready=True)
        self.board.recover_after_flash.return_value = dict(
            outcome="recovered", recovery_requests=1, host_acknowledge_requests=0, final=state(ready=True))
        original_print = print
        for context in (
                patch.multiple(deployer, OUT=self.folder, IMAGE=self.image, NEW_SHA=digest),
                patch.object(deployer, "Board", return_value=self.board),
                patch.object(deployer, "serial_port", return_value=nullcontext(Mock())),
                patch.object(deployer.time, "monotonic", side_effect=count(0., .01).__next__),
                patch("builtins.print", side_effect=lambda *args, **kwargs:
                    original_print(*args, **kwargs) if "file" in kwargs else None)):
            context.start()
            self.addCleanup(context.stop)

    def test_success_is_image_bound_and_record_blocks_second_usb_attempt(self):
        result = deployer.finish_recovery("SYNTHETIC")
        self.assertEqual(result["outcome"], "recovered")
        self.assertEqual((self.folder/"result.json").read_bytes(), self.original_report)
        self.assertEqual(result["capture_sha256"], deployer.sha(self.folder/"post_flash_recovery.jsonl"))
        self.assertTrue((self.folder/"post_flash_recovery_result.json").is_file())
        self.board.recover_after_flash.assert_called_once()
        with self.assertRaises(FileExistsError):
            deployer.finish_recovery("SYNTHETIC")
        deployer.serial_port.assert_called_once_with("SYNTHETIC")

    def test_failed_attempt_remains_recorded_and_is_never_resumed(self):
        self.board.recover_after_flash.side_effect = ReplyTimeout("synthetic unknown outcome")
        with self.assertRaises(ReplyTimeout):
            deployer.finish_recovery("SYNTHETIC")
        capture = self.folder/"post_flash_recovery.jsonl"
        recorded = capture.read_bytes()
        self.assertIn(b'"stage":"abort"', recorded)
        self.assertFalse((self.folder/"post_flash_recovery_result.json").exists())
        with self.assertRaises(FileExistsError):
            deployer.finish_recovery("SYNTHETIC")
        self.assertEqual(capture.read_bytes(), recorded)
        deployer.serial_port.assert_called_once()

    def test_steady_confirmation_requires_real_j3_feedback(self):
        current = state(ready=True)
        current["telemetry"]["joints"][2]["received_count"] = 0
        self.board.status.return_value = current
        with self.assertRaisesRegex(RuntimeError, "not sustained"):
            deployer.finish_recovery("SYNTHETIC")
        capture = self.folder/"post_flash_recovery.jsonl"
        self.assertIn(b'"stage":"abort"', capture.read_bytes())
        self.assertFalse((self.folder/"post_flash_recovery_result.json").exists())
        with self.assertRaises(FileExistsError):
            deployer.finish_recovery("SYNTHETIC")

    def test_wrong_running_image_stops_before_record_or_usb(self):
        (self.folder/"read_running.bin").write_bytes(b"different synthetic image")
        with self.assertRaisesRegex(ValueError, "binding absent"):
            deployer.finish_recovery("SYNTHETIC")
        deployer.serial_port.assert_not_called()
        self.assertFalse((self.folder/"post_flash_recovery.jsonl").exists())


if __name__ == "__main__":
    unittest.main()
