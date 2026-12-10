"""Frozen F7 -> CSV-settle update; default offline only, never enables/starts.

Reuses the reviewed backup/verify/reset/readback transaction. External presets
are read and compared, never provisioned. Only the known stuck RESET hold may
be ended through the existing explicit gravity handover before flashing.
"""
import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import time

import numpy as np

import deploy_optimized_lookaround as base
from five_control import Board, gravity_output_confirmed
from five_trajectory import RuckigTrajectory, pack_point, pack_program, trajectory_hash
from lookaround_preset import load_preset, read_region
from usb_monitor import serial_port

ROOT = base.ROOT
DEFAULT = base.DEFAULT  # Frozen, retired historical input; never choose another clip.
BUILD = ROOT/"build/v12-csv-settle-arm-20261130"
IMAGE = BUILD/"ylamp_v12_five_axis.bin"
OLD = ROOT/"build/v12-csv-reset-arm-20261129/ylamp_v12_five_axis.bin"
NATIVE = ROOT/"build/v12-csv-settle-host-20261130/libfive_ruckig_native.dll"
OLD_NATIVE = ROOT/"build/v12-csv-reset-host-20261129/libfive_ruckig_native.dll"
OLD_ABI = ROOT/"build/v12-csv-reset-arm-20261129/purple_diag_02/binding.json"
OUT = BUILD/"deployment_04"
FROZEN = {
    IMAGE: "219d6ace3d965edeafea43feac1fdb3e0cecc03a93dcfab0b176f0791f6a5062",
    IMAGE.with_suffix(".elf"): "14c471587d553718f6c5f1da0fc8b643a802de22272e49c150ac1cb30f6684a6",
    OLD: "f7c8369412066b39993ace592b2a4e9f39b1178f425559774e43f38a8e54fa57",
    OLD.with_suffix(".elf"): "df9d7a92a1224f435e052d6637e497fa10024ae71832d9e1c1d31be17530145d",
    NATIVE: "1e71e11fe574e45e40454e19a19d610e2cba2f6bb311dff51c9ddd16c1912a2b",
    OLD_NATIVE: "800866424a47ee05294c597e417bf7f861842074e1e350c174117e6fda9e7af1",
    OLD_ABI: "0c63fae664f7fe0dfaaf916d8b9527f204e27cf406ffb54a45e7e274eb84c33d",
    DEFAULT: "838997093e92c910a75064c970dd7fbea24098f300036936cf2c0cac5a3aa737"}


def note(name, value):
    with (OUT/name).open("x", encoding="utf-8") as file:
        json.dump(value, file, indent=2, allow_nan=False)
        file.write("\n")


def reference_identity(points, program):
    """No changed path => retain previous finite CAD audit, not a new CAD run."""
    origin = np.array([129.85, 7.13, 8.38, 116.74, 4.29])
    samples = 0
    for k in range(16):
        pose = origin+np.array([k-8, .05*k, -.1*k, .2*k, -.05*k])
        velocity = np.array([.03, -.02, .01, -.01, .005]) if k % 2 else np.zeros(5)
        old = RuckigTrajectory(pose, points, library=OLD_NATIVE, program=program,
                               origin_velocity_rad_s=velocity)
        new = RuckigTrajectory(pose, points, library=NATIVE, program=program,
                               origin_velocity_rad_s=velocity)
        if old.duration_ms != new.duration_ms or old.knot_ms != new.knot_ms:
            raise ValueError("Nominal RESET/body timing changed")
        times = np.unique(np.r_[np.linspace(0, old.knot_ms[0], 101),
                                     old.knot_ms[0]+np.arange(0, 14001, 2)])*.001
        for a, b in zip(old.sample(times), new.sample(times)):
            if not np.array_equal(a, b):
                raise ValueError("RESET / HOLD / body q/v/a changed")
        samples += len(times)
    return dict(poses=16, reference_samples=samples, qva_exactly_equal=True,
                new_CAD_run=False, previous_finite_CAD_remains_limited=True)


def replay_noise(snapshots, points, program):
    """Real received source-timed v and position increments, no motor commands.

    Pose translated to a fixed legal test anchor: tests this completion
    observer only, not the previous motion's target/physical tracking.
    """
    origin = np.array([129.85, 7.13, 8.38, 116.74, 4.29])
    first = snapshots[0]
    initial = np.array([j["position_rad"] for j in first["joints"]])
    curve = RuckigTrajectory(origin, points, program=program)
    played_at = None
    for snapshot in snapshots:
        joints = snapshot["joints"]
        if len(joints) != 5 or not all(j["fresh"] and j["state"] == 1 for j in joints):
            raise ValueError("Passive noise record contains missing/disabled/stale feedback")
        elapsed = (snapshot["tick_ms"]-first["tick_ms"]) & 0xffffffff
        if elapsed > 10000:
            raise ValueError("Passive source clock changed")
        position = origin+np.degrees(np.array([j["position_rad"] for j in joints])-initial)
        velocity = [j["velocity_rad_s"] for j in joints]
        result = curve.tick(2+elapsed, position, velocity)
        if result["timing_confirmed"]:
            played_at = curve.knot_ms[0]
            break
    if played_at is None:
        raise ValueError("Actual passive noise did not qualify in the offline completion replay; no flash")
    return dict(snapshots=len(snapshots), source_span_ms=(
        snapshots[-1]["tick_ms"]-first["tick_ms"]) & 0xffffffff,
        offline_play_at_ms=played_at, pose_translated=True, hardware_motion_sent=False)


def main():
    global OUT
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--execute", action="store_true")
    cli.add_argument("--clock-only", action="store_true",
                     help="Read-only source-clock audit; never sends G or flashes")
    args = cli.parse_args()
    if not DEFAULT.is_file():
        cli.error("The old 14s action was removed; this historical deployment entry is retired")
    if args.clock_only:
        OUT = BUILD/"clock_audit_01"
    for path, expected in FROZEN.items():
        if base.sha(path) != expected:
            raise ValueError("Frozen file differs: "+str(path))
    subprocess.run([sys.executable, "-B", str(ROOT/"tools/check_v12_image.py"),
        str(IMAGE.with_suffix(".elf")), str(IMAGE),
        "--objdump", str(base.GCC/"arm-none-eabi-objdump.exe"),
        "--objcopy", str(base.GCC/"arm-none-eabi-objcopy.exe"),
        "--velocity-loop", "--manual-drag", "--continuous-trajectory",
        "--active-friction", "--lookaround", "--common-progress",
        "--optimized-lookaround"], check=True)
    base.BUILD, base.OLD, base.IMAGE = BUILD, OLD, IMAGE
    offsets = base.layout()
    old, new = base.symbols(OLD.with_suffix(".elf")), base.symbols(IMAGE.with_suffix(".elf"))
    abi = json.loads(OLD_ABI.read_text(encoding="utf-8"))
    if (abi["elf_sha256"] != FROZEN[OLD.with_suffix(".elf")] or
        abi["firmware_sha256"] != FROZEN[OLD] or
        tuple(abi["symbols"]["c"]) != old["c"] or
        tuple(abi["symbols"]["trajectory"]) != old["trajectory"] or
        abi["c"]["size"] != old["c"][1] or abi["cpp"]["state_size"] != old["trajectory"][1]):
        raise ValueError("Original locally compiled ABI does not bind the exact F7 ELF")
    reset = old.pop("g_five_trajectory_csv_reset")
    a = OLD.read_bytes()[reset[0]-0x08000000:reset[0]-0x08000000+28]
    b = new["g_five_trajectory_csv_reset"][0]-0x08000000
    if a != IMAGE.read_bytes()[b:b+28]:
        raise ValueError("Original RESET speed/tolerances/hold changed")
    tables = base.unchanged_parameters(old, new, offsets)
    points, program = load_preset(DEFAULT)
    invariant = reference_identity(points, program)
    print(f"OFFLINE PASS: {len(tables)} original tables; original reset prefix; "
          f"{invariant['reference_samples']} identical q/v/a samples", flush=True)
    if not args.execute and not args.clock_only:
        print("No hardware access. --execute required.")
        return
    OUT.mkdir(exist_ok=False)
    note("offline.json", dict(parameter_tables=tables, offsets=offsets,
                              nominal_reference_identity=invariant))
    environment = dict(os.environ, VC_FOLDER=str(OUT), VC_IMAGE=str(IMAGE), VC_OLD=str(OLD),
        VC_SIZE=str(IMAGE.stat().st_size), VC_OLDSIZE=str(OLD.stat().st_size),
        VC_OLD_STATUS=hex(old["c"][0]+20), VC_STATUS=hex(new["c"][0]+20),
        VC_OLD_OWNER=hex(old["c"][0]), VC_OLD_OWNER_BYTES=str(old["c"][1]),
        VC_OLD_TRAJECTORY=hex(old["trajectory"][0]),
        VC_OLD_TRAJECTORY_BYTES=str(old["trajectory"][1]),
        VC_STATUS_SIZE=str(offsets["size"]), VC_STACK=hex(new["g_rtos_control_stack_free_words"][0]),
        VC_PRESET=hex(new["p"][0]), VC_POINTS=hex(new["p"][0]+32),
        VC_POINT_BYTES=str(64*len(points)), VC_PROGRAM=hex(new["p"][0]+32+512*64))

    def probe(action, markers):
        result = subprocess.run([str(base.OCD/"bin/openocd.exe"), "-s",
            str(base.OCD/"share/openocd/scripts"), "-f",
            str(ROOT/"tools/deploy_optimized_lookaround.tcl")],
            env=dict(environment, VC_ACTION=action), capture_output=True, text=True, timeout=110)
        text = result.stdout+result.stderr
        with (OUT/(action+".log")).open("x", encoding="utf-8") as file:
            file.write(text)
        print(text, flush=True)
        if result.returncode or any(x not in text for x in ("UID_OK", *markers)):
            raise RuntimeError(f"{action} failed; no automatic retry/reset/recovery")

    probe("before", ("BEFORE_READ_COMPLETE",))
    if base.sha(OUT/"before_running.bin") != FROZEN[OLD]:
        raise ValueError("Running image is not F7; no control or flash")
    note("before.json", base.status(OUT/"before_control.bin", offsets))
    snapshots = []
    with serial_port("COM36") as port:
        board = Board(port)
        board.on_feedback = snapshots.append
        end = time.monotonic()+3
        while time.monotonic() < end:
            board.pump()  # Passive telemetry only; no SESSION or RPC yet.
        if len(snapshots) < 500:
            raise ValueError("Insufficient passive feedback; no flash")
        note("passive_noise.json", snapshots)
        noise = replay_noise(snapshots, points, program)
        note("passive_replay.json", noise)
        board.on_feedback = None
        try:
            board.connect()
            control, path = board.motion_query()
            note("before_handover.json", dict(control=control, path=path))
            if control["phase"] == "MOTION":
                probe("wait", ("WAIT_READ_COMPLETE",))
                owner = (OUT/"wait_owner.bin").read_bytes()
                trajectory = (OUT/"wait_trajectory.bin").read_bytes()
                c, cpp = abi["c"], abi["cpp"]
                if len(owner) != old["c"][1] or len(trajectory) != old["trajectory"][1]:
                    raise ValueError("Incomplete old-owner state; no cancel or flash")
                def number(field):
                    return struct.unpack_from("<I", trajectory, cpp["state_"+field])[0]
                engine = cpp["state_engine"]
                local = dict(local=bool(owner[c["local_trajectory"]]),
                    moving=bool(owner[c["moving"]]), phase=owner[c["s"]],
                    active=bool(trajectory[cpp["state_active"]]), count=number("count"),
                    kind=number("program"), checksum=number("checksum"),
                    stage=trajectory[engine+cpp["csv_stage"]],
                    confirmed=bool(trajectory[engine+cpp["csv_confirmed"]]),
                    non_atomic_read=True, old_ELF_bound=True)
                note("local_wait.json", local)
                if (control["fault"] or control["fresh"] != 31 or control["enabled"] != 31 or
                    not local["local"] or not local["moving"] or local["phase"] != 2 or
                    not local["active"] or local["kind"] != 2 or
                    local["stage"] not in (2, 3) or local["confirmed"] or
                    local["count"] != 141 or local["checksum"] != trajectory_hash(points, program)):
                    raise ValueError("Not the reviewed stuck CSV wait; no cancel or flash")
                # SWD dumping is slower than USB telemetry. A host-fresh
                # buffered record need not carry a fresh MCU timestamp.
                # This read-only query's reply fences/drains that backlog;
                # do not relax or reuse the original 500ms write deadline.
                control, _ = board.motion_query()
                note("fresh_before_handover.json", control)
                if control["phase"] != "MOTION" or control["fault"]:
                    raise ValueError("Owner phase changed during inspection; no cancel or flash")
                clock = dict(query_tick_ms=control["tick_ms"],
                    telemetry_tick_before=board.latest["tick_ms"])
                deadline = time.monotonic()+.7
                while ((board.latest["tick_ms"]-control["tick_ms"]) & 0xffffffff) >= 0x80000000:
                    if time.monotonic() >= deadline:
                        raise ValueError("No source-fresh telemetry after SWD; no G or flash")
                    board.pump()
                clock["telemetry_tick_after"] = board.latest["tick_ms"]
                clock["host_age_ms"] = (time.monotonic()-board.at)*1000
                note("source_clock_fence.json", clock)
                if clock["host_age_ms"] >= 100:
                    raise ValueError("Source-fresh timestamp aged before handover; no G or flash")
                if args.clock_only:
                    print("READ-ONLY CLOCK AUDIT PASS: "+json.dumps(clock), flush=True)
                    return
                board.rpc(7)  # Once: existing normal G handover, no enable/disable.
                control = board.observe_transition(("MOTION",))
                note("gravity_handover.json", control)
                if not gravity_output_confirmed(control):
                    raise ValueError("Normal G handover unconfirmed; no retry or flash")
            elif control["phase"] in ("POSITION", "IMPEDANCE"):
                raise ValueError("Unexpected active mode; no cancel or flash")
            if args.clock_only:
                raise ValueError("Clock audit did not encounter the known local wait; no flash")
            legacy = read_region(board, legacy=True)
            region = read_region(board)
            for name, data in (("legacy_before_8KiB.bin", legacy),
                               ("preset_before_128KiB.bin", region)):
                with (OUT/name).open("xb") as file:
                    file.write(data)
        finally:
            port.dtr = False
    probe("write", ("BACKUP_VERIFIED", "OLD_IMAGE_VERIFIED", "WRITE_VERIFIED", "RESET_RUNNING"))
    backup = (OUT/"before_flash_1MiB.bin").read_bytes()
    if len(backup) != 0x100000 or hashlib.sha256(backup[:OLD.stat().st_size]).hexdigest() != FROZEN[OLD]:
        raise ValueError("Backup old prefix differs; no recovery")
    if base.sha(OUT/"writeback.bin") != FROZEN[IMAGE]:
        raise ValueError("Complete writeback differs; no recovery")
    probe("read", ("RUNNING_READ_COMPLETE",))
    if base.sha(OUT/"read_running.bin") != FROZEN[IMAGE]:
        raise ValueError("Complete running application differs")
    with serial_port("COM36") as port:
        board = Board(port)
        try:
            board.connect()
            for legacy_read, expected, name in (
                    (True, legacy, "legacy_after_8KiB.bin"),
                    (False, region, "preset_after_128KiB.bin")):
                after = read_region(board, legacy=legacy_read)
                with (OUT/name).open("xb") as file:
                    file.write(after)
                if after != expected:
                    raise ValueError("External preset partition changed")
        finally:
            port.dtr = False
    probe("final", ("RUNNING_READ_COMPLETE",))
    if base.sha(OUT/"final_running.bin") != FROZEN[IMAGE]:
        raise ValueError("Independent final running application differs")
    flags, sequence, checksum, _, errors, count, _, _ = struct.unpack(
        "<8I", (OUT/"preset_status.bin").read_bytes())
    if (not flags & 2 or flags & (8 | 16 | 64) or errors or count != 141 or sequence != 3 or
        checksum != trajectory_hash(points, program) or
        (OUT/"preset_points.bin").read_bytes() != b"".join(map(pack_point, points)) or
        (OUT/"preset_program.bin").read_bytes() != pack_program(program)):
        raise ValueError("Loaded MCU preset differs from preserved sequence 3")
    result = dict(at=datetime.now().astimezone().isoformat(), firmware_sha256=FROZEN[IMAGE],
        firmware_bytes=IMAGE.stat().st_size, old_sha256=FROZEN[OLD],
        backup_sha256=base.sha(OUT/"before_flash_1MiB.bin"),
        writeback_sha256=base.sha(OUT/"writeback.bin"),
        running_sha256=base.sha(OUT/"read_running.bin"),
        final_running_sha256=base.sha(OUT/"final_running.bin"),
        legacy_preserved_sha256=hashlib.sha256(legacy).hexdigest(),
        optimized_partition_preserved_sha256=hashlib.sha256(region).hexdigest(),
        parameter_tables=tables, nominal_reference_identity=invariant, passive_noise_replay=noise,
        final_control=base.status(OUT/"final_control.bin", offsets),
        stack_free_words=struct.unpack("<I", (OUT/"final_stack.bin").read_bytes())[0],
        target_uid="00420030-31345106-38373332", necessary_resets=1,
        support_or_OFF_independently_confirmed=False, new_motor_enable_or_START_sent=False,
        external_flash_write_sent=False, recovery_ACK_cold_or_read_j3_sent=False)
    note("result.json", result)
    print(json.dumps(result, indent=2, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
