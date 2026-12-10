"""Frozen one-shot deployment. Default: offline checks only. Never enables/plays."""
import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import struct
import subprocess
import sys

from five_control import Board, PHASE
from five_trajectory import pack_point, pack_program, trajectory_hash
from lookaround_preset import VERSION, load_preset, read_region, provision, query, verify_region
from usb_monitor import serial_port

ROOT = Path(__file__).resolve().parents[1]
# Frozen historical input, not a live tool default. The user retired this clip.
DEFAULT = ROOT/"config/lookaround_optimized.json"
BUILD = ROOT/"build/v12-csv-reset-arm-20261129"
OLD = ROOT/"build/v12-common-progress-arm-20261127/ylamp_v12_five_axis.bin"
IMAGE = BUILD/"ylamp_v12_five_axis.bin"
EVIDENCE = BUILD/"deployment_03"
GCC = Path("D:/GCC/ARMGCC/10 2021.10/bin")
OCD = Path("D:/OpenOCD/openocd-custom-20260922")
FROZEN = {IMAGE: "f7c8369412066b39993ace592b2a4e9f39b1178f425559774e43f38a8e54fa57",
    IMAGE.with_suffix(".elf"): "df9d7a92a1224f435e052d6637e497fa10024ae71832d9e1c1d31be17530145d",
    OLD: "5a68fbc4ce969e2e6395fe0778bff4f4825ae1de161dbc92cdd3d1bced114495",
    OLD.with_suffix(".elf"): "6ddc5af8459d62e604e0d28c9d72dab50c6134908d7cab976527ad5b56b6cd4c",
    DEFAULT: "838997093e92c910a75064c970dd7fbea24098f300036936cf2c0cac5a3aa737"}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def note(name, data):
    with (EVIDENCE/name).open("x", encoding="utf-8") as output:
        json.dump(data, output, indent=2, allow_nan=False)
        output.write("\n")


def symbols(path):
    text = subprocess.check_output([str(GCC/"arm-none-eabi-objdump.exe"), "-t", str(path)],
                                   text=True, encoding="utf-8")
    result = {}
    for line in text.splitlines():
        m = re.match(r"^([\da-f]+)\s+[lg]\s+[OF]\s+(\S+)\s+([\da-f]+)\s+(\S+)$", line)
        if m:
            result[m[4]] = (int(m[1], 16), int(m[3], 16), m[2])
    return result


def layout(build=None, *, output_dir=None):
    """Target ABI offsets, not guessed from host ctypes or historical RAM."""
    build = BUILD if build is None else Path(build)
    fields = ["phase", "fresh", "enabled", "submitted", "limited", "fault",
              "gravity_valid", "reference_rad", "feedback"]
    expressions = ["sizeof(FiveControl_Status)"]+[
        f"offsetof(FiveControl_Status,{x})" for x in fields]+[
        "sizeof(DM_Motor_Feedback_t)", "offsetof(DM_Motor_Feedback_t,state)",
        "offsetof(DM_Motor_Feedback_t,received_count)",
        "sizeof(DM_Motor_Config_t)", "offsetof(DM_Motor_Config_t,bus)", "sizeof(FivePhase)"]
    ninja = (build/"build.ninja").read_text(encoding="utf-8")
    match = re.search(r"build CMakeFiles/ylamp_task.dir/Task/five_control.c.obj:.*?\n"
                      r"(.*?)(?=\n\n)", ninja, re.S)
    includes = re.search(r"  INCLUDES = (.*)", match[1])[1]
    flags = re.search(r"  FLAGS = (.*)", match[1])[1]
    defines = re.search(r"  DEFINES = (.*)", match[1])[1]
    src = '#include "five_control.h"\n#include <stddef.h>\n'
    src += "const unsigned offsets[]={"+",".join(expressions)+"};\n"
    folder = build if output_dir is None else Path(output_dir)
    obj, binary = folder/"deployment_layout.o", folder/"deployment_layout.bin"
    subprocess.run([str(GCC/"arm-none-eabi-gcc.exe"),
        *shlex.split(flags), *shlex.split(defines), *shlex.split(includes),
        "-x", "c", "-c", "-", "-o", str(obj)],
        input=src, text=True, check=True)
    subprocess.run([str(GCC/"arm-none-eabi-objcopy.exe"), "-O", "binary", "-j", ".rodata",
                    str(obj), str(binary)], check=True)
    values = struct.unpack("<"+"I"*len(expressions), binary.read_bytes())
    return dict(zip(["size"]+fields+["feedback_size", "motor_state", "motor_count",
                                  "config_size", "config_bus", "phase_size"], values))


def unchanged_parameters(old, new, offsets, *, old_image=None, image=None):
    before = Path(OLD if old_image is None else old_image).read_bytes()
    after = Path(IMAGE if image is None else image).read_bytes()
    names = []
    for name, (address, n, section) in old.items():
        if not name.startswith("g_") or section != ".rodata":
            continue
        a = bytearray(before[address-0x08000000:address-0x08000000+n])
        address2, size2, section2 = new[name]
        b = bytearray(after[address2-0x08000000:address2-0x08000000+size2])
        if name == "g_motor_can_config":
            for k in range(5):
                i = k*offsets["config_size"]+offsets["config_bus"]
                bus = "hfdcan2" if k < 2 else "hfdcan1"
                if struct.unpack_from("<I", a, i)[0] != old[bus][0] or (
                        struct.unpack_from("<I", b, i)[0] != new[bus][0]):
                    raise ValueError("CAN table pointer binding differs")
                a[i:i+4] = b[i:i+4] = bytes(4)
        if (n, section) != (size2, section2) or a != b:
            raise ValueError("Original physical/control parameter differs: "+name)
        names.append(name)
    if len(names) < 20:
        raise ValueError("Incomplete physical/control parameter comparison")
    return names


def status(path, offsets):
    data = path.read_bytes()
    if len(data) != offsets["size"]:
        raise ValueError("Incomplete ELF-bound status snapshot")
    phase = int.from_bytes(data[offsets["phase"]:offsets["phase"]+offsets["phase_size"]], "little")
    if phase >= len(PHASE) or phase == 6:
        raise ValueError("Unexpected phase in target ABI")
    out = dict(phase=PHASE[phase], fault=struct.unpack_from("<I", data, offsets["fault"])[0],
               gravity_valid=bool(data[offsets["gravity_valid"]]), non_atomic_snapshot=True)
    out.update({x: data[offsets[x]] for x in ("fresh", "enabled", "submitted", "limited")})
    out["reference_rad"] = list(struct.unpack_from("<5f", data, offsets["reference_rad"]))
    out["velocity_rad_s"] = [struct.unpack_from("<f", data, offsets["feedback"]+
        k*offsets["feedback_size"]+4)[0] for k in range(5)]
    out["motor_state"] = [data[offsets["feedback"]+k*offsets["feedback_size"]+
                              offsets["motor_state"]] for k in range(5)]
    out["received_count"] = [struct.unpack_from("<I", data, offsets["feedback"]+
        k*offsets["feedback_size"]+offsets["motor_count"])[0] for k in range(5)]
    return out


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--execute", action="store_true")
    args = cli.parse_args()
    if not DEFAULT.is_file():
        cli.error("The old 14s action was removed; this historical deployment entry is retired")
    for path, digest in FROZEN.items():
        if sha(path) != digest:
            raise ValueError("Frozen file identity differs: "+str(path))
    points, program = load_preset(DEFAULT)
    if len(points) != 141 or program["kind"] != 2 or points[-1]["at_ms"] != 14002:
        raise ValueError("Not the reviewed optimized full 14s preset")
    subprocess.run([sys.executable, "-B", str(ROOT/"tools/check_v12_image.py"),
        str(IMAGE.with_suffix(".elf")), str(IMAGE),
        "--objdump", str(GCC/"arm-none-eabi-objdump.exe"),
        "--objcopy", str(GCC/"arm-none-eabi-objcopy.exe"),
        "--velocity-loop", "--manual-drag", "--continuous-trajectory",
        "--active-friction", "--lookaround", "--common-progress", "--optimized-lookaround"], check=True)
    offsets = layout()
    old, new = symbols(OLD.with_suffix(".elf")), symbols(IMAGE.with_suffix(".elf"))
    tables = unchanged_parameters(old, new, offsets)
    # The two exact ELFs return c+20; fail closed if that implementation changes.
    for elf in (OLD.with_suffix(".elf"), IMAGE.with_suffix(".elf")):
        asm = subprocess.check_output([str(GCC/"arm-none-eabi-objdump.exe"), "-d",
            "--disassemble=FiveControl_StatusNow", str(elf)], text=True)
        if not re.search(r"adds\s+r0,\s*#20\b", asm):
            raise ValueError("Status function binding changed")
    audit = json.loads((BUILD/"audit_fixture_02.json").read_text(encoding="utf-8"))
    if (audit["firmware_sha256"] != sha(IMAGE) or audit["preset_sha256"] != sha(DEFAULT) or
            audit["native_library_sha256"] != sha(ROOT/"build/v12-csv-reset-host-20261129/libfive_ruckig_native.dll") or
            audit["count"] != 141 or audit["hardware_motion_sent"] or
            audit["nominal_CAD"]["witness"] or audit["entry_CAD"]["witness"]):
        raise ValueError("Finite audit is absent, stale or failed")
    print(f"OFFLINE PASS: {len(tables)} unchanged parameter tables; optimized preset "
          f"{len(points)} nodes/FNV {trajectory_hash(points, program):08X}", flush=True)
    if not args.execute:
        print("No hardware access. --execute required.")
        return
    EVIDENCE.mkdir(exist_ok=False)
    environment = dict(os.environ, VC_FOLDER=str(EVIDENCE), VC_IMAGE=str(IMAGE), VC_OLD=str(OLD),
        VC_SIZE=str(IMAGE.stat().st_size), VC_OLDSIZE=str(OLD.stat().st_size),
        VC_OLD_STATUS=hex(old["c"][0]+20), VC_STATUS=hex(new["c"][0]+20),
        VC_STATUS_SIZE=str(offsets["size"]), VC_STACK=hex(new["g_rtos_control_stack_free_words"][0]),
        VC_PRESET=hex(new["p"][0]), VC_POINTS=hex(new["p"][0]+32),
        VC_POINT_BYTES=str(64*len(points)), VC_PROGRAM=hex(new["p"][0]+32+512*64))
    def probe(action, markers):
        result = subprocess.run([str(OCD/"bin/openocd.exe"), "-s", str(OCD/"share/openocd/scripts"),
            "-f", str(ROOT/"tools/deploy_optimized_lookaround.tcl")],
            env=dict(environment, VC_ACTION=action), capture_output=True, text=True, timeout=110)
        text = result.stdout+result.stderr
        with (EVIDENCE/(action+".log")).open("x", encoding="utf-8") as output:
            output.write(text)
        print(text, flush=True)
        if result.returncode or any(x not in text for x in ("UID_OK", *markers)):
            raise RuntimeError(f"{action} failed; no automatic retry/reset/recovery")
    probe("before", ("BEFORE_READ_COMPLETE",))
    if sha(EVIDENCE/"before_running.bin") != FROZEN[OLD]:
        raise ValueError("Actual old image differs; no write")
    before = status(EVIDENCE/"before_control.bin", offsets)
    note("before.json", dict(control=before, offsets=offsets, parameter_tables=tables))
    if before["phase"] in ("MOTION", "POSITION", "IMPEDANCE"):
        raise ValueError("Active output mode; no cancellation or write")
    if before["fresh"] == 31 and before["enabled"] == 31:
        import numpy as np
        from five_identify import REFS
        origin = np.degrees(np.array(before["reference_rad"])-REFS[:, 0])
        subprocess.run([sys.executable, "-B", str(ROOT/"tools/audit_lookaround.py"),
            "--preset", str(DEFAULT), "--firmware", str(IMAGE), "--native",
            str(ROOT/"build/v12-csv-reset-host-20261129/libfive_ruckig_native.dll"),
            "--report", str(EVIDENCE/"audit_live_origin.json"), "--entry-cases", "0",
            "--origin", *map(str, origin), "--velocity", *map(str, before["velocity_rad_s"])], check=True)
    with serial_port("COM36") as port:
        board = Board(port)
        try:
            board.connect()
            if board.status()["phase"] in ("MOTION", "POSITION", "IMPEDANCE"):
                raise ValueError("Output mode changed; no write")
            legacy = read_region(board, legacy=True)
            with (EVIDENCE/"legacy_before_8KiB.bin").open("xb") as output:
                output.write(legacy)
        finally:
            port.dtr = False
    probe("write", ("BACKUP_VERIFIED", "OLD_IMAGE_VERIFIED", "WRITE_VERIFIED", "RESET_RUNNING"))
    backup = (EVIDENCE/"before_flash_1MiB.bin").read_bytes()
    if len(backup) != 0x100000 or hashlib.sha256(backup[:OLD.stat().st_size]).hexdigest() != FROZEN[OLD]:
        raise ValueError("Backup / old prefix mismatch; no further action")
    if sha(EVIDENCE/"writeback.bin") != FROZEN[IMAGE]:
        raise ValueError("Complete writeback mismatch; no recovery")
    probe("read", ("RUNNING_READ_COMPLETE",))
    if sha(EVIDENCE/"read_running.bin") != FROZEN[IMAGE]:
        raise ValueError("Complete running image mismatch")
    report = dict(at_local=datetime.now().astimezone().isoformat(), firmware_sha256=sha(IMAGE),
        elf_sha256=sha(IMAGE.with_suffix(".elf")), application_bytes=IMAGE.stat().st_size,
        old_sha256=sha(OLD), before_flash_sha256=hashlib.sha256(backup).hexdigest(),
        writeback_sha256=sha(EVIDENCE/"writeback.bin"), running_sha256=sha(EVIDENCE/"read_running.bin"),
        before_control=before, after_flash_control=status(EVIDENCE/"read_control.bin", offsets),
        unchanged_parameter_tables=tables, target_offsets=offsets,
        board_uid="00420030-31345106-38373332", necessary_resets=1,
        support_or_OFF_independently_confirmed=False, motor_recovery_or_motion_sent=False)
    note("firmware_result.json", report)
    with serial_port("COM36") as port:
        board = Board(port)
        try:
            board.connect()
            if board.rpc(246) != VERSION:
                raise ValueError("Wrong new storage capability")
            old_region = read_region(board, legacy=True)
            if old_region != legacy:
                raise ValueError("Legacy partition changed after flash")
            before_region = read_region(board)
            with (EVIDENCE/"preset_before_128KiB.bin").open("xb") as output:
                output.write(before_region)
            report["before_preset"] = query(board)
            saved = provision(board, points, program)
            after_region = read_region(board)
            with (EVIDENCE/"preset_after_128KiB.bin").open("xb") as output:
                output.write(after_region)
            report["preset"] = dict(saved=saved, slot=verify_region(after_region, points, saved, program),
                source_sha256=sha(DEFAULT), program=program,
                before_sha256=hashlib.sha256(before_region).hexdigest(),
                after_sha256=hashlib.sha256(after_region).hexdigest())
            legacy_after = read_region(board, legacy=True)
            with (EVIDENCE/"legacy_after_8KiB.bin").open("xb") as output:
                output.write(legacy_after)
            if legacy_after != legacy:
                raise ValueError("Legacy partition changed during preset save")
            report["legacy_preserved_sha256"] = hashlib.sha256(legacy).hexdigest()
            report["after_preset_control"] = board.status()
        finally:
            port.dtr = False
    note("preset_result.json", report)
    probe("final", ("RUNNING_READ_COMPLETE",))
    if sha(EVIDENCE/"final_running.bin") != FROZEN[IMAGE]:
        raise ValueError("Final complete running image mismatch")
    flags, seq, checksum, _, errors, count, _, _ = struct.unpack(
        "<8I", (EVIDENCE/"preset_status.bin").read_bytes())
    if (not flags & 2 or flags & (8 | 16 | 64) or errors or count != 141 or
            seq != saved["sequence"] or checksum != trajectory_hash(points, program) or
            (EVIDENCE/"preset_points.bin").read_bytes() != b"".join(map(pack_point, points)) or
            (EVIDENCE/"preset_program.bin").read_bytes() != pack_program(program)):
        raise ValueError("MCU cache / saved optimized preset differs")
    report["final_control"] = status(EVIDENCE/"final_control.bin", offsets)
    report["final_running_sha256"] = sha(EVIDENCE/"final_running.bin")
    report["final_stack_free_words"] = struct.unpack("<I", (EVIDENCE/"final_stack.bin").read_bytes())[0]
    report["preset_cache_verified"] = True
    note("result.json", report)
    print(json.dumps(report, indent=2, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
