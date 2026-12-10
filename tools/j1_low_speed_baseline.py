"""Finite J1 ordinary-reference baseline. No flash, enable, ACK or recovery.

First run `--preflight --out build/NEW_DIRECTORY`. Motion is a separate,
explicit operation; a preflight snapshot never authorizes a later start.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import re
import shlex
import struct
import subprocess

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build/v12-angle-refactor-arm-20261201"
IMAGE = BUILD / "ylamp_v12_five_axis.bin"
ELF = IMAGE.with_suffix(".elf")
IMAGE_SHA = "219d6ace3d965edeafea43feac1fdb3e0cecc03a93dcfab0b176f0791f6a5062"
ELF_SHA = "14c471587d553718f6c5f1da0fc8b643a802de22272e49c150ac1cb30f6684a6"
GCC = Path("D:/GCC/ARMGCC/10 2021.10/bin")
OCD = Path("D:/OpenOCD/openocd-custom-20260922")


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def save(path, value):
    with Path(path).open("x", encoding="utf-8") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def layout():
    """Fresh ARM ABI + exact archived ELF; never infer RAM from an old build."""
    from deploy_optimized_lookaround import symbols
    if sha(IMAGE) != IMAGE_SHA or sha(ELF) != ELF_SHA:
        raise ValueError("Frozen 219D image identity differs")
    syms = symbols(ELF)
    assembly = subprocess.check_output(
        [str(GCC/"arm-none-eabi-objdump.exe"), "-d",
         "--disassemble=FiveControl_StatusNow", str(ELF)], text=True)
    if not re.search(r"adds\s+r0,\s*#20\b", assembly):
        raise ValueError("ELF status binding changed")
    ninja = (BUILD/"build.ninja").read_text(encoding="utf-8")
    rule = re.search(r"build CMakeFiles/ylamp_task.dir/Task/five_control.c.obj:.*?\n"
                     r"(.*?)(?=\n\n)", ninja, re.S)
    includes = shlex.split(re.search(r"  INCLUDES = (.*)", rule[1])[1])
    members = dict(
        phase=("s.phase", "I"), fresh=("s.fresh", "B"),
        enabled=("s.enabled", "B"), submitted=("s.submitted", "B"),
        limited=("s.limited", "B"), fault=("s.fault", "I"),
        gravity_valid=("s.gravity_valid", "?"), gravity_nm=("s.gravity_nm", "5f"),
        reference_rad=("s.reference_rad", "5f"),
        software_deg=("x.software_deg", "5d"), raw_rad=("x.raw_rad", "5f"),
        velocity_rad_s=("x.velocity_rad_s", "5f"),
        init=("init", "?"), moving=("moving", "?"), at_target=("at_target", "?"),
        cold=("cold", "I"), j3_read=("j3_read", "I"),
        test_joint=("support.test_joint", "I"),
        local_trajectory=("local_trajectory", "?"))
    extra = dict(phase_size="sizeof(c.s.phase)",
                 feedback="__builtin_offsetof(__typeof__(c),s.feedback)",
                 feedback_size="sizeof(DM_Motor_Feedback_t)",
                 feedback_state="__builtin_offsetof(DM_Motor_Feedback_t,state)",
                 feedback_count="__builtin_offsetof(DM_Motor_Feedback_t,received_count)",
                 feedback_at="__builtin_offsetof(DM_Motor_Feedback_t,received_at_ms)")
    expressions = [f"__builtin_offsetof(__typeof__(c),{name})"
                   for name, _ in members.values()] + list(extra.values())
    source = (f'#include "{(ROOT/"Task/five_control.c").as_posix()}"\n'
              f'_Static_assert(sizeof(c)=={syms["c"][1]},"archived c size");\n'
              '_Static_assert(__builtin_offsetof(__typeof__(c),s)==20,"status");\n'
              "const unsigned j1_layout[]={"+",".join(expressions)+"};\n")
    asm = subprocess.check_output([str(GCC/"arm-none-eabi-gcc.exe"),
        "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard",
        "-DSTM32H723xx", "-DUSE_HAL_DRIVER", *includes,
        "-S", "-x", "c", "-o", "-", "-"], input=source, text=True, timeout=30)
    values = list(map(int, re.findall(r"^\s*\.word\s+(\d+)\s*$",
                                     asm.split("\nj1_layout:\n", 1)[1], re.M)))
    if len(values) != len(expressions):
        raise ValueError("Incomplete fresh ARM layout")
    offsets = dict(zip((*members, *extra), values))
    return syms, members, offsets


def decode_snapshots(out, syms, members, offsets, text):
    if sha(out/"running.bin") != IMAGE_SHA:
        raise ValueError("Actual application differs; RAM not decoded")
    snapshots = []
    for i in range(3):
        raw = (out/f"control_{i}.bin").read_bytes()
        if len(raw) != syms["c"][1]:
            raise ValueError("Incomplete control snapshot")
        row = {}
        for name, (_, fmt) in members.items():
            if name == "phase":
                fmt = {1: "B", 2: "H", 4: "I"}[offsets["phase_size"]]
            value = struct.unpack_from("<"+fmt, raw, offsets[name])
            row[name] = value[0] if len(value) == 1 else list(value)
        tick = int(re.search(rf"^TICK_{i}_(0x[0-9a-f]+)", text, re.M)[1], 16)
        row["tick_ms"] = tick
        row["motor_state"], row["received_count"], row["source_age_ms"] = [], [], []
        for j in range(5):
            start = offsets["feedback"]+j*offsets["feedback_size"]
            row["motor_state"].append(raw[start+offsets["feedback_state"]])
            row["received_count"].append(struct.unpack_from("<I", raw,
                start+offsets["feedback_count"])[0])
            at = struct.unpack_from("<I", raw, start+offsets["feedback_at"])[0]
            row["source_age_ms"].append((tick-at) & 0xffffffff)
        snapshots.append(row)
    # submitted=0 is visible during the owner's in-progress tick in non-atomic
    # SWD reads. Require complete evidence too, then recheck via bundled USB.
    healthy = all(s["phase"] in (1, 7) and s["init"] and s["gravity_valid"] and
        not any(s[k] for k in ("fault", "limited", "moving", "at_target", "cold",
                              "j3_read", "test_joint", "local_trajectory")) and
        all(s[k] == 31 for k in ("fresh", "enabled")) and
        s["motor_state"] == [1]*5 and max(s["source_age_ms"]) <= 100
        for s in snapshots) and any(s["submitted"] == 31 for s in snapshots)
    return snapshots, healthy


def preflight(out):
    syms, members, offsets = layout()
    commands = [
        "gdb port disabled", "tcl port disabled", "telnet port disabled",
        "adapter speed 1000", "reset_config none",
        "stm32h7x.cpu0 configure -event examine-end {} -work-area-size 0",
        "init", "targets stm32h7x.cpu0", "poll",
        'if {[stm32h7x.cpu0 curstate] ne "running"} {error TARGET_NOT_RUNNING}',
        "set u [read_memory 0x1ff1e800 32 3]",
        "set id [lindex [read_memory 0x5c001000 32 1] 0]",
        'if {$id!=0x10016483 || [lindex $u 0]!=0x420030 || '
        '[lindex $u 1]!=0x31345106 || [lindex $u 2]!=0x38373332} {error WRONG_BOARD}',
        'echo "UID_OK 00420030-31345106-38373332"',
    ]
    for moment in ("before", "after"):
        commands += [
            "set d [lindex [read_memory 0xe000edf0 32 1] 0]",
            "set f [read_memory 0xe000ed28 32 2]",
            f'echo "{moment} DHCSR $d CFSR_HFSR $f"',
            'if {($d & 0x20000) || [lindex $f 0] || [lindex $f 1]} '
            '{error CORE_HALTED_OR_FAULTED}',
        ]
        if moment == "before":
            commands.append(f"dump_image {{{(out/'running.bin').as_posix()}}} "
                            f"0x08000000 {IMAGE.stat().st_size}")
            for i in range(3):
                commands += [
                    f"dump_image {{{(out/f'control_{i}.bin').as_posix()}}} "
                    f"{syms['c'][0]:#x} {syms['c'][1]}",
                    f"echo TICK_{i}_[read_memory {syms['uwTick'][0]:#x} 32 1]"]
            commands.append(f"dump_image {{{(out/'preset_status.bin').as_posix()}}} "
                            f"{syms['p'][0]:#x} 32")
    commands += ['echo FINAL_STATE_[stm32h7x.cpu0 curstate]', "shutdown"]
    command = [str(OCD/"bin/openocd.exe"), "-s", str(OCD/"share/openocd/scripts"),
               "-f", "interface/stlink.cfg", "-f", "target/stm32h7x.cfg"]
    for item in commands:
        command += ["-c", item]
    result = subprocess.run(command, capture_output=True, text=True, timeout=45)
    text = result.stdout+result.stderr
    with (out/"probe.log").open("x", encoding="utf-8") as stream:
        stream.write(text)
    if result.returncode or "UID_OK" not in text or "FINAL_STATE_running" not in text:
        raise RuntimeError("Read-only preflight failed; no automatic retry:\n"+text)
    snapshots, healthy = decode_snapshots(out, syms, members, offsets, text)
    report = dict(generated_utc=datetime.now(timezone.utc).isoformat(),
        firmware_sha256=IMAGE_SHA, elf_sha256=ELF_SHA,
        uid="00420030-31345106-38373332", healthy_existing_idle=healthy,
        snapshots=snapshots, offsets=offsets,
        hardware_motion_sent=False, flash_or_recovery_sent=False,
        no_halt_reset_or_USB_session=True, atomic_snapshot=False,
        bundled_USB_status_recheck_required_before_motion=True,
        evidence_sha256={p.name: sha(p) for p in out.iterdir() if p.is_file()},
        script_sha256=sha(__file__))
    save(out/"preflight.json", report)
    print(json.dumps(report, indent=2), flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--preflight", action="store_true")
    action.add_argument("--decode-existing", action="store_true",
                        help="Correctly decode saved raw files, no hardware access")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    out = args.out.resolve()
    if not out.is_relative_to((ROOT/"build").resolve()):
        parser.error("Evidence must stay inside code/build")
    if args.decode_existing:
        syms, members, offsets = layout()
        snapshots, healthy = decode_snapshots(out, syms, members, offsets,
            (out/"probe.log").read_text(encoding="utf-8"))
        report = dict(snapshots=snapshots, offsets=offsets,
                      healthy_existing_idle_provisional=healthy,
                      phase_width_derived_from_ARM=True,
                      non_atomic_SWD_requires_bundled_USB_recheck=True,
                      hardware_access_this_decode=False,
                      raw_preflight_sha256=sha(out/"preflight.json"),
                      corrected_script_sha256=sha(__file__))
        save(out/"corrected_decode.json", report)
        print(json.dumps(report, indent=2))
    else:
        out.mkdir(parents=True, exist_ok=False)
        preflight(out)


if __name__ == "__main__":
    main()
