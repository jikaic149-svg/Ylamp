"""Verified parameter/active-MIT deployment; recovery only for its explicit profile, never motion."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import time

from deploy_optimized_lookaround import symbols, layout as public_layout, status as public_status
from deploy_optimized_lookaround import unchanged_parameters
from five_control import Board, j3_recovery_confirmed
from j1_low_speed_baseline import layout
from usb_monitor import serial_port

ROOT = Path(__file__).resolve().parents[1]
OLD = ROOT/"build/v12-angle-refactor-arm-20261201/ylamp_v12_five_axis.bin"
IMAGE = ROOT/"build/v12-j1-kd3-arm-20261201/ylamp_v12_five_axis.bin"
OUT = IMAGE.parent/"deployment01"
OCD = Path("D:/OpenOCD/openocd-custom-20260922")
OLD_SHA = "219d6ace3d965edeafea43feac1fdb3e0cecc03a93dcfab0b176f0791f6a5062"
NEW_SHA = "b0e8b2a0761a89801c2bf2a941608f7989919fa86f63714dbcd7b197ba539c9d"
J3_BASE_SHA = "48186496e88f789d4245188c7ae0f786ab0c40af5257c3fd5dbe335318459436"
J3_BASE_ELF_SHA = "faae58552d2c6e8d51350299961b50dcf4faa2f33d4414fa8c8290c5588fe548"
J3_IMAGE_SHA = "2924b8691ce995c04e25a1dd2c2726f717fdd8e864df3b39bfd5270b0d74e9e4"
J3_ELF_SHA = "b989edc96966efba5a027ef0f2f5e2460087495c5776d9afc48e0537c0621a76"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save(name, value):
    with (OUT/name).open("x", encoding="utf-8") as file:
        json.dump(value, file, indent=2)
        file.write("\n")


def active_native_parameters(old, new, offsets):
    """Exact approved active-PD/low-F candidate; all other old tables stay fixed."""
    audit = json.loads((IMAGE.parent/"verification.json").read_text(encoding="utf-8"))
    if (OLD_SHA!="5e1cb3b3b99a0a76d746d264e1467e21ab9713422140996660c276f63dfcb991" or
            NEW_SHA!="6d401ce54e1287117398903e50d972b1f27f5e3c3f92e76e4e0dd6582e7940ee" or
            sha(OLD.with_suffix(".elf"))!="878e3569a29ce57d55fecf75145b792dca50a200ca7e26d4150428b8d36e93e7" or
            audit["bin_sha256"]!=NEW_SHA or audit["elf_sha256"]!=sha(IMAGE.with_suffix(".elf")) or
            not audit["candidate_only"] or audit["deployed"] or
            not audit["image_structural_preflight"]):
        raise ValueError("Not the reviewed active-native-PD candidate")
    for name, digest in audit["source_sha256"].items():
        if sha(ROOT/name)!=digest:
            raise ValueError("Candidate source binding differs: "+name)
    before, after = OLD.read_bytes(), IMAGE.read_bytes()
    def value(image, sym, name):
        address, size, section = sym[name]
        if section!=".rodata" or not 0<=address-0x08000000<=len(image)-size:
            raise ValueError("Invalid parameter binding: "+name)
        return image[address-0x08000000:address-0x08000000+size]
    gain="g_five_mit_tracking"
    expected=bytearray(value(before,old,gain))
    if len(expected)!=60 or struct.unpack_from("<f",expected,16)[0]!=1.5:
        raise ValueError("Old J2 Kd differs")
    struct.pack_into("<f",expected,16,3.5)
    if value(after,new,gain)!=expected:
        raise ValueError("More than J2 Kd changed in the active gain table")
    if "g_five_speed_pi" not in old or "g_five_speed_pi" in new:
        raise ValueError("Retired speed-PI table binding differs")
    names=lambda sym: {name for name,(_,_,section) in sym.items()
                       if name.startswith("g_") and section==".rodata"}
    if names(new)-names(old)!={"g_five_active_low_friction_nm",
                             "g_five_active_low_friction_min_rad_s"}:
        raise ValueError("Unexpected new parameter tables")
    # These two explicitly checked differences are not labelled unchanged.
    frozen={name: item for name,item in old.items()
            if name not in (gain,"g_five_speed_pi")}
    return unchanged_parameters(frozen,new,offsets,old_image=OLD,image=IMAGE)


def j2_j4_kd_parameters(old, new, offsets):
    """Only J2 kd3.5->4.5 and J4 kd.3->.5; every other BIN byte is identical."""
    if (OLD_SHA!="6d401ce54e1287117398903e50d972b1f27f5e3c3f92e76e4e0dd6582e7940ee" or
            sha(OLD.with_suffix(".elf"))!="3d09d0ef803baf5f515756ed96be41cbcf18f7c5f2cdbaf6a451af3e0935f954"):
        raise ValueError("Not the deployed native-PD baseline")
    name="g_five_mit_tracking"
    if old[name]!=new[name] or old[name][1:]!=(60,".rodata"):
        raise ValueError("Active gain table binding differs")
    before, after = OLD.read_bytes(), IMAGE.read_bytes()
    expected=bytearray(before)
    base=old[name][0]-0x08000000
    if not 0<=base<=len(before)-60:
        raise ValueError("Active gain table outside image")
    for relative, previous, requested in ((16,3.5,4.5),(40,.3,.5)):
        if before[base+relative:base+relative+4]!=struct.pack("<f",previous):
            raise ValueError("Old active Kd differs")
        struct.pack_into("<f",expected,base+relative,requested)
    if after!=expected:
        raise ValueError("More than the two approved Kd fields changed")
    return unchanged_parameters({key:value for key,value in old.items() if key!=name},
                                new,offsets,old_image=OLD,image=IMAGE)


def shared_friction_parameters(old, new, offsets):
    """Frozen five-axis shared-F candidate; no gain, G or budget changes."""
    audit = json.loads((IMAGE.parent/"verification.json").read_text(encoding="utf-8"))
    if (OLD_SHA!="894fcdd607cd3efe9b686d41625f4a137e5d69b94b06774756bd37d56a0cdcbb" or
            NEW_SHA!="48186496e88f789d4245188c7ae0f786ab0c40af5257c3fd5dbe335318459436" or
            sha(OLD.with_suffix(".elf"))!="3ba2386e824992f49293450e9add29ac0061bb45f9a2c0088bf73126a0f2e955" or
            sha(IMAGE.with_suffix(".elf"))!="faae58552d2c6e8d51350299961b50dcf4faa2f33d4414fa8c8290c5588fe548" or
            audit["bin_sha256"]!=NEW_SHA or not audit["candidate_only"] or
            audit["deployed"] or not audit["image_structural_preflight"]):
        raise ValueError("Not the reviewed shared-friction candidate")
    for name, digest in audit["source_sha256"].items():
        if sha(ROOT/name)!=digest:
            raise ValueError("Candidate source binding differs: "+name)
    removed={"g_five_active_low_friction_nm","g_five_active_low_friction_min_rad_s"}
    names=lambda sym: {name for name,(_,_,section) in sym.items()
                       if name.startswith("g_") and section==".rodata"}
    if names(old)-names(new)!=removed or names(new)-names(old):
        raise ValueError("Unexpected shared-F parameter tables")
    a, b=OLD.read_bytes(), IMAGE.read_bytes()
    address, size, section=new["g_five_speed_friction"]
    base=address-0x08000000
    if (size,section)!=(80,".rodata") or not 0<=base<=len(b)-size:
        raise ValueError("Shared friction table binding differs")
    before=old["g_five_speed_friction"][0]-0x08000000
    expected=bytearray(a[before:before+80])
    for axis,value in enumerate((-.3400388000082471,-.6873447735327538,
            -1.9990317702282998,-1.905381462533384,-2.0272475235850105)):
        struct.pack_into("<f",expected,axis*16,value)
    if b[base:base+80]!=expected:
        raise ValueError("Shared-F curve differs from approved amplitude-only update")
    return unchanged_parameters(
        {name:item for name,item in old.items()
         if name not in removed|{"g_five_speed_friction"}},
        new,offsets,old_image=OLD,image=IMAGE)


def j3_min_speed_parameters(old, new, offsets):
    """Frozen host speed gate; only J3 native Kp may differ in the tables."""
    if (sha(OLD)!=J3_BASE_SHA or sha(IMAGE)!=J3_IMAGE_SHA or
            sha(OLD.with_suffix(".elf"))!=J3_BASE_ELF_SHA or
            sha(IMAGE.with_suffix(".elf"))!=J3_ELF_SHA):
        raise ValueError("Frozen J3 deployment profile mismatch")
    gain="g_five_mit_tracking"
    def table(path, sym):
        address, size, section=sym[gain]
        data=path.read_bytes()
        start=address-0x08000000
        if (size,section)!=(60,".rodata") or not 0<=start<=len(data)-size:
            raise ValueError("Invalid active gain table binding")
        return data[start:start+size]
    before=table(OLD,old)
    if (before[24:28]!=struct.pack("<f",5) or
            table(IMAGE,new)!=before[:24]+struct.pack("<f",8)+before[28:]):
        raise ValueError("Unexpected active gain change")
    names=lambda sym: {n for n,(_,_,section) in sym.items()
                       if n.startswith("g_") and section==".rodata"}
    if names(old)!=names(new):
        raise ValueError("Unexpected read-only parameter table set")
    return unchanged_parameters({n:v for n,v in old.items() if n!=gain},
                                new,offsets,old_image=OLD,image=IMAGE)


def finish_recovery(port):
    """Complete a verified deployment once, without another erase/reset or old-record edits."""
    report_path = OUT/"result.json"
    report = json.loads(report_path.read_text(encoding="utf-8"))
    if (report["firmware_sha256"] != NEW_SHA or report["running_sha256"] != NEW_SHA or
            report["writeback_sha256"] != NEW_SHA or
            report["elf_sha256"] != sha(IMAGE.with_suffix(".elf")) or
            report["board_uid"] != "00420030-31345106-38373332" or
            sha(OUT/"read_running.bin") != NEW_SHA or sha(OUT/"writeback.bin") != NEW_SHA):
        raise ValueError("Verified deployment binding absent; no recovery")
    capture = OUT/"post_flash_recovery.jsonl"
    # Exclusive creation persists the one-attempt rule even after host failure.
    with capture.open("x", encoding="utf-8") as output:
        def note(**obj):
            print(json.dumps(obj, allow_nan=False, separators=(",", ":")), file=output, flush=True)
        note(stage="authorization", policy="authorized-post-flash-j3-once-20261202",
             firmware_sha256=NEW_SHA, deployment_result_sha256=sha(report_path),
             deployer_sha256=sha(Path(__file__)),
             client_sha256=sha(ROOT/"tools/five_control.py"),
             support_or_OFF_independently_confirmed=False,
             automatic_motion_authorized=False)
        try:
            with serial_port(port) as connection:
                board = Board(connection)
                board.on_feedback = lambda sample: note(stage="feedback", telemetry=sample)
                board.connect()
                result = board.recover_after_flash(authorized=True, note=note)
                until = time.monotonic() + .2
                while time.monotonic() < until:
                    board.pump()  # Receive-only confirmation, no second recovery/ACK.
                result["final"] = board.status()
                note(stage="steady_confirmation", state=result["final"])
                if not j3_recovery_confirmed(result["final"]):
                    raise RuntimeError("Post-recovery healthy idle not sustained; no retry")
                note(stage="end", **result, malformed=board.stream.malformed,
                     incomplete=board.collector.incomplete)
        except Exception as exc:
            note(stage="abort", error=str(exc), commands_not_replayed=True)
            raise
    result = dict(result, capture_sha256=sha(capture),
                  firmware_sha256=NEW_SHA, deployment_result_sha256=sha(report_path))
    save("post_flash_recovery_result.json", result)
    print(json.dumps(result, indent=2), flush=True)
    return result


def main():
    global OLD, IMAGE, OUT, OLD_SHA, NEW_SHA
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--execute", action="store_true", required=True)
    cli.add_argument("--old", type=Path, default=OLD)
    cli.add_argument("--image", type=Path, default=IMAGE)
    cli.add_argument("--old-sha", default=OLD_SHA)
    cli.add_argument("--new-sha", default=NEW_SHA)
    cli.add_argument("--old-kd", type=float, default=1.)
    cli.add_argument("--kd", type=float, default=3.)
    cli.add_argument("--port", default="COM36")
    cli.add_argument("--recover-only", action="store_true",
                     help="finish one pending, verified deployment; no flash/reset or retry")
    cli.add_argument("--recovery-firmware", action="store_true",
                     help="explicit recovery-code deployment; all existing parameter tables must match")
    cli.add_argument("--j1-friction-smooth", action="store_true",
                     help="explicit J1-only active .01 smoothing trial; no automatic recovery")
    cli.add_argument("--active-native-pd", action="store_true",
                     help="exact reviewed active-PD/J2-Kd3.5/local-F candidate; flash only, no recovery")
    cli.add_argument("--j2-j4-kd", action="store_true",
                     help="only J2 Kd3.5->4.5/J4 Kd.3->.5 from the frozen native-PD image; no recovery")
    cli.add_argument("--shared-friction", action="store_true",
                     help="frozen five-axis shared friction update; flash only, no recovery")
    cli.add_argument("--j3-kp8-minspeed", action="store_true",
                     help="frozen J3 Kp8/host minimum-speed image; flash and readbacks only")
    args = cli.parse_args()
    if args.j1_friction_smooth and (args.recovery_firmware or args.recover_only):
        cli.error("J1 friction trial does not authorize J3 recovery")
    if args.active_native_pd and (args.recovery_firmware or args.recover_only or args.j1_friction_smooth):
        cli.error("Active-native-PD deployment is flash-only; recovery profiles cannot be combined")
    if args.j2_j4_kd and (args.recovery_firmware or args.recover_only or
                         args.j1_friction_smooth or args.active_native_pd):
        cli.error("Two-axis Kd deployment is flash-only; profiles cannot be combined")
    if args.shared_friction and (args.recovery_firmware or args.recover_only or
            args.j1_friction_smooth or args.active_native_pd or args.j2_j4_kd):
        cli.error("Shared-friction deployment is flash-only; profiles cannot be combined")
    if args.j3_kp8_minspeed and (args.recovery_firmware or args.recover_only or
            args.j1_friction_smooth or args.active_native_pd or args.j2_j4_kd or args.shared_friction):
        cli.error("J3 Kp8/minimum-speed flash profile cannot be combined")
    flash_only=(args.j1_friction_smooth or args.active_native_pd or args.j2_j4_kd or
                args.shared_friction or args.j3_kp8_minspeed)
    OLD, IMAGE = args.old.resolve(), args.image.resolve()
    OLD_SHA, NEW_SHA = args.old_sha, args.new_sha
    OUT = IMAGE.parent/"deployment01"
    if not IMAGE.is_relative_to((ROOT/"build").resolve()):
        raise ValueError("Deployment artifacts must stay inside code/build")
    if sha(OLD) != OLD_SHA or sha(IMAGE) != NEW_SHA:
        raise ValueError("Frozen deployment image mismatch")
    if args.recover_only:
        finish_recovery(args.port)
        return
    old, new = symbols(OLD.with_suffix(".elf")), symbols(IMAGE.with_suffix(".elf"))
    a, b = OLD.read_bytes(), IMAGE.read_bytes()
    tables = []
    code_change = args.recovery_firmware or flash_only
    if code_change:
        old_layout = public_layout(OLD.parent, output_dir=IMAGE.parent)
        new_layout = public_layout(IMAGE.parent)
        if old_layout != new_layout or new_layout["size"] != 216:
            raise ValueError("Public status/config ABI differs")
        if args.j3_kp8_minspeed:
            tables=j3_min_speed_parameters(old,new,new_layout)
        elif args.shared_friction:
            tables=shared_friction_parameters(old,new,new_layout)
        elif args.j2_j4_kd:
            tables=j2_j4_kd_parameters(old,new,new_layout)
        elif args.active_native_pd:
            tables=active_native_parameters(old,new,new_layout)
        else:
            tables=unchanged_parameters(old,new,new_layout,old_image=OLD,image=IMAGE)
        if "FiveControl_RecoverLegacyJ3" not in new:
            raise ValueError("Motor-owner recovery absent")
        if args.j1_friction_smooth:
            address, size, section = new["g_five_j1_active_friction_smooth_rad_s"]
            if (size!=4 or section!=".rodata" or
                    b[address-0x08000000:address-0x08000000+4]!=struct.pack("<f", .01)):
                raise ValueError("Not the authorized J1 .01 smoothing candidate")
            if "FiveMIT_ActiveFrictionTorque" not in new:
                raise ValueError("Independent active-friction path absent")
        subprocess.run([sys.executable, "-B", str(ROOT/"tools/check_v12_image.py"),
            str(IMAGE.with_suffix(".elf")), str(IMAGE),
            "--objdump", "D:/GCC/ARMGCC/10 2021.10/bin/arm-none-eabi-objdump.exe",
            "--objcopy", "D:/GCC/ARMGCC/10 2021.10/bin/arm-none-eabi-objcopy.exe",
            "--velocity-loop", "--manual-drag", "--continuous-trajectory",
            "--active-friction", "--lookaround", "--common-progress", "--optimized-lookaround"],
            check=True)
    else:
        for name in ("c", "p", "uwTick", "g_rtos_control_stack_free_words",
                     "g_five_mit_tracking"):
            if old[name] != new[name]:
                raise ValueError("Unchanged ABI/symbol binding differs: "+name)
        offset = new["g_five_mit_tracking"][0]-0x08000000+4
        if (len(a) != len(b) or a[offset:offset+4] != struct.pack("<f", args.old_kd) or
                b[offset:offset+4] != struct.pack("<f", args.kd) or
                a[:offset]+a[offset+4:] != b[:offset]+b[offset+4:]):
            raise ValueError("More than the single J1 Kd field changed")
        _, _, offsets = layout()  # Frozen single-field ABI path.
    OUT.mkdir(exist_ok=False)
    environment = dict(os.environ, VC_FOLDER=str(OUT), VC_IMAGE=str(IMAGE), VC_OLD=str(OLD),
        VC_SIZE=str(len(b)), VC_OLDSIZE=str(len(a)), VC_OLD_STATUS=hex(old["c"][0]+20),
        VC_STATUS=hex(new["c"][0]+20), VC_STATUS_SIZE="216",
        VC_STACK=hex(new["g_rtos_control_stack_free_words"][0]),
        VC_OLD_RESET_FLAGS=hex(old["g_fault_boot_reset_flags"][0]),
        VC_RESET_FLAGS=hex(new["g_fault_boot_reset_flags"][0]),
        VC_OLD_TICK=hex(old["uwTick"][0]), VC_TICK=hex(new["uwTick"][0]))

    def probe(action, markers):
        result = subprocess.run([str(OCD/"bin/openocd.exe"), "-s",
            str(OCD/"share/openocd/scripts"), "-f",
            str(ROOT/"tools/deploy_optimized_lookaround.tcl")],
            env=dict(environment, VC_ACTION=action), capture_output=True, text=True, timeout=110)
        text = result.stdout+result.stderr
        with (OUT/(action+".log")).open("x", encoding="utf-8") as file:
            file.write(text)
        if result.returncode or any(marker not in text for marker in ("UID_OK", *markers)):
            print(text, flush=True)
            raise RuntimeError(action+" failed; no automatic retry/reset/recovery")
        print(action+" verified", flush=True)

    def state(path):
        if code_change:
            return public_status(path, old_layout if path.name.startswith("before") else new_layout)
        data = path.read_bytes()
        if len(data) != 216:
            raise ValueError("Incomplete status snapshot")
        result = {name: struct.unpack_from("<B", data, offsets[name]-20)[0]
                  for name in ("phase", "fresh", "enabled", "submitted", "limited")}
        result["fault"] = struct.unpack_from("<I", data, offsets["fault"]-20)[0]
        result["gravity_valid"] = bool(data[offsets["gravity_valid"]-20])
        result["motor_states"] = [data[offsets["feedback"]-20+
            axis*offsets["feedback_size"]+offsets["feedback_state"]] for axis in range(5)]
        return result

    probe("before", ("BEFORE_READ_COMPLETE",))
    if sha(OUT/"before_running.bin") != OLD_SHA:
        raise ValueError("Actual old firmware differs; no erase")
    before = state(OUT/"before_control.bin")
    save("before.json", before)
    healthy = (before["phase"] in ((1, 7) if not code_change else ("IDLE", "DRAG"))
               and not before["fault"] and not before["limited"]
               and before["fresh"] == before["enabled"] == 31)
    known_missing = (args.recovery_firmware and before["phase"] in ("WAIT", "DEGRADED")
        and before["fresh"] == before["enabled"] == 27 and not before["submitted"]
        and before["fault"] in (0, 1) and not before["limited"] and not before["gravity_valid"]
        and not before["received_count"][2] and
        all(x==1 for i,x in enumerate(before["motor_state"]) if i!=2))
    if not healthy and not known_missing:
        raise RuntimeError("Existing healthy idle absent; no cancellation or recovery")
    probe("write", ("BACKUP_VERIFIED", "OLD_IMAGE_VERIFIED", "WRITE_VERIFIED", "RESET_RUNNING"))
    backup = (OUT/"before_flash_1MiB.bin").read_bytes()
    if (len(backup) != 0x100000 or hashlib.sha256(backup[:len(a)]).hexdigest() != OLD_SHA or
            sha(OUT/"writeback.bin") != NEW_SHA):
        raise RuntimeError("Backup/writeback differs; no recovery or retry")
    probe("read", ("RUNNING_READ_COMPLETE",))
    if sha(OUT/"read_running.bin") != NEW_SHA:
        raise RuntimeError("Complete running readback differs")
    report = dict(firmware_sha256=NEW_SHA, elf_sha256=sha(IMAGE.with_suffix(".elf")),
        old_sha256=OLD_SHA, application_bytes=len(b), only_J1_Kd_changed=not code_change,
        old_kd=None if (args.active_native_pd or args.j2_j4_kd or args.shared_friction or
                        args.j3_kp8_minspeed) else args.old_kd,
        new_kd=None if (args.active_native_pd or args.j2_j4_kd or args.shared_friction or
                        args.j3_kp8_minspeed) else args.kd,
        active_gain_change=({"joint":2,"old_kd":1.5,"new_kd":3.5}
                            if args.active_native_pd else None),
        active_kd_changes=([{"joint":2,"old_kd":3.5,"new_kd":4.5},
                            {"joint":4,"old_kd":.3,"new_kd":.5}] if args.j2_j4_kd else None),
        recovery_firmware=args.recovery_firmware, unchanged_parameter_tables=tables,
        j1_active_friction_smooth_trial=args.j1_friction_smooth,
        kd_field_address=None if code_change else hex(offset+0x08000000), before=before,
        after=state(OUT/"read_control.bin"), backup_sha256=sha(OUT/"before_flash_1MiB.bin"),
        writeback_sha256=sha(OUT/"writeback.bin"), running_sha256=sha(OUT/"read_running.bin"),
        board_uid="00420030-31345106-38373332", necessary_resets=1,
        stage="flash_readback_complete_before_recovery",
        active_native_pd_candidate=args.active_native_pd,
        shared_friction_candidate=args.shared_friction,
        j3_kp8_minspeed_candidate=args.j3_kp8_minspeed,
        recovery_record=None if flash_only else "post_flash_recovery_result.json",
        support_or_OFF_independently_confirmed=False, motor_recovery_or_motion_sent=False,
        evidence_sha256={path.name: sha(path) for path in OUT.iterdir() if path.is_file()})
    report["boot_evidence"] = {name: struct.unpack("<I", (OUT/(name+".bin")).read_bytes())[0]
        for name in ("before_reset_flags", "before_tick", "read_reset_flags", "read_tick")}
    save("result.json", report)
    print(json.dumps(report, indent=2), flush=True)
    if args.j3_kp8_minspeed:
        print("Flash complete; independently verify readbacks before any conditional recovery.", flush=True)
    elif flash_only:
        print("Flash complete; J3 recovery/ACK/enable not authorized by this trial.", flush=True)
    else:
        finish_recovery(args.port)


if __name__ == "__main__":
    main()
