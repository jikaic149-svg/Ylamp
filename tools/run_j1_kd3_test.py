"""Image-bound J1 Kd long trial, defaulting to Kd=3; no recovery commands."""
import argparse
import json
from pathlib import Path

import run_j1_low_speed_baseline as trial

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT/"build/v12-j1-kd3-arm-20261201"
IMAGE = BUILD/"ylamp_v12_five_axis.bin"
NATIVE = ROOT/"build/v12-j1-kd3-host-20261201/libfive_ruckig_native.dll"
SHA = "b0e8b2a0761a89801c2bf2a941608f7989919fa86f63714dbcd7b197ba539c9d"
ELF_SHA = "e3ca87b72518b848ce4c75a34ef838401f9e87bfe37f708242f94a3c93711546"
NATIVE_SHA = "a5b6d5a699a3c655a9d7976345292f571013ea725f563899cd7a4f6b2fffe313"


def main():
    global BUILD, IMAGE, NATIVE, SHA, ELF_SHA, NATIVE_SHA
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--execute", action="store_true", required=True)
    cli.add_argument("--build", type=Path, default=BUILD)
    cli.add_argument("--native", type=Path, default=NATIVE)
    cli.add_argument("--sha", default=SHA)
    cli.add_argument("--elf-sha", default=ELF_SHA)
    cli.add_argument("--native-sha", default=NATIVE_SHA)
    cli.add_argument("--kd", type=float, default=3.)
    cli.add_argument("--operator-restored", action="store_true")
    cli.add_argument("--user-statement", default="已经恢复了，开始测试")
    args = cli.parse_args()
    BUILD, NATIVE = args.build.resolve(), args.native.resolve()
    IMAGE, SHA, ELF_SHA, NATIVE_SHA = BUILD/"ylamp_v12_five_axis.bin", args.sha, args.elf_sha, args.native_sha
    if not BUILD.is_relative_to((ROOT/"build").resolve()):
        raise ValueError("Test artifacts must stay inside code/build")
    report_path = BUILD/"deployment01/result.json"
    report = json.loads(report_path.read_text(encoding="utf-8"))
    if (trial.sha(IMAGE) != SHA or trial.sha(IMAGE.with_suffix(".elf")) != ELF_SHA or
            trial.sha(NATIVE) != NATIVE_SHA or trial.DEFAULT_NATIVE.resolve() != NATIVE.resolve() or
            any(report[key] != SHA for key in ("firmware_sha256", "writeback_sha256",
                                             "running_sha256")) or
            report.get("new_kd", 3.) != args.kd):
        raise ValueError("Frozen deployed-image/native binding differs; no USB request")
    out = BUILD/"test01"
    out.mkdir(exist_ok=False)
    trial.save(out/"binding.json", dict(
        firmware_sha256=SHA, elf_sha256=ELF_SHA, native_library_sha256=NATIVE_SHA,
        deployment_report_sha256=trial.sha(report_path), wrapper_sha256=trial.sha(__file__),
        executor_sha256=trial.sha(trial.__file__), J1_Kd_nm_s_rad=args.kd,
        no_new_SWD_or_full_application_read=True))
    trial.save(out/"authorization.json", dict(
        user_statement=args.user_statement,
        operator_reports_restored=args.operator_restored, restoration_independently_confirmed=False,
        scope=f"J1 Kd={args.kd:g} ordinary-reference trial, .02/.08 rad/s, 20/12 seconds per direction",
        whole_run_free_space_proven=False, recovery_commands_authorized_or_sent=False))
    # The frozen deployment proves image identity. Existing execute() still
    # requires fresh, bundled USB healthy idle and no active trajectory.
    # This updates provenance only, never a motion/feedback admission rule.
    trial.IMAGE_SHA = SHA
    with trial.ScopedGeometry() as geometry:
        result = trial.execute(out, geometry, (20., 12.))
    if not result["success"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
