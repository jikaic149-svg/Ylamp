"""Unified offline debug CLI for Ylamp V1.2 (gate, audit-diff, cad-bench).

Uses explicit build and image inputs and never communicates with hardware.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

TOOLS = Path(__file__).resolve().parent
ROOT = TOOLS.parent
sys.path.insert(0, str(TOOLS))

import deploy_j1_kd3 as d


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def table_bytes(image, symbol):
    address, size, _ = symbol
    start = address - 0x08000000
    if size <= 0 or not 0 <= start <= len(image) - size:
        raise ValueError(f"Invalid BIN range for table: {symbol}")
    return image[start:start + size]


def verify_can_config_table(old_bytes, new_bytes, old_syms, new_syms, *, layout):
    """Compare g_motor_can_config field-by-field: verify CAN handle symbol identity
    plus exact byte equality of all non-pointer fields (no false-positive skip)."""
    name = "g_motor_can_config"
    stride, ptr_off = layout["config_size"], layout["config_bus"]
    old_raw = table_bytes(old_bytes, old_syms[name])
    new_raw = table_bytes(new_bytes, new_syms[name])
    if len(old_raw) != 5 * stride or len(new_raw) != 5 * stride or not 0 <= ptr_off <= stride - 4:
        raise ValueError(f"{name} does not match the target layout")
    buses = ("hfdcan1", "hfdcan2")
    old_bus_addrs = {old_syms[n][0]: n for n in buses}
    new_bus_addrs = {new_syms[n][0]: n for n in buses}
    if len(old_bus_addrs) != 2 or len(new_bus_addrs) != 2:
        raise ValueError(f"{name} CAN handle symbols alias")
    for axis in range(5):
        o_rec = old_raw[axis * stride:(axis + 1) * stride]
        n_rec = new_raw[axis * stride:(axis + 1) * stride]
        old_bus = old_bus_addrs.get(struct.unpack_from("<I", o_rec, ptr_off)[0])
        new_bus = new_bus_addrs.get(struct.unpack_from("<I", n_rec, ptr_off)[0])
        if old_bus is None or new_bus is None:
            raise ValueError(f"{name} axis {axis+1} missing valid hfdcan1/hfdcan2 handle")
        if old_bus != new_bus:
            raise ValueError(f"{name} axis {axis+1} bus changed: {old_bus} -> {new_bus}")
        if o_rec[:ptr_off] != n_rec[:ptr_off] or o_rec[ptr_off + 4:] != n_rec[ptr_off + 4:]:
            raise ValueError(f"{name} axis {axis+1} non-pointer field bytes changed")


def audit_elf_pair(old_bin: Path, new_bin: Path, work_dir: Path):
    old_syms = d.symbols(old_bin.with_suffix(".elf"))
    new_syms = d.symbols(new_bin.with_suffix(".elf"))
    old_layout = d.public_layout(old_bin.parent, output_dir=work_dir)
    new_layout = d.public_layout(new_bin.parent, output_dir=work_dir)
    if old_layout != new_layout or new_layout["size"] != 216:
        raise ValueError(f"Public ABI mismatch: {old_layout} vs {new_layout}")
    old_b, new_b = old_bin.read_bytes(), new_bin.read_bytes()
    expected = sorted(n for n in old_syms if n.startswith("g_") and old_syms[n][2] == ".rodata")
    missing = [n for n in {*expected, "g_motor_can_config"}
               if n not in expected or n not in new_syms or new_syms[n][2] != ".rodata"]
    if missing:
        raise ValueError(f"Expected rodata tables disappeared: {missing}")
    unchanged, changed = [], []
    for name in expected:
        if name == "g_motor_can_config":
            verify_can_config_table(old_b, new_b, old_syms, new_syms, layout=new_layout)
            unchanged.append(name)
        elif table_bytes(old_b, old_syms[name]) != table_bytes(new_b, new_syms[name]):
            changed.append(name)
        else:
            unchanged.append(name)
    return dict(abi_bytes=new_layout["size"], unchanged=unchanged, changed=changed,
                old_sha256=sha256(old_bin), new_sha256=sha256(new_bin))


def cmd_gate(args):
    host = Path(args.host_build).resolve()
    env = dict(os.environ)
    env["PATH"] = "C:/msys64/ucrt64/bin;" + env.get("PATH", "")
    env["YLAMP_TRAJECTORY_NATIVE"] = str(host / "libfive_ruckig_native.dll")
    env["YLAMP_NATIVE_TEST_EXE"] = str(host / "bsp_tests.exe")
    t0 = time.perf_counter()
    subprocess.run(["ctest", "--test-dir", str(host), "--output-on-failure"], env=env, check=True)
    t1 = time.perf_counter()
    subprocess.run([sys.executable, "-B", "-m", "unittest", "discover",
                    "-s", str(ROOT / "tests"), "-p", "test_*.py"], env=env, check=True)
    t2 = time.perf_counter()
    print(f"GATE PASS: CTest ({t1 - t0:.2f}s) + Python ({t2 - t1:.2f}s) using {host.name}", flush=True)
    if args.arm_build:
        arm = Path(args.arm_build).resolve()
        elf = arm / "ylamp_v12_five_axis.elf"
        bin_p = arm / "ylamp_v12_five_axis.bin"
        subprocess.run([sys.executable, "-B", str(TOOLS / "check_v12_image.py"),
                        str(elf), str(bin_p), "--velocity-loop", "--manual-drag",
                        "--continuous-trajectory", "--active-friction", "--lookaround",
                        "--common-progress", "--optimized-lookaround"], env=env, check=True)
        print(f"ARM BIN SHA-256: {sha256(bin_p)}", flush=True)


def cmd_audit_diff(args):
    old_bin, new_bin = Path(args.old_bin).resolve(), Path(args.new_bin).resolve()
    with TemporaryDirectory(prefix="ylamp-audit-") as work_dir:
        res = audit_elf_pair(old_bin, new_bin, Path(work_dir))
    print(json.dumps(res, indent=2), flush=True)
    if res["changed"]:
        raise SystemExit(1)


def cmd_cad_bench(args):
    native = Path(args.native).resolve()
    os.environ["YLAMP_TRAJECTORY_NATIVE"] = str(native)
    from five_happy_motion import Geometry
    from five_identify import HW
    from five_trajectory import RuckigTrajectory
    from lookaround_preset import load_preset
    import numpy as np

    points, program = load_preset(Path(args.preset))
    velocity = None
    if args.precheck:
        recorded = Path(args.precheck).read_text(encoding="utf-8")
        inputs = json.loads(recorded)
        origin = inputs["origin_deg"]
        velocity = inputs["velocity_rad_s"]
    else:
        origin = [float(x) for x in (args.origin or "53.2,2.304,14.849,142.283,9.016").split(",")]
    curve = RuckigTrajectory(np.asarray(origin, float), points, library=native,
                             origin_velocity_rad_s=velocity, program=program)
    time_ms = np.arange(0, curve.duration_ms + 1, 2)
    q = curve.sample(time_ms * .001)[0]
    cad_deg = q + HW[:, 6]
    indices = np.unique(np.r_[np.arange(0, len(q), 50), np.searchsorted(time_ms, curve.knot_ms), len(q) - 1])
    indices = indices.clip(0, len(q) - 1)
    paths = [(cad_deg[i].tolist(), cad_deg[j].tolist()) for i, j in zip(indices, indices[1:])]
    t0 = time.perf_counter()
    with Geometry() as geom:
        t_load = time.perf_counter()
        result = geom.check(paths)
        t_done = time.perf_counter()
    print(json.dumps(dict(paths=len(paths), checked=result["checked"], witness=result["witness"],
                          load_s=round(t_load - t0, 3), query_s=round(t_done - t_load, 3),
                          total_s=round(t_done - t0, 3)), indent=2), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="cmd", required=True)

    g = sub.add_parser("gate", help="Run CTest + Python regressions (+ optional ARM image gate) with bound native DLL")
    g.add_argument("--host-build", required=True)
    g.add_argument("--arm-build")
    g.set_defaults(func=cmd_gate)

    a = sub.add_parser("audit-diff", help="Strict ABI & field-level rodata parameter table diff (no CAN skip)")
    a.add_argument("--old-bin", required=True)
    a.add_argument("--new-bin", required=True)
    a.set_defaults(func=cmd_audit_diff)

    c = sub.add_parser("cad-bench", help="Benchmark offline CAD precheck on a preset JSON")
    c.add_argument("--preset", required=True)
    c.add_argument("--native", required=True)
    start = c.add_mutually_exclusive_group()
    start.add_argument("--origin", help="Comma-separated starting software degrees (zero velocity)")
    start.add_argument("--precheck", help="Replay starting angles and velocities from a precheck JSON")
    c.set_defaults(func=cmd_cad_bench)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
