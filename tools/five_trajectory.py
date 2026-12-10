"""Bounded Ruckig state-point payload/reference; no hardware or implicit execution."""
import ctypes as ct
import math
import os
from pathlib import Path
import re
import struct

FIELDS = ("position_deg", "velocity_rad_s", "acceleration_rad_s2")
CAPACITY = 512
RUCKIG_CAPACITY = 32
DEFAULT_NATIVE = Path(os.environ.get("YLAMP_TRAJECTORY_NATIVE",
    Path(__file__).resolve().parents[1]/"build/v12-csv-settle-host-20261130/libfive_ruckig_native.dll"))
PROGRAM_FIELDS = ("amplitude_rad", "velocity_rad_s", "acceleration_rad_s2", "jerk_rad_s3", "half_window_s")


def normalize_program(program=None):
    if program is None:
        program = dict(kind=0, cycles=0, amplitude_rad=[0]*5, velocity_rad_s=0,
                       acceleration_rad_s2=0, jerk_rad_s3=0, half_window_s=0)
    kind, cycles = program["kind"], program["cycles"]
    if (type(kind) is not int or kind not in (0, 1, 2) or type(cycles) is not int or
            not (cycles == 1 if kind == 2 else 1 <= cycles <= 32 if kind else cycles == 0)):
        raise ValueError("Invalid explicit trajectory program kind/cycles")
    values = list(program["amplitude_rad"])+[program[key] for key in PROGRAM_FIELDS[1:]]
    if len(values) != 9 or not all(math.isfinite(float(v)) for v in values):
        raise ValueError("Expected finite program SI values")
    try:
        values = list(struct.unpack("<9f", struct.pack("<9f", *values)))
    except (OverflowError, struct.error) as exc:
        raise ValueError("Program does not fit float32") from exc
    if not all(map(math.isfinite, values)) or (kind == 1 and (min(values[5:]) <= 0 or values[8] > 1)):
        raise ValueError("Invalid finite planning parameters")
    if kind != 1 and any(values):
        raise ValueError("Legacy/CSV program fields must be entirely zero")
    return dict(kind=kind, cycles=cycles, amplitude_rad=values[:5],
                **dict(zip(PROGRAM_FIELDS[1:], values[5:])))


def pack_program(program=None):
    p = normalize_program(program)
    return struct.pack("<II9f", p["kind"], p["cycles"], *p["amplitude_rad"],
                       *(p[key] for key in PROGRAM_FIELDS[1:]))


def unpack_program(data):
    if len(data) != 44:
        raise ValueError("Expected canonical 44-byte trajectory program")
    kind, cycles, *values = struct.unpack("<II9f", data)
    return normalize_program(dict(kind=kind, cycles=cycles, amplitude_rad=values[:5],
        **dict(zip(PROGRAM_FIELDS[1:], values[5:]))))


def default_program(library=DEFAULT_NATIVE):
    """Read the compiled config defaults, not a duplicated Python tuning table."""
    directory = os.add_dll_directory("C:/msys64/ucrt64/bin") if os.name == "nt" else None
    try:
        dll = ct.CDLL(str(Path(library).resolve()))
        dll.FiveRuckig_DefaultProgram.argtypes = [ct.POINTER(ct.c_uint8)]
        dll.FiveRuckig_DefaultProgram.restype = None
        data = (ct.c_uint8*44)()
        dll.FiveRuckig_DefaultProgram(data)
        return unpack_program(bytes(data))
    finally:
        if directory is not None:
            directory.close()


def motion_limits(library=DEFAULT_NATIVE):
    """Read the five SI v/a/jerk triplets from the selected native C config."""
    directory = os.add_dll_directory("C:/msys64/ucrt64/bin") if os.name == "nt" else None
    try:
        dll = ct.CDLL(str(Path(library).resolve()))
        dll.FiveRuckig_Version.restype = ct.c_uint32
        if dll.FiveRuckig_Version() != 0x594c5302:
            raise ValueError("Native trajectory ABI mismatch")
        dll.FiveRuckig_Limits.argtypes = [ct.POINTER(ct.c_double)]
        dll.FiveRuckig_Limits.restype = None
        values = (ct.c_double*15)()
        dll.FiveRuckig_Limits(values)
        if not all(math.isfinite(value) and value > 0 for value in values):
            raise ValueError("Expected positive finite native motion limits")
        return tuple(tuple(values[3*i:3*i+3]) for i in range(5))
    finally:
        if directory is not None:
            directory.close()


def reference_friction(q_cad_rad, velocity_rad_s):
    """Current TOTAL F once, for offline active-demand checks, not static truth.

    Same reference sign/load proxies as production C. Independent NumPy
    evaluation is checked against that C by the stutter reproduction harness.
    """
    import numpy as np
    from five_friction_map import load_features
    from five_identify import HW, SCENE
    q, v = np.asarray(q_cad_rad, float), np.asarray(velocity_rad_s, float)
    scalar = q.ndim == 1
    q, v = np.atleast_2d(q), np.atleast_2d(v)
    if q.shape != v.shape or q.shape[1] != 5 or not np.isfinite(q).all() or not np.isfinite(v).all():
        raise ValueError("Expected matching finite N by 5 CAD positions and reference velocities")
    text = (Path(__file__).resolve().parents[1]/"config/five_mit.c").read_text(encoding="utf-8")
    def table(name, shape):
        body = re.search(r"\b"+name+r"(?:\[[^\]]+\])+\s*=\s*\{(.*?)\};", text, re.S)
        if body is None:
            raise ValueError("Missing friction table: "+name)
        values = re.findall(r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?", body[1])
        return np.asarray(values, dtype=np.float32).astype(float).reshape(shape)
    cfg = table("g_five_speed_friction", (5, 4))
    lo, hi = table("g_five_speed_friction_range_rad_s", (2,))
    k16, k48 = table("g_five_speed_friction_knots_rad_s", (2,))
    load = table("g_five_speed_friction_j2", (2,))
    z, reaches, nominal_g = load_features(q)
    bend = z[:, :, 2]*np.array([SCENE[i:, -2].sum()*9.81 for i in range(5)])*reaches
    speed = np.clip(abs(v), lo, hi)
    loga = (cfg[:, 0]+cfg[:, 1]*np.log(speed/lo)+
            cfg[:, 2]*np.maximum(0, np.log(speed/k16))+
            cfg[:, 3]*np.maximum(0, np.log(speed/k48)))
    loga[:, 1] += load[0]*bend[:, 1]+load[1]*abs(nominal_g[:, 1])
    smooth = HW[:, 4].copy()
    smooth[0] = float(np.float32(re.search(
        r"g_five_j1_active_friction_smooth_rad_s\s*=\s*([-+.\deE]+)f?\s*;", text)[1]))
    result = np.exp(loga)*np.tanh(v/smooth)
    if not np.isfinite(result).all():
        raise ValueError("Nonfinite friction demand")
    return result[0] if scalar else result


def normalize_points(points):
    points = list(points)
    if not 1 <= len(points) <= CAPACITY:
        raise ValueError(f"Expected 1..{CAPACITY} complete future states")
    checked, previous = [], 0
    for point in points:
        at = point["at_ms"]
        if (not isinstance(at, int) or isinstance(at, bool) or
                not previous+2 <= at <= 120000):
            raise ValueError("Knot milliseconds must increase within the original duration")
        row = dict(at_ms=at)
        for name in FIELDS:
            values = [float(v) for v in point[name]]
            if len(values) != 5 or not all(map(math.isfinite, values)):
                raise ValueError("Expected five finite q/v/a components")
            try:
                row[name] = list(struct.unpack("<5f", struct.pack("<5f", *values)))
            except (OverflowError, struct.error) as exc:
                raise ValueError("Knot does not fit finite float32") from exc
            if not all(map(math.isfinite,row[name])):
                raise ValueError("Knot overflows finite float32")
        checked.append(row)
        previous = at
    if previous < 100 or any(v != 0 for name in FIELDS[1:] for v in checked[-1][name]):
        raise ValueError("Original minimum duration and zero final v/a are required")
    return checked


def pack_point(point):
    """Canonical 64-byte LE point; caller passes an already normalized knot."""
    return struct.pack("<I15f", point["at_ms"], *(v for name in FIELDS for v in point[name]))

def relative_points(points, origin_deg):
    """Same one-time KEY rebase as production; not a moving anchor or clamp."""
    points=normalize_points(points)
    origin=[float(v) for v in origin_deg]
    if len(origin)!=5 or not all(map(math.isfinite,origin)):
        raise ValueError("Expected five finite captured origin degrees")
    first=points[0]["position_deg"]
    return normalize_points([dict(p,position_deg=[q+(x-base) for q,x,base in
        zip(origin,p["position_deg"],first)]) for p in points])


def trajectory_hash(points, program=None):
    value = 2166136261
    p = normalize_program(program)
    if p["kind"]:
        for byte in pack_program(p):
            value = ((value ^ byte)*16777619) & 0xffffffff
    for point in normalize_points(points):
        for byte in pack_point(point):
            value = ((value ^ byte)*16777619) & 0xffffffff
    return value


class _Point(ct.Structure):
    _fields_ = [("at_ms",ct.c_uint32)]+[(name,ct.c_float*5) for name in FIELDS]


class _Program(ct.Structure):
    _fields_ = [("kind", ct.c_uint32), ("cycles", ct.c_uint32),
                ("amplitude_rad", ct.c_float*5)]+[(name, ct.c_float) for name in PROGRAM_FIELDS[1:]]


class RuckigTrajectory:
    """Native SAME Mode/config/Ruckig as MCU. Quantized only to its 1ms clock.

    One caller-owned profile set per object, no shared mutable planner. Building
    this library never enables a motor; a plan object never opens a USB/SWD link.
    """
    def __init__(self, origin_deg, points, library=DEFAULT_NATIVE, origin_velocity_rad_s=None,
                 program=None):
        import numpy as np
        self.np = np
        self.points = normalize_points(points)
        self.program = normalize_program(program)
        if self.program["kind"] != 2 and len(self.points) > RUCKIG_CAPACITY:
            raise ValueError("Legacy planners retain their 32-point cache limit")
        origin = np.asarray(origin_deg, float)
        if origin.shape != (5,) or not np.isfinite(origin).all():
            raise ValueError("Expected finite captured origin")
        velocity=np.zeros(5) if origin_velocity_rad_s is None else np.asarray(origin_velocity_rad_s,float)
        if velocity.shape!=(5,) or not np.isfinite(velocity).all():
            raise ValueError("Expected five finite captured velocities")
        self.library = Path(library).resolve()
        self._dll_directory = os.add_dll_directory("C:/msys64/ucrt64/bin") if os.name=="nt" else None
        self.dll = ct.CDLL(str(self.library))
        self.dll.FiveRuckig_StateBytes.restype = ct.c_size_t
        self.dll.FiveRuckig_Version.restype = ct.c_uint32
        if self.dll.FiveRuckig_Version()!=0x594c5302:
            raise ValueError("Native trajectory ABI mismatch")
        dp = ct.POINTER(ct.c_double);up = ct.POINTER(ct.c_uint32)
        self.dll.FiveRuckig_Prepare.argtypes = [ct.c_void_p,dp,dp,ct.POINTER(_Point),
                                               ct.c_uint,up,up]
        self.dll.FiveRuckig_Prepare.restype = ct.c_bool
        self.dll.FiveRuckig_SampleBatch.argtypes = [ct.c_void_p,up,ct.c_size_t,dp,dp,dp]
        self.dll.FiveRuckig_SampleBatch.restype = ct.c_bool
        self.dll.FiveRuckig_Limits.argtypes = [dp]
        self.dll.FiveRuckig_Limits.restype = None
        self.state = (ct.c_double*((self.dll.FiveRuckig_StateBytes()+7)//8))()
        data = (_Point*len(self.points))()
        for target,p in zip(data,self.points):
            target.at_ms=p["at_ms"]
            for name in FIELDS:
                getattr(target,name)[:]=p[name]
        duration=ct.c_uint32();knots=(ct.c_uint32*CAPACITY)()
        arguments = [self.state, (ct.c_double*5)(*origin), (ct.c_double*5)(*velocity), data, len(data)]
        if self.program["kind"]:
            if not hasattr(self.dll, "FiveRuckig_ProgramVersion"):
                raise ValueError("Native library lacks common-progress support")
            self.dll.FiveRuckig_ProgramVersion.restype = ct.c_uint32
            if self.dll.FiveRuckig_ProgramVersion() != 0x594c5303:
                raise ValueError("Native program ABI mismatch")
            native_program = _Program.from_buffer_copy(pack_program(self.program))
            self.dll.FiveRuckig_PrepareProgram.argtypes = [
                ct.c_void_p, dp, dp, ct.POINTER(_Point), ct.c_uint, ct.POINTER(_Program), up, up]
            self.dll.FiveRuckig_PrepareProgram.restype = ct.c_bool
            function = self.dll.FiveRuckig_PrepareProgram
            arguments.append(ct.byref(native_program))
        else:
            function = self.dll.FiveRuckig_Prepare
        if not function(*arguments, ct.byref(duration), knots):
            raise ValueError("Ruckig state/limits/travel infeasible; no motion")
        self.duration_ms=duration.value
        self.knot_ms=list(knots)[:len(data)]
        self.times=np.r_[0,self.knot_ms]*.001
        self.limits=np.empty((5,3),float)
        self.dll.FiveRuckig_Limits(self.limits.ctypes.data_as(dp))

    def sample(self, elapsed_s):
        np = self.np
        scalar = np.ndim(elapsed_s) == 0
        elapsed = np.atleast_1d(np.asarray(elapsed_s, float))
        if elapsed.ndim!=1 or not np.isfinite(elapsed).all():
            raise ValueError("Expected finite one-dimensional trajectory times")
        ms=np.ascontiguousarray(np.rint(np.clip(elapsed,0,self.times[-1])*1000),dtype=np.uint32)
        q,v,a=[np.empty((len(ms),5),float) for _ in range(3)]
        dp=ct.POINTER(ct.c_double)
        if not self.dll.FiveRuckig_SampleBatch(self.state,ms.ctypes.data_as(ct.POINTER(ct.c_uint32)),
                len(ms),*(x.ctypes.data_as(dp) for x in (q,v,a))):
            raise ValueError("Native Ruckig sample rejected")
        return (q[0], v[0], a[0]) if scalar else (q, v, a)

    def tick(self, elapsed_ms, measured_deg, measured_velocity_rad_s):
        """No hardware: drive the real Mode's feedback-dependent lifecycle."""
        np = self.np
        if type(elapsed_ms) is not int or not 0 <= elapsed_ms < 2**32:
            raise ValueError("Expected unsigned elapsed milliseconds")
        position = np.ascontiguousarray(measured_deg, dtype=float)
        velocity = np.ascontiguousarray(measured_velocity_rad_s, dtype=float)
        if (position.shape != (5,) or velocity.shape != (5,) or
                not np.isfinite(position).all() or not np.isfinite(velocity).all()):
            raise ValueError("Expected five finite measured positions and velocities")
        dp = ct.POINTER(ct.c_double)
        function = self.dll.FiveRuckig_Tick
        function.argtypes = [ct.c_void_p, ct.c_uint32, dp, dp, dp, dp, dp, ct.POINTER(ct.c_uint32)]
        function.restype = ct.c_int
        q, v, a = [np.empty(5, float) for _ in range(3)]
        duration = ct.c_uint32()
        flags = function(self.state, elapsed_ms, position.ctypes.data_as(dp), velocity.ctypes.data_as(dp),
                         *(x.ctypes.data_as(dp) for x in (q, v, a)), ct.byref(duration))
        if flags < 0:
            raise ValueError("Native feedback lifecycle rejected input")
        self.duration_ms = duration.value
        if self.program["kind"] == 2 and flags & 512:
            first = self.points[0]["at_ms"]
            action = duration.value-(self.points[-1]["at_ms"]-first)
            self.knot_ms = [action+p["at_ms"]-first for p in self.points]
            self.times = np.r_[0, self.knot_ms]*.001
        return dict(position_deg=q, velocity_rad_s=v, acceleration_rad_s2=a,
                    stage=flags & 255, finished=bool(flags & 256),
                    timing_confirmed=bool(flags & 512), duration_ms=duration.value)
