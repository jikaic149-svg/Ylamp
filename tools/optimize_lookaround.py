"""Offline, full-horizon C3 quintic fitting; never opens a motor connection.

ponytail: dense NumPy least squares for at most 512 knots, not a new online
planner or QP dependency. Reject infeasible candidates; never clip derivatives.
"""
import csv
import hashlib
import math
from pathlib import Path

import numpy as np
from numpy.polynomial import polynomial as poly

from five_trajectory import DEFAULT_NATIVE, motion_limits, normalize_points

RAD = math.pi/180
# Rows map [q0,v0,a0,q1,v1,a1] to normalized-time quintic coefficients.
HERMITE = np.array([[1, 0, 0, 0, 0, 0],
                    [0, 1, 0, 0, 0, 0],
                    [0, 0, .5, 0, 0, 0],
                    [-10, -6, -1.5, 10, -4, .5],
                    [15, 8, 1.5, -15, 7, -1],
                    [-6, -3, -.5, 6, -3, .5]], float)


def coefficients(q, v, a, times):
    h = np.diff(times)
    ends = np.stack((q[:-1], v[:-1]*h[:, None], a[:-1]*h[:, None]**2,
                     q[1:], v[1:]*h[:, None], a[1:]*h[:, None]**2), axis=1)
    return np.einsum("ij,njk->nki", HERMITE, ends)


def evaluate(c, times, sample, derivative=0):
    sample = np.atleast_1d(np.asarray(sample, float))
    k = np.clip(np.searchsorted(times, sample, side="right")-1, 0, len(c)-1)
    h = np.diff(times)[k]
    x = np.clip((sample-times[k])/h, 0, 1)
    d = poly.polyder(c, m=derivative, axis=2)
    return sum(d[k, :, j]*x[:, None]**j for j in range(d.shape[2]))/h[:, None]**derivative


def extremum(c, derivative=0):
    """Exact polynomial extrema on [0,1], including interval endpoints."""
    d = poly.polyder(c, m=derivative)
    roots = poly.polyroots(poly.polyder(d))
    x = [0., 1.]+[z.real for z in roots if abs(z.imag) < 1e-8 and 0 < z.real < 1]
    values = poly.polyval(x, d)
    return float(min(values)), float(max(values))


def bernstein_bounds(c):
    """Same eight-way positive convex hull used at board upload admission."""
    n = len(c)-1
    low, high = math.inf, -math.inf
    for k in range(8):
        # Restrict to u=(k+x)/8, then power -> Bernstein.
        power = [sum(c[j]*math.comb(j, i)*(k/8)**(j-i)/8**i
                     for j in range(i, n+1)) for i in range(n+1)]
        b = [sum(power[j]*math.comb(i, j)/math.comb(n, j) for j in range(i+1))
             for i in range(n+1)]
        low, high = min(low, *b), max(high, *b)
    return low, high


def read_source(path, *, fit_rest_endpoints=False):
    with Path(path).open(encoding="utf-8-sig", newline="") as source:
        reader = csv.DictReader(source)
        names = [name for name in ("position_deg", "position_offset_deg")
                 if all(f"J{j}_{name}" in (reader.fieldnames or ()) for j in range(1, 6))]
        if len(names) != 1:
            raise ValueError("Expected one complete five-axis position or position_offset column set")
        rows = list(reader)
    t = np.array([float(row["time_s"]) for row in rows])
    q, v, a = [np.array([[float(row[f"J{j}_{name}"]) for j in range(1, 6)]
                        for row in rows])*RAD for name in
               (names[0], "velocity_deg_s", "acceleration_deg_s2")]
    if (len(t) < 3 or not all(np.isfinite(x).all() for x in (t, q, v, a)) or
            t[0] != 0 or np.any(np.diff(t) <= 0) or t[-1] > 119):
        raise ValueError("Expected finite, increasing full CSV starting at zero, at most 119 seconds")
    if np.any(v[[0, -1]] != 0) and not fit_rest_endpoints:
        raise ValueError("Moving CSV endpoints require explicit --fit-rest-endpoints")
    return t, q, v, a


def plateaus(t, q, v):
    result = []
    for axis in range(5):
        same = (abs(np.diff(q[:, axis])) < 1e-12) & (
            np.maximum(abs(v[:-1, axis]), abs(v[1:, axis])) < 1e-12)
        start = None
        runs = []
        for k in range(len(same)+1):
            if k < len(same) and same[k]:
                if start is None:
                    start = k
            elif start is not None:
                if t[k]-t[start] >= .1:
                    runs.append((round(t[start]*1000)/1000,
                                 round(t[k]*1000)/1000, q[start, axis]))
                start = None
        result.append(runs)
    return result


def basis(times, samples, derivative):
    n = len(times)
    out = np.zeros((len(samples), 3*n))
    for k, t in enumerate(samples):
        i = np.clip(np.searchsorted(times, t, side="right")-1, 0, n-2)
        h = times[i+1]-times[i]
        u = np.clip((t-times[i])/h, 0, 1)
        hmap = HERMITE*np.array([1, h, h*h, 1, h, h*h])
        row = np.array([poly.polyval(u, poly.polyder(hmap[:, j], m=derivative))
                        for j in range(6)])/h**derivative
        out[k, 3*i:3*i+6] = row
    return out


def _axis_system(t, q_axis, v_axis, times, axis_rests, pos, vel, jerk_base, c3):
    n = len(times)
    equations = list(c3)
    target = [0.]*len(c3)
    fixed = {0: q_axis[0], n-1: q_axis[-1]}
    for lo, hi, level in axis_rests:
        fixed.update({k: level for k, x in enumerate(times) if lo-1e-8 <= x <= hi+1e-8})
    for k, level in fixed.items():
        for d, value in enumerate((level, 0., 0.)):
            row = np.zeros(3*n)
            row[3*k+d] = 1
            equations.append(row)
            target.append(value)
    equations.extend((basis(times, [times[0]], 3)[0], basis(times, [times[-1]], 3)[0]))
    target.extend((0., 0.))
    e, b = np.asarray(equations), np.array(target)
    scales = np.linalg.norm(e, axis=1)
    e, b = e/scales[:, None], b/scales
    u, s, vh = np.linalg.svd(e, full_matrices=True)
    rank = np.count_nonzero(s > s[0]*1e-10)
    particular = vh[:rank].T@((u[:, :rank].T@b)/s[:rank])
    null = vh[rank:].T
    return dict(e=e, b=b, fixed=fixed, particular=particular, null=null,
                pos_null=pos@null, vel_null=(.04*vel)@null, jerk_null=jerk_base@null,
                pos_rhs=q_axis-pos@particular, vel_rhs=.04*(v_axis-vel@particular),
                jerk_rhs=-(jerk_base@particular))


def _solve_axis(sys_data, seg_weights, n):
    sw = np.repeat(np.sqrt(seg_weights), 3)
    design = np.vstack((sys_data["pos_null"], sys_data["vel_null"], sw[:, None]*sys_data["jerk_null"]))
    y = np.r_[sys_data["pos_rhs"], sys_data["vel_rhs"], sw*sys_data["jerk_rhs"]]
    x = sys_data["particular"]+sys_data["null"]@np.linalg.lstsq(design, y, rcond=None)[0]
    if np.max(abs(sys_data["e"]@x-sys_data["b"])) > 1e-8:
        raise ValueError("Inconsistent rest/continuity constraints")
    # Eliminate numerical residue in exact rest nodes before float32.
    for k, level in sys_data["fixed"].items():
        x[3*k:3*k+3] = (level, 0, 0)
    return x.reshape(n, 3)


def _prepare_basis(t, times):
    n = len(times)
    pos, vel = basis(times, t, 0), basis(times, t, 1)
    # Gauss-Legendre integrates squared quadratic jerk exactly.
    nodes, weights = np.polynomial.legendre.leggauss(3)
    h_all = np.diff(times)
    integral_t = np.concatenate([times[k]+(nodes+1)*h_all[k]/2 for k in range(n-1)])
    integral_w = np.concatenate([weights*h_all[k]/2 for k in range(n-1)])
    jerk = basis(times, integral_t, 3)*np.sqrt(integral_w)[:, None]
    c3 = []
    for k in range(1, n-1):
        # One-sided samples are essential: no finite-difference jerk estimate.
        left = basis(times[:k+1], [times[k]], 3)[0]
        right = basis(times[k:], [times[k]], 3)[0]
        row = np.zeros(3*n)
        row[:3*(k+1)] += left
        row[3*k:] -= right
        c3.append(row)
    return pos, vel, jerk, c3


def fit(t, q, v, times, rests, weight):
    """Future boundary/rest constraints propagate across the whole motion."""
    n = len(times)
    pos, vel, jerk, c3 = _prepare_basis(t, times)
    w_arr = np.broadcast_to(np.asarray(weight, float), (5, n-1))
    fitted = []
    for axis in range(5):
        sys_data = _axis_system(t, q[:, axis], v[:, axis], times, rests[axis], pos, vel, jerk, c3)
        fitted.append(_solve_axis(sys_data, w_arr[axis], n))
    return np.stack(fitted, axis=1)


def fit_adaptive(t, q, v, times, rests, limits, *, base_weight=1e-6, max_iter=20):
    """Per-axis, per-segment local reweighting: only smooths violating segments."""
    n = len(times)
    h_all = np.diff(times)
    pos, vel, jerk, c3 = _prepare_basis(t, times)
    fitted = []
    weight_summary = []
    for axis in range(5):
        sys_data = _axis_system(t, q[:, axis], v[:, axis], times, rests[axis], pos, vel, jerk, c3)
        seg_w = np.full(n-1, base_weight, float)
        lim_v, lim_a, lim_j = limits[axis]
        best_xr = None
        for it in range(max_iter):
            xr = _solve_axis(sys_data, seg_w, n)
            qf = np.float32(xr[:, 0]/RAD).astype(float)*RAD
            vf = np.float32(xr[:, 1]).astype(float)
            af = np.float32(xr[:, 2]).astype(float)
            c = coefficients(qf[:, None], vf[:, None], af[:, None], times)[:, 0, :]
            ratios = np.zeros(n-1)
            for k in range(n-1):
                hk = h_all[k]
                r_max = 0.
                for d, lim_d in ((1, lim_v), (2, lim_a), (3, lim_j)):
                    lo, hi = bernstein_bounds(poly.polyder(c[k], m=d)/hk**d)
                    r_max = max(r_max, abs(lo)/lim_d, abs(hi)/lim_d)
                ratios[k] = r_max
            if float(ratios.max()) <= 1.0:
                best_xr = xr
                weight_summary.append(dict(axis=axis+1, iterations=it+1,
                    min_weight=float(seg_w.min()), max_weight=float(seg_w.max())))
                break
            boost = np.ones(n-1)
            for k in np.where(ratios > .98)[0]:
                fac = max(1.6, (ratios[k]/.95)**2.2)
                for nb, decay in ((-2, .35), (-1, .65), (0, 1.), (1, .65), (2, .35)):
                    j = k+nb
                    if 0 <= j < n-1:
                        boost[j] = max(boost[j], 1.+(fac-1.)*decay)
            seg_w = np.minimum(seg_w*boost, 10.)
        if best_xr is None:
            return None, weight_summary
        fitted.append(best_xr)
    return np.stack(fitted, axis=1), weight_summary


def verify(points, source, library=DEFAULT_NATIVE):
    limits = motion_limits(library)
    t, q, v, a = source
    times = np.array([p["at_ms"]-2 for p in points])*.001
    nq = np.array([p["position_deg"] for p in points])*RAD
    nv, na = [np.array([p[name] for p in points]) for name in
              ("velocity_rad_s", "acceleration_rad_s2")]
    c = coefficients(nq, nv, na, times)
    bounds, hulls = np.zeros((5, 3)), np.zeros((5, 3))
    extent = np.c_[np.full(5, math.inf), np.full(5, -math.inf)]
    jerk_jump = np.zeros(5)
    for k, segment in enumerate(c):
        h = times[k+1]-times[k]
        for axis in range(5):
            lo, hi = extremum(segment[axis])
            extent[axis, 0] = min(extent[axis, 0], lo)
            extent[axis, 1] = max(extent[axis, 1], hi)
            for d in range(1, 4):
                lo, hi = extremum(segment[axis], d)
                bounds[axis, d-1] = max(bounds[axis, d-1], abs(lo)/h**d, abs(hi)/h**d)
                lo, hi = bernstein_bounds(poly.polyder(segment[axis], m=d)/h**d)
                hulls[axis, d-1] = max(hulls[axis, d-1], abs(lo), abs(hi))
        jr = np.array([poly.polyval(1, poly.polyder(x, m=3)) for x in segment])/h**3
        if k:
            jl = np.array([poly.polyder(x, m=3)[0] for x in segment])/h**3
            jerk_jump = np.maximum(jerk_jump, abs(jl-previous))
        previous = jr
    # Continuous maximum error against every original cubic q/v interval.
    error = np.zeros(5)
    for k in range(len(t)-1):
        h = t[k+1]-t[k]
        delta = q[k+1]-q[k]
        original = np.stack((q[k], h*v[k], 3*delta-h*(2*v[k]+v[k+1]),
                             -2*delta+h*(v[k]+v[k+1])), axis=1)
        cuts = np.r_[t[k], times[(times > t[k]) & (times < t[k+1])], t[k+1]]
        for lo, hi in zip(cuts[:-1], cuts[1:]):
            i = np.clip(np.searchsorted(times, (lo+hi)/2)-1, 0, len(c)-1)
            for axis in range(5):
                opt = poly.Polynomial(c[i, axis])(poly.Polynomial(
                    [(lo-times[i])/(times[i+1]-times[i]), (hi-lo)/(times[i+1]-times[i])]))
                raw = poly.Polynomial(original[axis])(poly.Polynomial([(lo-t[k])/h, (hi-lo)/h]))
                low, high = extremum((opt-raw).coef)
                error[axis] = max(error[axis], abs(low), abs(high))
    return dict(max_reference_error_deg=(error/RAD).tolist(),
                peak_v_a_j=bounds.tolist(), admission_v_a_j=hulls.tolist(),
                max_interior_jerk_jump_rad_s3=jerk_jump.tolist(),
                position_extent_deg=(extent/RAD).tolist(),
                source_extent_deg=np.c_[q.min(axis=0)/RAD, q.max(axis=0)/RAD].tolist(),
                limits_v_a_j=[list(axis) for axis in limits])


def _points_from_fit(times, x):
    return normalize_points([dict(at_ms=2+round(at*1000),
        position_deg=(row[:, 0]/RAD).tolist(), velocity_rad_s=row[:, 1].tolist(),
        acceleration_rad_s2=row[:, 2].tolist()) for at, row in zip(times, x)])


def optimize(path, library=DEFAULT_NATIVE, *, fit_rest_endpoints=False):
    source = read_source(path, fit_rest_endpoints=fit_rest_endpoints)
    t, q, v, _ = source
    rests = plateaus(t, q, v)
    milestones = sorted({x for runs in rests for lo, hi, _ in runs for x in (lo, hi)})
    # No near-coincident knots: keep milestone times, drop nearby regular grid.
    grid = [x/1000 for x in range(0, round(t[-1]*1000)+1, 100)
            if all(abs(x/1000-m) >= .045 for m in milestones)]
    times = np.array(sorted(set(grid+milestones+[0., float(t[-1])])))
    limits = motion_limits(library)
    candidates = []
    best = None
    adaptive_summary = None

    # Fast path: try uniform small weight first (keeps gentle motions untouched).
    x0 = fit(t, q, v, times, rests, 1e-5)
    pts0 = _points_from_fit(times, x0)
    rep0 = verify(pts0, source, library=library)
    feas0 = bool(np.all(np.array(rep0["admission_v_a_j"]) <= np.array(rep0["limits_v_a_j"])))
    candidates.append(dict(jerk_weight=1e-5, mode="uniform", feasible=feas0,
                           max_error_deg=max(report_err := rep0["max_reference_error_deg"])))
    if feas0:
        best = (max(report_err), pts0, rep0, 1e-5)
    else:
        # Local per-axis per-segment reweighting avoids over-smoothing the valid body.
        xa, summary = fit_adaptive(t, q, v, times, rests, limits, base_weight=1e-6)
        if xa is not None:
            ptsa = _points_from_fit(times, xa)
            repa = verify(ptsa, source, library=library)
            feasa = bool(np.all(np.array(repa["admission_v_a_j"]) <= np.array(repa["limits_v_a_j"])))
            candidates.append(dict(jerk_weight="adaptive", mode="per-axis-segment",
                                   feasible=feasa, max_error_deg=max(repa["max_reference_error_deg"]),
                                   axes=summary))
            if feasa:
                best = (max(repa["max_reference_error_deg"]), ptsa, repa, "adaptive")
                adaptive_summary = summary

    if best is None:
        for weight in (3e-5, 1e-4, 3e-4, 1e-3, 3e-3, .01):
            x = fit(t, q, v, times, rests, weight)
            points = _points_from_fit(times, x)
            report = verify(points, source, library=library)
            feasible = bool(np.all(np.array(report["admission_v_a_j"]) <=
                                   np.array(report["limits_v_a_j"])))
            candidates.append(dict(jerk_weight=weight, mode="uniform", feasible=feasible,
                                   max_error_deg=max(report["max_reference_error_deg"])))
            if feasible:
                score = max(report["max_reference_error_deg"])
                if best is None or score < best[0]:
                    best = (score, points, report, weight)
                if len([c for c in candidates if c["feasible"]]) >= 2:
                    break
    if best is None:
        raise ValueError(f"No full-duration feasible smooth fit: {candidates}")
    _, points, report, weight = best
    if max(report["max_interior_jerk_jump_rad_s3"]) > .02:
        raise ValueError("Float32 encoding spoils jerk continuity")
    record = dict(format="ylamp-lookaround-v2",
        program=dict(kind=2, cycles=1, amplitude_rad=[0]*5, velocity_rad_s=0,
                     acceleration_rad_s2=0, jerk_rad_s3=0, half_window_s=0),
        source_sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest(),
        source_frames=len(t), source_duration_s=float(t[-1]),
        playback_origin="nearest_feasible_first_pose", reset_hold_ms=1000,
        interpolation="offline-full-horizon-C3-quintic-float32",
        action_duration_ms=points[-1]["at_ms"]-2, jerk_weight=weight,
        optimization_candidates=candidates, validation=report, points=points)
    if adaptive_summary is not None:
        record["adaptive_jerk_weights"] = adaptive_summary
    if fit_rest_endpoints:
        record["endpoint_policy"] = "fit-rest-q-preserved-v-a-j-zero"
        record["source_endpoint_velocity_deg_s"] = (source[2][[0, -1]]/RAD).tolist()
        record["source_endpoint_acceleration_deg_s2"] = (source[3][[0, -1]]/RAD).tolist()
    return record
