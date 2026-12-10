"""Finite offline preset audit using the same production native Ruckig path."""
import argparse
import hashlib
import itertools
import json
from pathlib import Path
import numpy as np
from five_trajectory import RuckigTrajectory, normalize_points, relative_points, reference_friction, trajectory_hash
from five_happy_motion import Geometry, CAPS
from five_identify import HW
from five_gravity_residual_report import support_gravity
from five_inertia_identify import nominal_torque
from lookaround_preset import load_preset


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    for name in ("preset","firmware","native","report"):
        cli.add_argument("--"+name,type=Path,required=True)
    cli.add_argument("--origin",type=float,nargs=5,help="Explicit software-degree KEY pose for this finite audit")
    cli.add_argument("--entry-cases",type=int,choices=(0,64),default=64)
    cli.add_argument("--velocity",type=float,nargs=5,default=[0]*5)
    cli.add_argument("--reuse-cad-from",type=Path)
    cli.add_argument("--prior-native",type=Path)
    args=cli.parse_args()
    template,program=load_preset(args.preset)
    anchor=np.array(args.origin if args.origin else template[0]["position_deg"])
    points=template if program["kind"]==2 else relative_points(template,anchor)
    curve=RuckigTrajectory(anchor,points,library=args.native,program=program,
                           origin_velocity_rad_s=args.velocity)
    entry_seconds=curve.times[1]
    if program["kind"]==1:
        from five_cruise_plan import velocity_transition
        entry_seconds=sum(t for t,_ in velocity_transition(0,program["velocity_rad_s"],
            program["acceleration_rad_s2"],program["jerk_rad_s3"]))+2*program["half_window_s"]
    q,v,a=curve.sample(np.arange(0,curve.duration_ms+1,2)*.001)
    prior = None
    if args.reuse_cad_from or args.prior_native:
        if not (args.reuse_cad_from and args.prior_native):
            raise ValueError("CAD reuse requires both prior report and frozen prior native kernel")
        prior=json.loads(args.reuse_cad_from.read_text(encoding="utf-8"))
        if (prior["native_library_sha256"]!=hashlib.sha256(args.prior_native.read_bytes()).hexdigest() or
                prior["preset_sha256"]!=hashlib.sha256(args.preset.read_bytes()).hexdigest() or
                prior["captured_origin_deg"]!=anchor.tolist() or
                prior["captured_velocity_rad_s"]!=args.velocity or
                prior["sampled_entry_cases"]!=args.entry_cases):
            raise ValueError("Prior CAD inputs are not bound to this audit")
        old=RuckigTrajectory(anchor,points,library=args.prior_native,program=program,
                             origin_velocity_rad_s=args.velocity)
        if old.duration_ms!=curve.duration_ms or not all(np.array_equal(x,y) for x,y in zip(
                (q,v,a),old.sample(np.arange(0,curve.duration_ms+1,2)*.001))):
            raise ValueError("New main reference differs; CAD must be rerun")
    assert np.all(np.max(abs(v),axis=0)<=curve.limits[:,0]+1e-5)
    assert np.all(np.max(abs(a),axis=0)<=curve.limits[:,1]+1e-5)
    assert np.all(np.max(abs(np.diff(a,axis=0)/.002),axis=0)<=curve.limits[:,2]+1e-3)
    def torque(q,v,a):
        cad=np.deg2rad(q+HW[:,6]);zero=np.zeros_like(q);g=support_gravity(cad,clip=False)
        demand=nominal_torque(cad,v,a)-nominal_torque(cad,zero,zero)+g+reference_friction(cad,v)
        assert np.all(np.max(abs(g),axis=0)<=HW[:,5])
        assert np.all(np.max(abs(demand),axis=0)<=CAPS)
        return np.max(abs(demand),axis=0)
    peaks=torque(q,v,a);entry_peak=np.zeros(5);entries=[];accepted=0
    for signs in itertools.product((-1,1),repeat=5) if args.entry_cases else ():
        sign=np.array(signs)
        for origin,velocity in ((anchor+sign*2.95,None),(anchor+sign*2.5,sign*.02)):
            entry=RuckigTrajectory(origin,template if program["kind"]==2 else relative_points(template,origin),library=args.native,
                                  origin_velocity_rad_s=velocity,program=program)
            seconds=max(.002,entry.knot_ms[0]*.001-1) if program["kind"]==2 else entry_seconds
            eq,ev,ea=entry.sample(np.linspace(0,seconds,101))
            if prior is not None:
                old=RuckigTrajectory(origin,template if program["kind"]==2 else relative_points(template,origin),
                    library=args.prior_native,origin_velocity_rad_s=velocity,program=program)
                if old.duration_ms!=entry.duration_ms or not all(np.array_equal(x,y) for x,y in zip(
                        (eq,ev,ea),old.sample(np.linspace(0,seconds,101)))):
                    raise ValueError("New entry reference differs; CAD must be rerun")
            accepted+=1;entry_peak=np.maximum(entry_peak,torque(eq,ev,ea))
            entries.extend(eq[::25]+HW[:,6])
    with Geometry() as geometry:
        model=geometry.source
        if prior is not None:
            if model!=prior["model"]:
                raise ValueError("CAD model or installation policy changed; cannot reuse")
            nominal,approach=prior["nominal_CAD"],prior["entry_CAD"]
        else:
            nominal=geometry.check([[x.tolist(),x.tolist()] for x in q[::10]+HW[:,6]])
            approach=geometry.check([[x.tolist(),x.tolist()] for x in entries])
    if nominal["witness"] is not None or approach["witness"] is not None:
        raise ValueError("Finite CAD sample has a collision witness")
    report=dict(firmware_sha256=hashlib.sha256(args.firmware.read_bytes()).hexdigest(),
        preset_sha256=hashlib.sha256(args.preset.read_bytes()).hexdigest(),
        native_library_sha256=hashlib.sha256(args.native.read_bytes()).hexdigest(),
        count=len(points),program=program,template_fnv1a32=trajectory_hash(template,program),
        rebased_fnv1a32=trajectory_hash(points,program),
        captured_origin_deg=anchor.tolist(),nominal_duration_ms=curve.duration_ms,
        reference_samples=len(q),model=model,nominal_CAD=nominal,entry_CAD=approach,
        sampled_entry_cases=args.entry_cases,rebased_entry_cases=accepted,
        captured_velocity_rad_s=args.velocity,
        action_first_deg=curve.sample(curve.knot_ms[0]*.001)[0].tolist(),
        nominal_zero_tracking_error_peak_nm=peaks.tolist(),entry_zero_tracking_error_peak_nm=entry_peak.tolist(),
        continuous_collision_proof=False,hardware_motion_sent=False)
    if prior is not None:
        report["cad_reused_from_sha256"]=hashlib.sha256(args.reuse_cad_from.read_bytes()).hexdigest()
        report["all_main_and_64_entry_qva_identical_to_prior_native"]=True
    with args.report.open("x",encoding="utf-8") as output:
        json.dump(report,output,indent=2,allow_nan=False)
    print(json.dumps(report,indent=2))


if __name__=="__main__":
    main()
