"""Pure offline tests; never open a device."""
from pathlib import Path
import sys
import unittest

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from five_cruise_plan import (SmoothedCurve, make_raw, velocity_transition,
                              verify_kinematics, integrate, continuous_extrema_check, program_points)
from five_trajectory import RuckigTrajectory, default_program, pack_program, unpack_program, trajectory_hash
from lookaround_preset import COMMON_ANCHOR


class CruisePlanTests(unittest.TestCase):
    def test_native_program_matches_independent_full_curve_and_parameter_binding(self):
        for cycles in (1,3,17,26):
            p=default_program();p["cycles"]=cycles
            self.assertEqual(unpack_program(pack_program(p)),p)
            points=program_points(p,COMMON_ANCHOR)
            native=RuckigTrajectory(COMMON_ANCHOR,points,program=p)
            times=np.arange(0,native.duration_ms+1,2)*.001
            q,v,a=native.sample(times)
            curve=SmoothedCurve(make_raw(p["velocity_rad_s"],p["acceleration_rad_s2"],
                p["jerk_rad_s3"],cycles=cycles),p["half_window_s"])
            scalar=curve.sample(times);ratio=2*np.array(p["amplitude_rad"])
            expected_q=np.array(points[0]["position_deg"])+scalar[:,:1]*ratio*180/np.pi
            np.testing.assert_allclose(q,expected_q,rtol=0,atol=2e-10)
            np.testing.assert_allclose(v,scalar[:,1:2]*ratio,rtol=0,atol=4e-8)
            np.testing.assert_allclose(a,scalar[:,2:3]*ratio,rtol=0,atol=8e-8)
            self.assertNotEqual(trajectory_hash(points,p),trajectory_hash(points))
        broken=[dict(row) for row in points]
        broken[1]=dict(broken[1],velocity_rad_s=[0]*5)
        with self.assertRaises(ValueError):
            RuckigTrajectory(COMMON_ANCHOR,broken,program=p)

    def test_native_captures_nonzero_velocity_with_consistent_entry_and_limits(self):
        p=default_program();points=program_points(p,COMMON_ANCHOR)
        v0=np.array([.007,-.011,.009,-.004,.005],np.float32).astype(float)
        native=RuckigTrajectory(COMMON_ANCHOR,points,program=p,origin_velocity_rad_s=v0)
        times=np.arange(0,1001)*.001
        q,v,a=native.sample(times)
        np.testing.assert_allclose(v[0],v0,rtol=0,atol=0)
        np.testing.assert_allclose(a[0],0,atol=0)
        np.testing.assert_allclose((q[2:]-q[:-2])*np.pi/180/.002,v[1:-1],atol=2e-6)
        self.assertTrue(np.all(np.max(abs(np.diff(a,axis=0)/.001),axis=0)<=native.limits[:,2]+.002))
        final=native.sample(native.duration_ms*.001)
        np.testing.assert_allclose(final[0],points[0]["position_deg"],atol=1e-9)
        np.testing.assert_allclose(final[1:],0,atol=0)
        p["amplitude_rad"][4]=.1
        with self.assertRaises(ValueError):
            RuckigTrajectory(COMMON_ANCHOR,program_points(p,COMMON_ANCHOR),program=p)

    def test_initial_velocity_bernstein_bounds_are_outward(self):
        points=np.array([0,1/7,2/7,3/7,0,0,0,0.])
        for bound in (.227,1.,5.034,26.645):
            pieces=[points]
            for _ in range(5):
                divided=[]
                for piece in pieces:
                    left,right=[piece[0]],[piece[-1]]
                    while len(piece)>1:
                        piece=(piece[:-1]+piece[1:])/2
                        left.append(piece[0]);right.append(piece[-1])
                    divided.extend((np.array(left),np.array(right[::-1])))
                pieces=divided
            self.assertLessEqual(max(np.max(abs(piece)) for piece in pieces),bound)
            points=(len(points)-1)*np.diff(points)

    def test_transition_matches_triangular_and_acceleration_limited_integrals(self):
        for v0, v1, a, j in ((0., .1, 1., 4.), (.5, -.5, 1., 4.),
                              (0., .6, 2., 8.)):
            state = np.array([0., v0, 0.])
            for duration, value in velocity_transition(v0, v1, a, j):
                state = integrate(state, duration, value)
            np.testing.assert_allclose(state[1:], [v1, 0.], atol=1e-12)

    def test_post_smoothing_preserves_origin_range_derivatives_and_turn_count(self):
        curve = SmoothedCurve(make_raw(.5, 1., 4., cycles=3), .06)
        check = verify_kinematics(curve)
        self.assertTrue(check["passed"])
        self.assertEqual(check["sign_reversals"], 6)
        np.testing.assert_allclose(curve.sample([-1., curve.duration+1.]), 0., atol=1e-12)
        t, grid = curve.grid(.002)
        # Independent grid/continuous evaluation must agree.
        np.testing.assert_allclose(curve.sample(t[::113]), grid[::113], atol=2e-10)
        for row in curve.raw.segments:
            for boundary in (row[0], row[0]+curve.width):
                near = curve.sample([boundary-1e-8, boundary+1e-8])
                self.assertLess(abs(near[1, 3]-near[0, 3]), 1e-5)
        self.assertEqual(check["metrics"]["zero_velocity_dwell_s"], 0.)
        self.assertTrue(continuous_extrema_check(curve)["passed"])

    def test_rejects_unfit_excursion_and_bad_inputs(self):
        for args in ((.8, .1, .1), (0., 1., 4.), (np.nan, 1., 4.)):
            with self.assertRaises(ValueError):
                make_raw(*args)
        with self.assertRaises(ValueError):
            SmoothedCurve(make_raw(.5, 1., 4., cycles=1), -.02)


if __name__ == "__main__":
    unittest.main()
