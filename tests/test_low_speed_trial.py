"""Offline-only residual output rules; no native library or motor access."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from trial_low_speed_control import LowSpeedIntegral


class LowSpeedIntegralTests(unittest.TestCase):
    def controller(self, **options):
        return LowSpeedIntegral(np.ones(5)*2, np.ones(5)*.1,
                                np.ones(5), np.ones(5)*.0002, **options)

    def test_new_trial_and_position_quantization_do_not_create_bias(self):
        control = self.controller()
        for _ in range(100):
            np.testing.assert_array_equal(
                control.step(np.ones(5)*.0001, np.zeros(5), np.zeros(5),
                             np.zeros(5), .002), np.zeros(5))

    def test_high_speed_stall_is_not_classified_as_low_speed(self):
        control = self.controller()
        for _ in range(100):
            control.step(np.ones(5), np.ones(5)*.2, np.zeros(5), np.zeros(5), .002)
        np.testing.assert_array_equal(control.bias, np.zeros(5))

    def test_unexpected_fast_measurement_prevents_integral_growth(self):
        control = self.controller()
        for _ in range(100):
            control.step(np.ones(5), np.zeros(5), np.ones(5)*.2, np.zeros(5), .002)
        np.testing.assert_array_equal(control.bias, np.zeros(5))

    def test_saturated_bias_has_no_hidden_windup_and_can_immediately_unwind(self):
        control = self.controller()
        for _ in range(2000):
            control.step(np.ones(5), np.zeros(5), np.zeros(5), np.zeros(5), .002)
        np.testing.assert_allclose(control.bias, .1)
        after = control.step(-np.ones(5), np.zeros(5), np.zeros(5), np.zeros(5), .002)
        self.assertTrue(np.all(after < .1))
        self.assertTrue(np.all(after >= .1-control.slew*.002-1e-15))

    def test_positive_and_negative_total_budget_stop_accumulation(self):
        for sign in (-1, 1):
            control = self.controller()
            base = np.ones(5)*sign*.999
            for _ in range(1000):
                control.step(np.ones(5)*sign, np.zeros(5), np.zeros(5), base, .002)
            np.testing.assert_allclose(control.bias, sign*.001, atol=1e-15)
            self.assertTrue(np.all(abs(base+control.bias) <= 1+1e-15))

    def test_speed_blend_and_reversal_bound_every_increment(self):
        control = self.controller()
        previous = control.bias.copy()
        for k in range(2000):
            speed = .0001*k if k < 1000 else .0001*(2000-k)
            error = np.ones(5)*(1 if k < 1000 else -1)
            current = control.step(error, np.ones(5)*speed, np.zeros(5), np.zeros(5), .002)
            self.assertTrue(np.all(abs(current-previous) <= control.slew*.002+1e-15))
            previous = current

    def test_high_speed_releases_existing_bias_without_reset_jump(self):
        control = self.controller()
        for _ in range(400):
            control.step(np.ones(5), np.zeros(5), np.zeros(5), np.zeros(5), .002)
        first = control.bias.copy()
        after = control.step(np.ones(5), np.ones(5)*.2, np.zeros(5), np.zeros(5), .002)
        self.assertTrue(np.all(after > 0))
        self.assertTrue(np.all(abs(after-first) <= control.slew*.002+1e-15))
        for _ in range(2000):
            control.step(np.ones(5), np.ones(5)*.2, np.zeros(5), np.zeros(5), .002)
        self.assertTrue(np.all(abs(control.bias) < 1e-7))

    def test_invalid_observation_is_transactional(self):
        control = self.controller()
        control.step(np.ones(5), np.zeros(5), np.zeros(5), np.zeros(5), .002)
        previous = control.bias.copy()
        for bad in (float("nan"), float("inf")):
            error = np.ones(5)
            error[-1] = bad
            with self.assertRaises(ValueError):
                control.step(error, np.zeros(5), np.zeros(5), np.zeros(5), .002)
            np.testing.assert_array_equal(control.bias, previous)

    def test_invalid_time_step_and_baseline_do_not_advance_state(self):
        control = self.controller()
        for dt in (0, -.002, .1, float("nan")):
            with self.assertRaises(ValueError):
                control.step(np.ones(5), np.zeros(5), np.zeros(5), np.zeros(5), dt)
        with self.assertRaises(ValueError):
            control.step(np.ones(5), np.zeros(5), np.zeros(5), np.ones(5)*1.01, .002)
        np.testing.assert_array_equal(control.bias, np.zeros(5))

    def test_incompatible_budget_and_slew_reject_without_clipping_baseline(self):
        control = self.controller()
        for _ in range(1000):
            control.step(np.ones(5), np.zeros(5), np.zeros(5), np.zeros(5), .002)
        previous = control.bias.copy()
        with self.assertRaisesRegex(ValueError, "incompatible"):
            control.step(np.ones(5), np.zeros(5), np.zeros(5), np.ones(5)*.999, .002)
        np.testing.assert_array_equal(control.bias, previous)

    def test_reset_only_clears_experiment_state(self):
        control = self.controller()
        control.step(np.ones(5), np.zeros(5), np.zeros(5), np.zeros(5), .002)
        control.reset()
        np.testing.assert_array_equal(control.bias, np.zeros(5))

    def test_invalid_settings_are_rejected(self):
        with self.assertRaises(ValueError):
            self.controller(speed_band=(.02, .02))
        with self.assertRaises(ValueError):
            self.controller(release_s=0)


if __name__ == "__main__":
    unittest.main()
