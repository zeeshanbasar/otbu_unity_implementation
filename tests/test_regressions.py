import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from barriers import _select_peak
from divert import divert
from landing import evaluate_landing
from rk45 import rk45


class TerrainPeakTests(unittest.TestCase):
    def test_selects_highest_actual_peak_pixel(self):
        x = np.arange(5.0)
        y = np.arange(4.0)
        z = np.zeros((4, 5))
        z[1, 1] = 12.0
        z[2, 4] = 20.0
        maxima = np.zeros_like(z, dtype=bool)
        maxima[1, 1] = True
        maxima[2, 4] = True
        np.testing.assert_allclose(
            _select_peak(x, y, z, h=5, maxima_mask=maxima),
            [4.0, 2.0, 20.0],
        )

    def test_falls_back_to_global_max_when_no_h_maximum_exists(self):
        x = np.arange(2.0)
        y = np.arange(2.0)
        z = np.array([[1.0, 2.0], [3.0, 4.0]])
        np.testing.assert_allclose(
            _select_peak(x, y, z, h=10, maxima_mask=np.zeros_like(z)),
            [1.0, 1.0, 4.0],
        )


class DivertTests(unittest.TestCase):
    def test_inactive_canyon_axis_has_zero_finite_diversion(self):
        distance, diversion = divert([1.0, 2.0, 3.0], [np.inf, 1.0, 2.0])
        self.assertTrue(np.isinf(distance[0]))
        self.assertEqual(diversion[0], 0.0)
        self.assertTrue(np.all(np.isfinite(diversion)))


class IntegratorTests(unittest.TestCase):
    def test_callback_runs_only_for_accepted_steps(self):
        derivative_calls = 0
        accepted = []

        def derivative(t, y):
            nonlocal derivative_calls
            derivative_calls += 1
            return np.ones_like(y)

        _, _, info = rk45(
            derivative,
            0.0,
            np.zeros(10),
            np.zeros(3),
            0.01,
            h=0.001,
            on_accepted_step=lambda t, y: accepted.append(t),
            return_info=True,
        )
        self.assertEqual(len(accepted), info["accepted_steps"])
        self.assertGreater(derivative_calls, len(accepted))


class LandingTests(unittest.TestCase):
    def state(self, position, velocity, mass=1600.0, acceleration=(0.0, 0.0, 0.0)):
        return np.array([*position, *velocity, mass, *acceleration], dtype=float)

    def test_success_requires_position_velocity_clearance_mass_and_thrust(self):
        result = evaluate_landing(
            10.0,
            self.state([0.2, 0.0, 100.2], [0.0, 0.0, 0.1]),
            np.array([0.0, 0.0, 100.0]),
            np.zeros(3),
            terrain_height=100.0,
            dry_mass=1455.0,
            max_thrust=31000.0,
            final_time=20.0,
        )
        self.assertTrue(result["success"])
        self.assertEqual(result["reason"], "landed")

    def test_position_only_is_not_success(self):
        result = evaluate_landing(
            20.0,
            self.state([0.0, 0.0, 100.0], [0.0, 0.0, -5.0]),
            np.array([0.0, 0.0, 100.0]),
            np.zeros(3),
            terrain_height=100.0,
            dry_mass=1455.0,
            max_thrust=31000.0,
            final_time=20.0,
        )
        self.assertFalse(result["success"])
        self.assertEqual(result["reason"], "time_limit")

    def test_configured_terminal_clearance_can_represent_the_landing_gate(self):
        result = evaluate_landing(
            10.0,
            self.state([0.0, 0.0, 145.0], [0.0, 0.0, 0.1]),
            np.array([0.0, 0.0, 145.0]),
            np.zeros(3),
            terrain_height=113.75,
            dry_mass=1455.0,
            max_thrust=31000.0,
            final_time=20.0,
            clearance_tolerance=35.0,
        )
        self.assertTrue(result["success"])
        self.assertEqual(result["reason"], "landed")

    def test_below_terrain_is_impact(self):
        result = evaluate_landing(
            1.0,
            self.state([0.0, 0.0, 99.0], [0.0, 0.0, 0.0]),
            np.array([0.0, 0.0, 100.0]),
            np.zeros(3),
            terrain_height=100.0,
            dry_mass=1455.0,
            max_thrust=31000.0,
            final_time=20.0,
        )
        self.assertEqual(result["reason"], "terrain_impact")


if __name__ == "__main__":
    unittest.main()
