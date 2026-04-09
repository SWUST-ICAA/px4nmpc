import math
import pathlib
import sys
import unittest

import numpy as np


SCRIPT_DIR = pathlib.Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import trajectory_library


class FigureEightTrajectoryTests(unittest.TestCase):
    def test_figure_eight_crosses_lateral_center_at_x_extrema(self) -> None:
        center = np.array([0.0, 0.0, -1.5], dtype=float)
        period_s = 6.0
        x_amplitude = 10.0
        y_amplitude = 5.0

        position_ned, velocity_ned, _ = trajectory_library.figure_eight_ned(
            period_s / 4.0,
            x_amplitude,
            y_amplitude,
            period_s,
            center,
            center[2],
        )

        self.assertAlmostEqual(position_ned[0], center[0] + x_amplitude, places=6)
        self.assertAlmostEqual(position_ned[1], center[1], places=6)
        self.assertAlmostEqual(velocity_ned[0], 0.0, places=6)
        self.assertLess(velocity_ned[1], 0.0)

    def test_ramp_profile_scales_reference_derivatives_from_rest(self) -> None:
        center = np.array([0.0, 0.0, -1.5], dtype=float)
        period_s = 6.0
        x_amplitude = 10.0
        y_amplitude = 5.0

        path_time_s, path_time_rate, path_time_accel = trajectory_library.ramped_path_profile(
            elapsed_s=0.0,
            speed_ramp_time_s=10.0,
        )
        _, velocity_path, acceleration_path = trajectory_library.figure_eight_ned(
            path_time_s,
            x_amplitude,
            y_amplitude,
            period_s,
            center,
            center[2],
        )
        velocity_ned, acceleration_ned = trajectory_library.apply_time_reparameterization(
            velocity_path,
            acceleration_path,
            path_time_rate,
            path_time_accel,
        )

        np.testing.assert_allclose(velocity_ned, np.zeros(3), atol=1e-9)
        np.testing.assert_allclose(acceleration_ned, np.zeros(3), atol=1e-9)


if __name__ == "__main__":
    unittest.main()
