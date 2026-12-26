"""Regression checks for tracking a crossing vehicle and committing to one side."""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from crossing_avoidance import CrossingAvoidance, closest_approach


class CrossingAvoidanceTest(unittest.TestCase):
    def moving_vehicle(self):
        guard = CrossingAvoidance(1.35, 0.82, 0.80, 2.0)
        surface = np.array([[-0.14, 0.], [0., 0.], [0.14, 0.]])
        for stamp in (0.0, 0.1, 0.2, 0.3):
            guard.observe(surface + [-1.25 + 1.5 * stamp, 1.85], stamp)
        return guard

    def test_intercept_time(self):
        time, distance = closest_approach(np.array([-1., 2.]), np.array([-1.5, 3.]), 1.35)
        self.assertAlmostEqual(time, 2 / 3)
        self.assertAlmostEqual(distance, 0.)

    def test_pass_keeps_the_trailing_side_when_nav_command_changes(self):
        guard = self.moving_vehicle()
        maneuver = guard.intent(np.zeros(2), np.array([0., 3.0]), 0.3)
        self.assertIsNotNone(maneuver)
        np.testing.assert_allclose(maneuver.away, [-1., 0.])
        self.assertIs(guard.intent(np.array([-0.2, 0.2]), np.array([1.2, 1.5]), 0.45), maneuver)
        self.assertIsNone(guard.intent(np.array([-0.8, 2.5]), np.array([0., 2.]), 0.9))

    def test_predictive_pass_reduces_speed_if_forward_space_is_limited(self):
        guard = self.moving_vehicle()
        maneuver = guard.intent(np.zeros(2), np.array([0., 3.0]), 0.3)
        velocity = guard.choose_velocity(np.zeros(2), maneuver, 3.2, np.array([0., 2.]),
                                         0.3, lambda v: v * min(1., 2.3 / np.linalg.norm(v)))
        self.assertLess(velocity[0], 0.0)
        self.assertLess(np.linalg.norm(velocity), 2.31)
        self.assertGreater(velocity[1], 0.0)

    def test_reacquired_track_does_not_infer_motion_across_a_gap(self):
        guard = self.moving_vehicle()
        surface = np.array([[-0.14, 0.], [0., 0.], [0.14, 0.]])
        guard.observe(surface + [-0.64, 1.85], 0.88)
        self.assertFalse(guard.tracks[0].moving)
        np.testing.assert_allclose(guard.tracks[0].velocity, [0., 0.])

    def test_recently_occluded_side_vehicle_keeps_one_passing_side(self):
        guard = CrossingAvoidance(1.35, 0.82, 0.80, 2.0)
        returns = np.array([[-1.1, 1.9], [-1.0, 1.9], [-0.9, 1.9]])
        guard.observe(returns, 0.0)
        guard.observe(returns, 0.1)
        guard.observe(returns, 0.2)
        guard.observe(np.empty((0, 2)), 0.7)
        maneuver = guard.intent(np.zeros(2), np.array([0., 3.]), 0.7)
        self.assertIsNotNone(maneuver)
        self.assertTrue(maneuver.assumed)
        np.testing.assert_allclose(maneuver.away, [-1., 0.])


if __name__ == '__main__':
    unittest.main()
