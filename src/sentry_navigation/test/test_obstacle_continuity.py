"""Regression checks for rotating-LiDAR visibility and omnidirectional braking."""

import sys
import unittest
from collections import deque
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from geometry_msgs.msg import Twist

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from mid360_scan_accumulator import Mid360ScanAccumulator
from tunnel_nav_proxy import TunnelNavProxy, braking_speed, inside_tunnel, tunnel_forward_limit


class ObstacleContinuityTest(unittest.TestCase):
    def setUp(self):
        self.memory = SimpleNamespace(
            n_bins=720, obstacle_window=4.5, obstacle_buffer=deque(),
            last_obstacle_rays=None, clear_confirm_ns=350_000_000)
        self.memory.project_rays = Mid360ScanAccumulator.project_rays.__get__(self.memory)
        self.origin = np.zeros(3)

    def observe(self, seconds, points):
        return Mid360ScanAccumulator.remember_obstacles(
            self.memory, int(seconds * 1e9), np.array(points), self.origin)

    def contains(self, point):
        return any(np.any(np.all(np.isclose(points, point), axis=1))
                   for _, points in self.memory.obstacle_buffer)

    def test_side_obstacle_survives_a_full_rotation(self):
        self.observe(0.0, [[0., 1., 0.15]])
        self.observe(2.1, [[2., 0., 0.15]])
        self.assertTrue(self.contains([0., 1., 0.15]))

    def test_free_ray_requires_two_observations_before_clearing(self):
        self.observe(0.0, [[0., 1., 0.15]])
        first_rays = self.observe(3.5, [[0., 2., 0.15], [2., 0., 0.15]])
        self.assertTrue(self.contains([0., 1., 0.15]))
        np.testing.assert_allclose(first_rays, [[2., 0., 0.15]])
        second_rays = self.observe(3.6, [[0., 2., 0.15]])
        self.assertFalse(self.contains([0., 1., 0.15]))
        np.testing.assert_allclose(second_rays, [[0., 2., 0.15]])

    def test_obstacle_reobserved_after_spurious_free_ray_is_retained(self):
        self.observe(0.0, [[0., 1., 0.15]])
        self.observe(0.1, [[0., 2., 0.15]])
        self.observe(0.2, [[0., 1., 0.15]])
        rays = self.observe(0.3, [[0., 2., 0.15]])
        self.assertTrue(self.contains([0., 1., 0.15]))
        self.assertEqual(len(rays), 0)

    def test_clear_confirmation_uses_each_scans_sensor_origin(self):
        self.observe(0.0, [[0., 1., 0.15]])
        self.origin = np.array([0.2, 0., 0.])
        self.observe(0.1, [[-0.2, 2., 0.15]])
        self.assertTrue(self.contains([0., 1., 0.15]))
        self.origin = np.array([0.4, 0., 0.])
        self.observe(0.2, [[-0.4, 2., 0.15]])
        self.assertFalse(self.contains([0., 1., 0.15]))

    def test_obstacle_survives_two_yaw_rotations_and_expires(self):
        self.observe(0.0, [[0., 1., 0.15]])
        self.observe(4.2, [[2., 0., 0.15]])
        self.assertTrue(self.contains([0., 1., 0.15]))
        self.observe(4.6, [[2., 0., 0.15]])
        self.assertFalse(self.contains([0., 1., 0.15]))

    def test_obstacle_scan_outlives_localization_window(self):
        points = np.array([[0., 1., 0.15]])
        tf = SimpleNamespace(
            transform=SimpleNamespace(translation=SimpleNamespace(x=0., y=0., z=0.),
                                      rotation=SimpleNamespace(x=0., y=0., z=0., w=1.)),
            header=SimpleNamespace(stamp=None))
        localization, obstacles = [], []
        accumulator = SimpleNamespace(
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=3800000000)),
            window=2.5, obstacle_window=4.5, pending=deque(),
            buffer=deque([(0, points)]), obstacle_buffer=deque([(0, points)]),
            tf_buffer=SimpleNamespace(lookup_transform=lambda *_: tf),
            target_frame='base_link', accum_frame='odom',
            make_scan=lambda pts, _: pts,
            pub=SimpleNamespace(publish=localization.append),
            obstacle_pub=SimpleNamespace(publish=obstacles.append))
        Mid360ScanAccumulator.publish_scan(accumulator)
        self.assertEqual(len(localization), 0)
        self.assertEqual(len(obstacles), 1)
        np.testing.assert_allclose(obstacles[0], points)

    def test_parallel_motion_is_not_blocked_by_side_wall(self):
        points = np.array([[0.2, 0.29], [0.7, 0.29]])
        self.assertTrue(np.isinf(TunnelNavProxy.clearance(points, 1., 0.)))

    def test_obstacle_in_travel_direction_requires_braking(self):
        self.assertAlmostEqual(
            TunnelNavProxy.clearance(np.array([[1., 0.]]), 1., 0.), 0.64)

    def test_reported_stuck_pose_can_exit_while_correcting_yaw(self):
        pose = (8.93, 0.54, 0.26)
        self.assertIsNotNone(inside_tunnel(pose))
        self.assertGreater(tunnel_forward_limit(0.0, 0.26, 1.25), 0.0)
        self.assertLess(tunnel_forward_limit(0.0, 0.26, 1.25), 1.25)
        self.assertIsNone(inside_tunnel((9.95, 0.54, 0.0)))

    def test_tunnel_forward_limit_respects_side_clearance(self):
        self.assertAlmostEqual(tunnel_forward_limit(0.01, 0.02, 1.25), 1.25)
        self.assertEqual(tunnel_forward_limit(0.12, 0.3, 1.25), 0.0)

    def test_high_speed_tunnel_requires_sufficient_clearance(self):
        self.assertAlmostEqual(tunnel_forward_limit(0.01, 0.02, 3.0), 3.0)
        self.assertLess(tunnel_forward_limit(0.05, 0.10, 3.0), 3.0)
        self.assertGreaterEqual(braking_speed(3.6 - 0.90, 0.45, 4.0), 3.0)
        self.assertLess(braking_speed(1.5 - 0.90, 0.45, 4.0), 1.2)
        self.assertEqual(braking_speed(0.0, 0.45, 4.0), 0.0)

    def test_tunnel_speed_is_continuous_across_alignment_thresholds(self):
        for before, after in (((0.0749, 0.0), (0.0751, 0.0)),
                              ((0.04, 0.1599), (0.04, 0.1601))):
            self.assertAlmostEqual(tunnel_forward_limit(*before, 3.2),
                                   tunnel_forward_limit(*after, 3.2), delta=0.02)

    def test_stalled_chassis_moves_away_from_close_obstacle(self):
        nav_cmd = Twist()
        nav_cmd.linear.x = 2.0
        proxy = SimpleNamespace(
            busy=True, routing=False, crossing=False,
            path_points=np.array([[0., 0.], [1., 0.], [3., 0.]]),
            path_stamp=0.0, feedback=Twist(), feedback_stamp=2.0,
            nav_cmd=nav_cmd, nav_stamp=2.0, recovery_until=-np.inf,
            stall_since=1.5, clearance=TunnelNavProxy.clearance,
            get_logger=lambda: SimpleNamespace(info=lambda _: None))
        points = np.array([[0.37, -0.1], [0.37, 0.0], [0.37, 0.1]])
        cmd = TunnelNavProxy.recovery_command(proxy, (0., 0., 0.), points, 2.0)
        self.assertIsNotNone(cmd)
        self.assertLess(cmd.linear.x, 0.0)


if __name__ == '__main__':
    unittest.main()
