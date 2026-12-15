"""Unit tests for the pure-Python Follow-the-Leader LiDAR tracking pipeline."""

import math
import unittest

from follow_the_leader.lidar_tracker import (
    LidarLeaderTracker,
    TrackerConfig,
)


def make_circle_scan(
    circles,
    follower_x=0.0,
    follower_y=0.0,
    follower_theta=0.0,
    ray_count=360,
    range_min=0.12,
    range_max=3.5,
):
    """Simulate a 360-degree 2D LaserScan hitting circular objects in world frame."""
    angle_inc = (2.0 * math.pi) / ray_count
    ranges = []
    for i in range(ray_count):
        local_angle = i * angle_inc
        world_angle = follower_theta + local_angle
        dx = math.cos(world_angle)
        dy = math.sin(world_angle)
        best = math.inf
        for cx, cy, r in circles:
            fx = follower_x - cx
            fy = follower_y - cy
            b = 2.0 * (fx * dx + fy * dy)
            c = fx * fx + fy * fy - r * r
            disc = b * b - 4.0 * c
            if disc >= 0.0:
                t = (-b - math.sqrt(disc)) / 2.0
                if range_min <= t <= range_max and t < best:
                    best = t
        ranges.append(best)
    return ranges, 0.0, angle_inc, range_min, range_max


class TestLidarLeaderTracker(unittest.TestCase):
    def test_acquires_burger_and_applies_center_offset(self):
        tracker = LidarLeaderTracker(TrackerConfig(desired_distance=0.60, leader_radius=0.09))
        # Leader center at x=1.0 m, radius=0.085 m -> visible surface ~0.915 m
        scan = make_circle_scan([(1.0, 0.0, 0.085)])

        res1 = tracker.process_scan(*scan, now_sec=1.0)
        self.assertEqual(res1.status, 'acquiring')
        self.assertEqual(res1.linear, 0.0)

        res2 = tracker.process_scan(*scan, now_sec=1.2)
        self.assertEqual(res2.status, 'tracking')
        self.assertTrue(res2.target_confirmed)
        self.assertGreater(res2.linear, 0.0)
        self.assertLessEqual(res2.linear, tracker.cfg.max_linear)
        # Center-corrected distance should be close to true center distance 1.0 m
        self.assertIsNotNone(res2.center_distance)
        self.assertAlmostEqual(res2.center_distance, 1.0, delta=0.04)

    def test_ego_motion_compensation_keeps_lock_during_fast_turn(self):
        """Regression test: follower turning at 0.8 rad/s must NOT lose the leader."""
        tracker = LidarLeaderTracker(TrackerConfig())
        leader = (1.2, 0.35, 0.085)

        # Acquire lock at theta=0
        for t in (1.0, 1.2):
            scan = make_circle_scan([leader], follower_theta=0.0)
            res = tracker.process_scan(*scan, now_sec=t)
        self.assertEqual(res.status, 'tracking')

        # Simulate follower turning at w=0.8 rad/s over 0.25 s (0.20 rad -> ~0.25 m shift in base_link!)
        tracker.last_cmd_angular = 0.8
        tracker.last_cmd_linear = 0.1
        new_theta = 0.8 * 0.25
        new_x = 0.1 * 0.25
        scan_after_turn = make_circle_scan([leader], follower_x=new_x, follower_theta=new_theta)
        res_turn = tracker.process_scan(*scan_after_turn, now_sec=1.45)

        self.assertEqual(res_turn.status, 'tracking')
        self.assertTrue(res_turn.target_confirmed)

    def test_auto_recovers_after_leader_lost_timeout(self):
        """Regression test: temporary target loss must not deadlock previous_target forever."""
        tracker = LidarLeaderTracker(TrackerConfig(lost_timeout_sec=1.0))
        scan_near = make_circle_scan([(0.95, 0.0, 0.085)])

        tracker.process_scan(*scan_near, now_sec=1.0)
        res = tracker.process_scan(*scan_near, now_sec=1.2)
        self.assertEqual(res.status, 'tracking')

        # Leader disappears for > lost_timeout_sec
        empty_scan = make_circle_scan([])
        res_lost = tracker.process_scan(*empty_scan, now_sec=2.5)
        self.assertEqual(res_lost.status, 'stopped_no_leader')
        self.assertFalse(tracker.target_confirmed)
        self.assertIsNone(tracker.previous_target)

        # Leader re-appears 0.7 m further away — follower must cleanly re-acquire
        scan_reappear = make_circle_scan([(1.5, 0.15, 0.085)])
        tracker.process_scan(*scan_reappear, now_sec=2.7)
        res_re = tracker.process_scan(*scan_reappear, now_sec=2.9)
        self.assertEqual(res_re.status, 'tracking')

    def test_safety_stop_on_close_obstacle(self):
        tracker = LidarLeaderTracker(TrackerConfig(min_obstacle_distance=0.30))
        scan = make_circle_scan([(1.0, 0.0, 0.085), (0.23, 0.05, 0.05)])
        res = tracker.process_scan(*scan, now_sec=1.0)
        self.assertEqual(res.status, 'stopped_obstacle')
        self.assertEqual(res.linear, 0.0)
        self.assertEqual(res.angular, 0.0)

    def test_ambiguity_stop_on_symmetric_dual_candidates(self):
        tracker = LidarLeaderTracker(TrackerConfig())
        scan = make_circle_scan([(1.0, 0.25, 0.085), (1.0, -0.25, 0.085)])
        res = tracker.process_scan(*scan, now_sec=1.0)
        self.assertEqual(res.status, 'stopped_multiple')
        self.assertEqual(res.linear, 0.0)

    def test_duck_train_waypoint_recording_and_following(self):
        tracker = LidarLeaderTracker(TrackerConfig(follow_mode='duck_train', waypoint_spacing=0.10))
        # Leader traces an L-turn observed purely in follower's odom frame
        tracker.update_duck_train_waypoint((1.0, 0.0), (0.0, 0.0), 0.0, 1.0)
        tracker.update_duck_train_waypoint((1.2, 0.0), (0.0, 0.0), 0.0, 1.2)
        goal = tracker.update_duck_train_waypoint((1.2, 0.4), (0.0, 0.0), 0.0, 1.26)
        # First waypoint (1.0, 0.0) should be targeted before cutting the corner to (1.2, 0.4)
        self.assertAlmostEqual(goal[0], 1.0, delta=1e-6)
        self.assertAlmostEqual(goal[1], 0.0, delta=1e-6)


if __name__ == '__main__':
    unittest.main()
