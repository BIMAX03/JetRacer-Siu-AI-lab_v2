"""Kiểm thử nhận diện và theo dõi chuyển động bằng OpenCV, không cần phần cứng."""

import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from line_following import config, main
from line_following.distance_estimator import DistanceEstimator, Pose
from line_following.obstacle_avoidance import ObstacleAvoidance, STOP
from line_following.obstacle_detector import ObstacleDetector
from tests.obstacle_demo import OBJECT_Z, SETTINGS, Track, floor_row, simulation


class PerceptionTests(unittest.TestCase):
    def test_shadow_yellow_and_small_specks_are_not_obstacles(self):
        frame = np.full((270, 480, 3), 190, np.uint8)
        frame[:, :190] = (70, 72, 74)
        frame[:, 210:271] = (0, 170, 190)
        frame[200:204, 239:243] = (66, 67, 24)
        detector = ObstacleDetector()
        self.assertFalse(detector.detect(frame))
        frame[100:175, 200:280] = (58, 68, 20)
        cv2.circle(frame, (240, 120), 13, (13, 17, 12), -1)
        for scale in (0.75, 1, 2):
            image = cv2.resize(frame, None, fx=scale, fy=scale)
            box, = detector.detect(image)
            self.assertAlmostEqual(box.bottom, 175 / 270, delta=0.01)
            self.assertAlmostEqual(box.center, 0.5, delta=0.01)

    def test_calibration_no_extrapolation_or_invented_distance(self):
        row = floor_row(10)
        self.assertIsNone(DistanceEstimator([row]).estimate(row[1]))
        ground = DistanceEstimator([floor_row(100), row])
        self.assertAlmostEqual(ground.estimate(floor_row(50)[1]), 50)
        self.assertIsNone(ground.estimate(floor_row(5)[1]))
        self.assertIsNone(ground.estimate(floor_row(110)[1]))
        with self.assertRaises(ValueError):
            DistanceEstimator([row, row])

    def test_missing_calibration_stops_on_first_frame(self):
        with patch.object(config, "OBSTACLE_GROUND_ROWS", ()):
            pilot = ObstacleAvoidance()
            self.assertEqual(pilot.update(Track().frame(10), 0, False, 0), STOP)
            self.assertEqual(pilot.reason, "CALIBRATION_REQUIRED")


class ManeuverTests(unittest.TestCase):
    def setUp(self):
        settings = patch.multiple(config, **SETTINGS)
        settings.start()
        self.addCleanup(settings.stop)
        self.track = Track()
        self.frame = self.track.frame()
        self.pilot = ObstacleAvoidance()

    def start(self):
        for index in range(3):
            cmd = self.pilot.update(self.frame, 0, False, index / 30)
        self.assertGreater(cmd.throttle, 0)
        return cmd

    def test_both_directions_clear_the_body_then_reacquire_line(self):
        for side in ("left", "right"):
            with self.subTest(side=side):
                states = []
                for _, state, status, pose, _ in simulation(side):
                    if not states or state != states[-1]:
                        states.append(state)
                    self.assertNotEqual(state, "STOP", status)
                    if OBJECT_Z <= pose.forward <= OBJECT_Z + 10 + config.CAR_LENGTH_CM:
                        self.assertGreater(abs(pose.x), config.CAR_WIDTH_CM / 2 + 5)
                    if state == "RECOVER_LINE":
                        self.assertGreater(pose.forward, OBJECT_Z + 10 + config.CAR_LENGTH_CM)
                self.assertEqual(states, ["CHECK", "AVOID_" + side.upper(), "PASS",
                                          "RECOVER_LINE", "FOLLOW_LINE"])
                self.assertLess(abs(pose.x), 3)

    def test_near_obstacle_turn_and_narrow_track_all_stop(self):
        for image, turn, width, reason in [
                (self.track.frame(10), False, 68, "TOO_CLOSE"),
                (self.frame, True, 68, "NOT_STRAIGHT"),
                (self.frame, False, 20, "NO_CLEARANCE")]:
            with self.subTest(reason=reason), patch.object(config, "AVOID_FREE_WIDTH_CM", width):
                pilot = ObstacleAvoidance()
                self.assertEqual(pilot.update(image, 0, turn, 0), STOP)
                self.assertEqual(pilot.reason, reason)
                self.assertEqual(pilot.update(self.track.frame(-1), 0, False, 1), STOP)

    def test_ambiguous_obstacles_do_not_trigger_a_swerve(self):
        self.frame[90:125, 90:130] = (54, 96, 12)
        self.assertEqual(self.pilot.update(self.frame, 0, False, 0), STOP)
        self.assertEqual(self.pilot.reason, "AMBIGUOUS")

    def test_no_floor_features_never_issues_throttle(self):
        smooth = np.full_like(self.frame, 170)
        smooth[44:72, 227:254] = (54, 96, 12)
        for index in range(3):
            self.assertEqual(self.pilot.update(smooth, 0, False, index / 30), STOP)
        self.assertEqual(self.pilot.reason, "MOTION_LOST")

    def test_frozen_camera_cannot_complete_maneuver(self):
        self.start()
        for i in range(3, 35):
            cmd = self.pilot.update(self.frame, None, False, i / 30)
        self.assertEqual(cmd, STOP)
        self.assertEqual(self.pilot.reason, "NO_PROGRESS")

    def test_no_return_on_disappearance_and_no_pid_on_missing_line(self):
        self.start()
        frame = self.track.frame(-1)
        with patch.object(self.pilot.motion, "update") as motion:
            motion.return_value = Pose(-22, 115, 0)
            self.pilot.update(frame, None, False, 1)
            self.assertEqual(self.pilot.state, "PASS")
            motion.return_value = Pose(-22, 150, 0)
            self.pilot.update(frame, None, False, 2)
            self.assertEqual(self.pilot.state, "RECOVER_LINE")
            motion.return_value = Pose(0, 202, 0)
            for i in range(6):
                self.assertIsNotNone(self.pilot.update(frame, None, False, 3 + i / 30))
            self.assertEqual(self.pilot.update(frame, None, False, 6.1), STOP)
            self.assertEqual(self.pilot.reason, "TIMEOUT")

    def test_camera_fault_mid_maneuver_cannot_restart_throttle(self):
        car, camera = Mock(), Mock()
        camera.read.side_effect = [(True, self.frame)] * 3 + [
            (False, None), (True, self.track.frame(-1)), KeyboardInterrupt]
        with patch.object(main, "Car", return_value=car), \
                patch.object(main, "PilotCamera", return_value=camera), \
                patch("builtins.print"):
            main.main(self.pilot)
        car.throttle.assert_called_once_with(config.AVOID_THROTTLE)
        self.assertEqual(car.method_calls[-1][0], "stop")
        camera.release.assert_called_once()
