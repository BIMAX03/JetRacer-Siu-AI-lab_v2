"""Chạy với OpenCV và ảnh tổng hợp, không mở CSI hay I2C."""

import threading
import unittest
from unittest.mock import Mock, patch

import numpy as np

import config as hardware
from line_following import config, main
from web_control import camera


class LineSafetyTests(unittest.TestCase):
    def setUp(self):
        self.blank = np.zeros((120, 320, 3), dtype=np.uint8)
        self.center = self.blank.copy()
        self.center[:, 150:171] = (0, 255, 255)
        self.left = self.blank.copy()
        self.left[65:90, :150] = (0, 255, 255)

    def drive(self, frames):
        """Quan sát lệnh thực tế trước lần đọc tiếp theo, kể cả khi xe dừng."""
        car, cam = Mock(), Mock()
        commands = []
        clock = Mock()
        state = [0, 0]

        def steer(value):
            state[0] = value

        def throttle(value):
            state[1] = value

        def stop():
            state[:] = [0, 0]

        def read():
            for instant, frame in frames:
                clock.return_value = instant
                yield frame is not None, frame
                commands.append(tuple(state))
            raise KeyboardInterrupt

        car.steering.side_effect = steer
        car.throttle.side_effect = throttle
        car.stop.side_effect = stop
        cam.read.side_effect = read()
        with patch.object(main, "Car", return_value=car), \
                patch.object(main, "PilotCamera", return_value=cam), \
                patch.object(main, "monotonic", clock), \
                patch("builtins.print"):
            main.main()
        self.assertEqual(state, [0, 0])
        cam.release.assert_called_once()
        return commands

    def test_camera_failure_stops_before_retry_and_clears_turn(self):
        commands = self.drive([(0, self.left), (0.05, None), (0.1, self.blank),
                               (0.15, self.center)])
        self.assertEqual(commands, [(-1, config.BASE_THROTTLE_CUA), (0, 0),
                                    (0, 0), (0, config.BASE_THROTTLE)])

    def test_blocked_camera_stops_before_read_returns(self):
        car, cam = Mock(), Mock()
        stopped = threading.Event()
        car.stop.side_effect = stopped.set

        def read():
            yield True, self.center
            self.assertTrue(stopped.wait(0.4), "Còn giữ ga trong khi camera treo")
            yield True, self.center
            yield True, self.left
            yield True, self.center
            raise KeyboardInterrupt

        cam.read.side_effect = read()
        with patch.object(main, "Car", return_value=car), \
                patch.object(main, "PilotCamera", return_value=cam), \
                patch.object(hardware, "FRAME_TIMEOUT_SECONDS", 0.05), \
                patch("builtins.print"):
            main.main()
        self.assertEqual([c[0][0] for c in car.throttle.call_args_list],
                         [config.BASE_THROTTLE, config.BASE_THROTTLE])

    def test_lost_line_in_turn_has_limited_grace(self):
        commands = self.drive([(0, self.left), (0.05, self.blank),
                               (0.35, self.blank), (0.4, self.blank),
                               (0.45, self.center)])
        self.assertEqual(commands[0], (-1, config.BASE_THROTTLE_CUA))
        self.assertEqual(commands[1], commands[0])
        self.assertEqual(commands[2:4], [(0, 0), (0, 0)])
        self.assertEqual(commands[4], (0, config.BASE_THROTTLE))

    def test_persistent_turn_cannot_restart_until_centered(self):
        commands = self.drive([(0, self.left), (2, self.left), (2.05, self.left),
                               (2.1, self.center), (2.15, self.left)])
        self.assertEqual(commands[1:3], [(0, 0), (0, 0)])
        self.assertEqual(commands[3], (0, config.BASE_THROTTLE))
        self.assertEqual(commands[4], (-1, config.BASE_THROTTLE_CUA))

    def test_debug_and_mask_do_not_change_raw_frame(self):
        original = self.center.copy()
        debug = camera._process_debug_frame(self.center, "debug")
        mask = camera._process_debug_frame(self.center, "mask")
        self.assertEqual(debug.shape, self.center.shape)
        self.assertFalse(np.array_equal(debug, original))
        self.assertTrue(np.all(mask[:, 160] == 255))
        self.assertTrue(np.all(mask[:, 10] == 0))
        np.testing.assert_array_equal(self.center, original)
