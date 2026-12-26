"""Chạy CLI, vòng điều khiển và driver thật với camera và bus I2C giả."""

import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import config as hardware
from line_following import config, main, obstacle_calibration as calibration
from line_following.distance_estimator import Pose
from line_following.obstacle_avoidance import Command, ObstacleAvoidance, STOP
from tests.obstacle_demo import Track
from tests.obstacle_preview import ObstaclePreview


class LiveTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.profile = Path(tmp.name) / "measurements.json"
        self.track = Track()
        self.cam = Mock(source_id="test-camera")
        self.measure = Mock(source_id=self.cam.source_id)
        self.bus = Mock()
        self.bus.read_byte_data.return_value = 0
        self.logs = []
        for change in (patch.object(calibration, "PROFILE", self.profile),
                       patch.object(calibration, "PilotCamera", return_value=self.measure),
                       patch.object(main, "PilotCamera", return_value=self.cam),
                       patch.object(hardware, "ESC_ARM_SECONDS", 0),
                       patch("drivers.i2c.smbus", SMBus=Mock(return_value=self.bus)),
                       patch("builtins.print", side_effect=self.logs.append)):
            change.start()
            self.addCleanup(change.stop)

    def measure_inputs(self, side="left", check=84.5, retry=False):
        # Chỉ nhập số đo vật lý. Các tọa độ ảnh được tính lại từ camera giả.
        for answer in ("sua", "16", "28", side, "68", "52", "12", "5"):
            yield answer
        if retry:
            yield "50"  # Nhập sai mốc xa, không phải nhập lại từ đầu.
        for answer, z, offset in (("110", 5, 0), ("", 5, 0), ("20", 5, 20),
                                  ("", 110, 0), ("40", 110, 40), ("", check, 0)):
            self.track.pose = Pose(-offset, 0, 0)
            self.measure.read.return_value = True, self.track.frame(z)
            yield answer

    def calibrate(self, **kwargs):
        with patch("builtins.input", side_effect=self.measure_inputs(**kwargs)):
            main.cli(["--calibrate"])
        return calibration.load_calibration()

    def test_calibration_uses_actual_pixels_and_never_controls_car(self):
        cal = self.calibrate()
        self.assertEqual(cal.image_size, (480, 270))
        ground = ObstacleAvoidance(cal).ground
        self.assertAlmostEqual(ground.estimate(0.24 + 0.001), 110, delta=1)
        self.assertAlmostEqual(cal.rows[0][2], 100, delta=1)
        self.assertAlmostEqual(cal.rows[1][2], 200, delta=1)
        self.measure.release.assert_called_once()
        self.assertFalse(self.bus.method_calls)
        self.cam.read.assert_not_called()

    def test_invalid_far_distance_only_repeats_that_field(self):
        cal = self.calibrate(retry=True)
        self.assertEqual(cal.rows[1][0], 110)
        self.assertEqual(cal.width_cm, 16)
        self.assertFalse(self.bus.method_calls)

    def test_enter_accepts_vehicle_preset_and_calibrates_before_avoidance(self):
        self.assertFalse(ObstacleAvoidance(calibration.load_calibration()).ready)

        def answers():
            for z, offset in ((10, 0), (10, 0), (10, 7), (110, 0), (110, 20), (87.5, 0)):
                self.track.pose = Pose(-offset, 0, 0)
                self.measure.read.return_value = True, self.track.frame(z)
                yield ""
            raise KeyboardInterrupt  # Hủy trước khi chạy thật.

        with patch("builtins.input", side_effect=answers()):
            main.cli(["--avoid"])
        self.assertTrue(self.profile.exists())
        self.assertFalse(self.bus.method_calls)
        cal = calibration.load_calibration()
        self.assertEqual((cal.width_cm, cal.length_cm), (19.2, 24.3))
        self.assertEqual((cal.side, cal.free_width_cm), ("left", 40))
        self.assertEqual((cal.shift_cm, cal.stop_cm, cal.detect_cm), (55, 15, 105))
        self.assertEqual([row[0] for row in cal.rows], [10, 110])

        preview = ObstaclePreview(cal)
        states = []
        for i in range(230):
            preview.render(self.track.frame(112), i / 30)
            state = preview.pilot.state
            if not states or states[-1] != state:
                states.append(state)
            if state == "STOP" or (state == "FOLLOW_LINE" and len(states) > 1):
                break
            self.track.move(preview.command or Command(0, config.AVOID_THROTTLE))
        self.assertEqual(states, ["FOLLOW_LINE", "CHECK", "AVOID_LEFT", "PASS",
                                  "RECOVER_LINE", "FOLLOW_LINE"], preview.pilot.reason)

    def test_bad_check_does_not_overwrite_profile(self):
        self.calibrate()
        old = self.profile.read_bytes()
        with self.assertRaises(SystemExit), patch("sys.stderr"):
            self.calibrate(side="right", check=10)
        self.assertEqual(self.profile.read_bytes(), old)
        self.assertEqual(self.measure.release.call_count, 2)
        self.assertFalse(self.bus.method_calls)

    def test_first_run_can_cancel_after_calibration(self):
        def answers():
            yield from self.measure_inputs()
            raise KeyboardInterrupt

        with patch("builtins.input", side_effect=answers()):
            main.cli(["--avoid"])
        self.assertTrue(self.profile.exists())
        self.assertFalse(self.bus.method_calls)

    def test_invalid_file_or_different_camera_never_arms(self):
        self.profile.write_text('{"rows": []}')
        with self.assertRaises(SystemExit), patch("sys.stderr"):
            main.cli(["--avoid"])
        self.calibrate()
        self.cam.source_id = "other"
        self.cam.read.return_value = True, self.track.frame()
        with self.assertRaises(SystemExit), patch("sys.stderr"):
            main.cli(["--avoid"])
        self.cam.release.assert_called_once()
        self.assertFalse(self.bus.method_calls)

    def test_check_waits_for_vehicle_to_finish_coasting(self):
        pilot = ObstacleAvoidance(self.calibrate())
        for i, forward in enumerate([0, 2, 4, 6, 6, 6]):
            self.track.pose = Pose(0, forward, 0)
            command = pilot.update(self.track.frame(), 0, False, i / 30)
            if i < 5:
                self.assertEqual(command, STOP)
                self.assertEqual(pilot.state, "CHECK", pilot.reason)
        self.assertGreater(command.throttle, 0)
        self.assertEqual(pilot.state, "AVOID_LEFT")

    def test_coasting_past_stop_reserve_cancels_maneuver(self):
        pilot = ObstacleAvoidance(self.calibrate())
        for i in range(8):
            self.track.pose = Pose(0, 2 * i, 0)
            self.assertEqual(pilot.update(self.track.frame(), 0, False, i / 30), STOP)
        self.assertEqual(pilot.reason, "STOP_OVERRUN")

    def test_timeout_before_first_detection_cannot_restart_motor(self):
        self.calibrate()
        car = Mock()
        stopped = threading.Event()
        car.stop.side_effect = stopped.set
        clear = self.track.frame(-1)
        target = self.track.frame()

        def read():
            yield True, clear
            yield True, clear
            self.assertTrue(stopped.wait(0.5))
            yield True, target
            self.fail("Không được chạy lại sau khi ảnh quá hạn")

        self.cam.read.side_effect = read()
        with patch.object(main, "Car", return_value=car), \
                patch.object(hardware, "FRAME_TIMEOUT_SECONDS", 0.08):
            main.cli(["--avoid"])
        self.assertIn("[OBSTACLE] STOP STALE_FRAME", self.logs)
        car.throttle.assert_called_once_with(config.AVOID_THROTTLE)

    def test_near_target_and_resolution_change_stop_before_throttle(self):
        self.calibrate()
        frame = self.track.frame(10)
        for bad, reason in [(frame, "TOO_CLOSE"), (frame[::2], "CAMERA_SIZE_CHANGED")]:
            with self.subTest(reason=reason):
                self.cam.read.side_effect = [(True, frame), (True, bad)]
                with patch.object(main, "Car") as car:
                    main.cli(["--avoid"])
                self.assertIn("[OBSTACLE] STOP " + reason, self.logs)
                car.return_value.throttle.assert_not_called()
                car.return_value.stop.assert_called()

    def test_real_pwm_commands_drive_track_and_end_in_neutral(self):
        # PCA9685 ở 50 Hz, prescale 121. Cả hai kênh đều qua driver thật.
        tick_us = 122 / 25
        neutral = round(hardware.THROTTLE_NEUTRAL_PULSE_US / tick_us)
        forward = round((hardware.THROTTLE_FORWARD_START_PULSE_US + config.AVOID_THROTTLE
                         * (hardware.THROTTLE_MAX_PULSE_US - hardware.THROTTLE_FORWARD_START_PULSE_US))
                        / tick_us)
        pwm = {}
        clock = Mock()

        def write(address, reg, data):
            self.assertEqual(address, hardware.PCA9685_ADDRESS)
            pwm[reg] = data[2] + 256 * data[3]

        def read():
            yield True, self.track.frame()  # Kiểm tra nguồn trước khi arm.
            for i in range(230):
                clock.return_value = i / 30
                yield True, self.track.frame()
                self.assertIn(pwm[10], (neutral, forward))
                steering = (neutral - pwm[6]) * tick_us / 500
                throttle = config.AVOID_THROTTLE if pwm[10] == forward else 0
                self.track.move(Command(steering, throttle))
                if self.logs[-1].startswith("[PID") and self.track.pose.forward > 140:
                    raise KeyboardInterrupt
            self.fail("Chưa trả điều khiển cho PID")

        self.bus.write_i2c_block_data.side_effect = write
        for side in ("left", "right"):
            with self.subTest(side=side):
                self.calibrate(side=side)
                self.logs.clear()
                self.track.pose = Pose(0, -28, 0)
                self.cam.read.side_effect = read()
                with patch.object(main, "monotonic", clock), patch("line_following.pid.time") as time:
                    time.time = clock
                    main.cli(["--avoid"])
                states = [s.split()[1] for s in self.logs if s.startswith("[OBSTACLE] ")][1:]
                self.assertEqual(states, ["CHECK", "AVOID_" + side.upper(), "PASS",
                                          "RECOVER_LINE", "FOLLOW_LINE"])
                self.assertLess(abs(self.track.pose.x), 5)
                self.assertEqual(pwm, {6: neutral, 10: neutral})
