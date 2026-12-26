"""Kiểm tra vòng điều khiển thật với TensorRT và phần cứng giả."""

import importlib
import sys
import threading
import unittest
from unittest.mock import MagicMock, Mock, call, patch

import config


class AutopilotTests(unittest.TestCase):
    def setUp(self):
        self.car = Mock()
        modules = {name: MagicMock() for name in ("torch", "torch2trt", "structlog", "cv2")}
        with patch.dict(sys.modules, modules), patch("car.Car", return_value=self.car):
            self.module = importlib.import_module("auto_car.autopilot")
            self.pilot = self.module.Autopilot(model_path=__file__)
        self.camera = Mock()

    def test_arm_drive_and_stop_after_camera_error(self):
        frame = object()
        self.camera.read.side_effect = [frame, (True, frame), (False, None), KeyboardInterrupt]
        self.pilot._predict_steering = Mock(side_effect=[0.3, -0.2])
        with patch.object(self.module.time, "sleep"):
            self.pilot.run(self.camera)
        self.assertEqual(self.pilot._predict_steering.call_args_list, [call(frame), call(frame)])
        self.assertEqual(self.car.method_calls, [
            call.arm(duration=config.ESC_ARM_SECONDS),
            call.steering(0.3), call.throttle(self.pilot.throttle),
            call.steering(-0.2), call.throttle(self.pilot.throttle), call.stop(),
        ])
        self.assertEqual(self.pilot.prev_steering, 0.0)

    def test_blocked_inference_stops_and_discards_late_prediction(self):
        stopped = threading.Event()
        self.car.stop.side_effect = stopped.set

        def predict(frame):
            if frame == 2:
                self.assertTrue(stopped.wait(0.4))
            return 0.1

        self.camera.read.side_effect = [1, 2, KeyboardInterrupt]
        self.pilot._predict_steering = predict
        with patch.object(config, "FRAME_TIMEOUT_SECONDS", 0.1):
            self.pilot.run(self.camera)
        self.car.throttle.assert_called_once()

    def test_no_throttle_on_invalid_frame_or_inference_exception(self):
        self.camera.read.side_effect = [None, object(), KeyboardInterrupt]
        self.pilot._predict_steering = Mock(side_effect=RuntimeError("inference failed"))
        self.pilot.run(self.camera)
        self.pilot._predict_steering.assert_not_called()
        self.car.throttle.assert_not_called()
        self.car.stop.assert_called_once()

        with self.assertRaisesRegex(RuntimeError, "inference failed"):
            self.pilot.run(self.camera)
        self.car.throttle.assert_not_called()
        self.assertEqual(self.car.stop.call_count, 2)
