"""Kiểm tra API với xe giả và luồng watchdog thật."""

import threading
import unittest
from unittest.mock import Mock, patch

import config
from web_control import main


class WebSafetyTests(unittest.TestCase):
    def setUp(self):
        self.stopped = threading.Event()
        self.car = Mock()
        self.car.stop.side_effect = self.stopped.set
        timeout = patch.object(config, "CONTROL_TIMEOUT_SECONDS", 0.15)
        timeout.start()
        self.addCleanup(timeout.stop)
        with patch("web_control.controller.Car", return_value=self.car):
            self.app = main.create_app()
        self.client = self.app.test_client()
        self.addCleanup(self.app.extensions["car_controller"].shutdown)

    def drive(self):
        response = self.client.post("/api/control", json={"steering": -0.4, "throttle": 0.3})
        self.assertEqual(response.status_code, 200)
        return response.get_json()

    def test_silence_stops_vehicle_even_if_recorder_is_polled(self):
        self.drive()
        self.client.get("/api/recording/status")
        self.assertTrue(self.stopped.wait(0.6))
        status = self.app.extensions["car_controller"].get_status()
        self.assertEqual(status, {"steering": 0.0, "throttle": 0.0})

    def test_heartbeat_extends_only_current_command_without_replaying_it(self):
        command = self.drive()
        token = {"control_id": command["control_id"]}
        for _ in range(3):
            self.assertFalse(self.stopped.wait(0.07))
            self.assertEqual(self.client.post("/api/heartbeat", json=token).status_code, 200)
        self.assertTrue(self.stopped.wait(0.6))
        self.assertEqual(self.client.post("/api/heartbeat", json=token).status_code, 409)
        self.car.throttle.assert_called_once_with(0.3)

    def test_stop_and_new_controls_invalidate_previous_heartbeat(self):
        token = {"control_id": self.drive()["control_id"]}
        self.client.post("/api/stop")
        self.assertTrue(self.stopped.is_set())
        self.drive()
        self.assertEqual(self.client.post("/api/heartbeat", json=token).status_code, 409)

    def test_single_axis_endpoints_also_time_out(self):
        for axis in ("throttle", "steering"):
            self.stopped.clear()
            response = self.client.post("/api/" + axis, json={"value": 0.2})
            self.assertEqual(response.status_code, 200)
            self.assertTrue(self.stopped.wait(0.6), axis)

    def test_non_finite_commands_never_reach_car(self):
        for endpoint, payload in (("control", {"steering": 0, "throttle": "NaN"}),
                                  ("steering", {"value": "inf"}),
                                  ("throttle", {"value": "-inf"})):
            response = self.client.post("/api/" + endpoint, json=payload)
            self.assertEqual(response.status_code, 400, endpoint)
        self.car.throttle.assert_not_called()
        self.car.steering.assert_not_called()

    def test_shutdown_stops_before_recorder_and_camera(self):
        self.drive()
        resources = Mock()
        self.car.stop.side_effect = resources.stop
        self.app.extensions["data_collector"].stop = resources.recorder
        with patch.object(main, "create_app", return_value=self.app), \
                patch.object(self.app, "run", side_effect=KeyboardInterrupt), \
                patch.object(main, "shutdown_camera", resources.camera), \
                patch("builtins.print"):
            main.main()
        self.assertEqual([item[0] for item in resources.mock_calls],
                         ["stop", "recorder", "camera"])
        self.assertEqual(self.client.post("/api/throttle", json={"value": 0.1}).status_code, 503)
        self.car.throttle.assert_called_once_with(0.3)
