"""
Vong lap inference chay model TensorRT de tu dong lai xe.

Model can steering_prev lam input phu -- vi vay loop nay PHAI tu luu lai
gia tri steering vua xuat ra de dua vao lan du doan ke tiep (khac luc train,
khi steering_prev doc san tu CSV).

Usage:
    python3 -m auto_car.autopilot

CANH BAO AN TOAN: luon test voi throttle rat thap truoc, va dat xe tren gia
do (banh khong cham dat) o lan chay dau tien de kiem tra servo phan ung
hop ly truoc khi cho xe chay that.
"""

import math
import os
import signal
import threading
import time
import cv2
import torch
import structlog

try:
    from torch2trt import TRTModule
except ImportError as exc:
    raise ImportError("torch2trt chua duoc cai, khong the load model TensorRT.") from exc

import config
from car import Car, CommandWatchdog

logger = structlog.get_logger()

# Named constants
MODEL_TRT_PATH = os.path.join(os.path.dirname(__file__), "road_following_trt.pth")
IMAGE_SIZE = (224, 224)
DEFAULT_THROTTLE = 0.2          # BAT DAU RAT THAP, tang dan sau khi xac nhan an toan
STEERING_CLAMP = config.STEERING_LIMIT
CAMERA_DEVICE_ID = 0
LOOP_HZ = 20                    # tan so inference loop -- khong can cao hon toc do camera/servo


def preprocess(frame) -> torch.Tensor:
    """Resize + convert BGR->RGB + normalize ve tensor, giong het transform luc train."""
    img = cv2.resize(frame, IMAGE_SIZE)
    img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    tensor = torch.from_numpy(img).permute(2, 0, 1).float().div(255.0)
    tensor = tensor.unsqueeze(0).cuda()
    return tensor


class Autopilot:
    def __init__(self, model_path: str = MODEL_TRT_PATH, throttle: float = DEFAULT_THROTTLE):
        if not os.path.exists(model_path):
            raise FileNotFoundError(
                f"Khong tim thay {model_path}. Chay convert_trt.py truoc."
            )

        self.model_trt = TRTModule()
        self.model_trt.load_state_dict(torch.load(model_path))

        if not math.isfinite(throttle):
            raise ValueError("Throttle must be finite")
        self.car = Car()
        self._drive_lock = threading.RLock()
        self.throttle = max(-config.THROTTLE_LIMIT, min(config.THROTTLE_LIMIT, throttle))
        self.prev_steering = 0.0
        self._running = False

        logger.info("autopilot_initialized", throttle=self.throttle, model=model_path)

    def _predict_steering(self, frame) -> float:
        image_tensor = preprocess(frame)
        extras_tensor = torch.tensor([[self.prev_steering, self.throttle]]).cuda()

        with torch.no_grad():
            output = self.model_trt(image_tensor, extras_tensor)

        steering = float(output.item())
        if not math.isfinite(steering):
            raise ValueError("Invalid steering prediction")
        # Clamp an toan -- model co the doan gia tri ngoai [-1, 1] trong truong hop hiem
        steering = max(-STEERING_CLAMP, min(STEERING_CLAMP, steering))
        return steering

    def run(self, camera) -> None:
        """
        camera.read() tra ve frame BGR hoac (ok, frame) nhu OpenCV.
        Truyen camera tu ben ngoai (khong tu khoi tao trong class nay) de de test
        va de tai su dung chung camera object voi web_control neu can.
        """
        self._running = True
        interval = 1.0 / LOOP_HZ

        logger.info("autopilot_started")
        watchdog = CommandWatchdog(self.stop, self._drive_lock)
        try:
            self.car.arm(duration=config.ESC_ARM_SECONDS)
            while self._running:
                start = time.monotonic()

                frame = camera.read()
                if isinstance(frame, tuple):
                    ok, frame = frame
                    if not ok:
                        frame = None
                if frame is None:
                    logger.warning("camera_read_failed")
                    break

                steering = self._predict_steering(frame)

                with self._drive_lock:
                    if not self._running or watchdog.expired:
                        break
                    watchdog.refresh(config.FRAME_TIMEOUT_SECONDS)
                    self.car.steering(steering)
                    self.car.throttle(self.throttle)
                    self.prev_steering = steering

                elapsed = time.monotonic() - start
                time.sleep(max(0.0, interval - elapsed))
        except KeyboardInterrupt:
            logger.info("autopilot_interrupted_by_user")
        finally:
            try:
                self.stop()
            finally:
                watchdog.close()

    def stop(self) -> None:
        """Dung an toan -- dua servo/esc ve trung lap truoc khi thoat."""
        with self._drive_lock:
            self._running = False
            self.prev_steering = 0.0
            self.car.stop()
        logger.info("autopilot_stopped")


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    pilot = Autopilot(throttle=DEFAULT_THROTTLE)
    camera = cv2.VideoCapture(CAMERA_DEVICE_ID)
    try:
        pilot.run(camera)
    finally:
        camera.release()
