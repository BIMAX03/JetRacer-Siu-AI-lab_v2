"""High-level vehicle controller.

Gộp Servo (lái) + ESC (ga) thành một giao diện duy nhất.
Đây là lớp mà tầng web sẽ gọi — không bao giờ truy cập
PCA9685 hay driver cấp thấp trực tiếp.

Ví dụ sử dụng:
    car = Car()
    car.steering(-0.5)   # rẽ trái 50%
    car.throttle(0.4)    # tiến 40%
    car.stop()           # dừng khẩn cấp
"""

import logging
import threading
from time import monotonic

import config
from drivers.pca9685 import PCA9685
from drivers.servo import Servo
from drivers.esc import ESC


class Car:
    """Đối tượng xe cấp cao — giao diện duy nhất để điều khiển JetRacer.

    Attributes:
        _pca:      Instance PCA9685 duy nhất, chia sẻ cho servo và ESC.
        _servo:    Điều khiển servo lái (channel 0).
        _esc:      Điều khiển ESC ga (channel 1).
    """

    def __init__(self) -> None:
        # Tạo 1 PCA9685 duy nhất — cả servo và ESC đều dùng chung chip
        self._pca = PCA9685(
            address=config.PCA9685_ADDRESS,
            bus=config.PCA9685_BUS
        )

        self._pca.wake()

        # Servo lái — channel 0
        self._servo = Servo(
            pca=self._pca,
            channel=config.STEERING_CHANNEL,
            freq=config.STEERING_FREQ,
            min_pulse_us=config.STEERING_MIN_PULSE_US,
            max_pulse_us=config.STEERING_MAX_PULSE_US,
            gain=config.STEERING_GAIN,
            offset=config.STEERING_OFFSET
        )

        # ESC ga — channel 1
        self._esc = ESC(
            pca=self._pca,
            channel=config.THROTTLE_CHANNEL,
            freq=config.THROTTLE_FREQ,
            min_pulse_us=config.THROTTLE_MIN_PULSE_US,
            max_pulse_us=config.THROTTLE_MAX_PULSE_US,
            neutral_pulse_us=config.THROTTLE_NEUTRAL_PULSE_US,
            forward_start_pulse_us=config.THROTTLE_FORWARD_START_PULSE_US,
            reverse_start_pulse_us=config.THROTTLE_REVERSE_START_PULSE_US,
            gain=config.THROTTLE_GAIN,
            offset=config.THROTTLE_OFFSET
        )

    def arm(self, duration: float = 2.0) -> None:
        """Giữ ga neutral đủ lâu để ESC hoàn tất trình tự khởi động."""
        self._servo.center()
        self._esc.arm(duration=duration)

    def steering(self, value: float) -> None:
        """Điều khiển lái.

        Args:
            value: -1.0 (trái hết) → 0.0 (thẳng) → 1.0 (phải hết)
                   Giá trị sẽ bị clamp theo STEERING_LIMIT trong config.
        """
        limit = config.STEERING_LIMIT
        clamped = max(-limit, min(limit, value))
        self._servo.write(clamped)

    def throttle(self, value: float) -> None:
        """Điều khiển ga.

        Args:
            value: -1.0 (lùi hết) → 0.0 (dừng) → 1.0 (tiến hết)
                   Giá trị sẽ bị clamp theo THROTTLE_LIMIT trong config.
        """
        limit = config.THROTTLE_LIMIT
        clamped = max(-limit, min(limit, value))
        self._esc.write(clamped)

    def stop(self) -> None:
        """Dừng khẩn cấp — ga về 0 VÀ lái về giữa ngay lập tức."""
        self._esc.neutral()
        self._servo.center()

    @property
    def throttle_pulse_us(self):
        """Xung ga thực tế gần nhất, dùng cho telemetry/debug."""
        return self._esc.pulse_us

    @property
    def steering_pulse_us(self):
        """Xung lái thực tế gần nhất, dùng cho telemetry/debug."""
        return self._servo.pulse_us

    @property
    def armed(self):
        return self._esc.armed


class CommandWatchdog:
    """Dừng xe nếu vòng điều khiển không cấp lệnh mới đúng hạn.

    Dùng chung RLock với nơi ghi lệnh để lệnh mới và thao tác dừng không
    xen kẽ. Chỉ tạo một luồng cho cả phiên, kể cả khi nhận lệnh ở 30 Hz.
    """

    def __init__(self, stop, lock):
        self._stop = stop
        self._condition = threading.Condition(lock)
        self._deadline = None
        self._expired = False
        self._closed = False
        self._worker = threading.Thread(target=self._watch, name="command-watchdog", daemon=True)
        self._worker.start()

    @property
    def expired(self):
        with self._condition:
            return self._expired or (self._deadline is not None and monotonic() >= self._deadline)

    def refresh(self, seconds):
        with self._condition:
            previous = self._deadline
            self._deadline = monotonic() + seconds
            self._expired = False
            # Nếu gia hạn, luồng đang chờ sẽ tự kiểm tra lại khi tới hạn cũ.
            if previous is None or self._deadline < previous:
                self._condition.notify()

    def cancel(self):
        with self._condition:
            self._deadline = None
            self._expired = False

    def _watch(self):
        with self._condition:
            while not self._closed:
                if self._deadline is None:
                    self._condition.wait()
                    continue
                remaining = self._deadline - monotonic()
                if remaining > 0:
                    self._condition.wait(remaining)
                    continue
                try:
                    self._stop()
                    self._deadline = None
                    self._expired = True
                except OSError:
                    logging.exception("Lỗi I2C khi dừng xe, đang thử lại")
                    self._condition.wait(0.1)

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify()
        self._worker.join()
