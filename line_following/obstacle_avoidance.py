"""Né một vật xanh tĩnh trên đoạn thẳng có khoảng trống đã đo trước."""

import math
from typing import NamedTuple, Optional, Tuple

from line_following import config
from line_following.distance_estimator import DistanceEstimator, GroundMotion, Pose
from line_following.obstacle_detector import ObstacleDetector


class Command(NamedTuple):
    steering: float
    throttle: float


STOP = Command(0.0, 0.0)


class Calibration(NamedTuple):
    rows: tuple
    side: str
    width_cm: float
    length_cm: float
    free_width_cm: float
    shift_cm: float
    stop_cm: float
    detect_cm: float
    source_id: Optional[str] = None
    image_size: Optional[Tuple[int, int]] = None

    @classmethod
    def from_config(cls):
        return cls(config.OBSTACLE_GROUND_ROWS, config.AVOID_SIDE,
                   config.CAR_WIDTH_CM, config.CAR_LENGTH_CM, config.AVOID_FREE_WIDTH_CM,
                   config.AVOID_SHIFT_CM, config.OBSTACLE_STOP_CM, config.OBSTACLE_DETECT_CM)


class ObstacleAvoidance:
    """Trả None để giao lại quyền điều khiển cho thuật toán bám line."""

    def __init__(self, calibration: Optional[Calibration] = None):
        self.calibration = cal = calibration or Calibration.from_config()
        self.detector = ObstacleDetector()
        self.ground = DistanceEstimator(cal.rows)
        self.motion = GroundMotion(self.ground)
        if cal.side not in ("left", "right"):
            raise ValueError("AVOID_SIDE phải là left hoặc right")
        self.side = -1 if cal.side == "left" else 1
        self.half = cal.width_cm / 2
        self.margin = config.AVOID_MARGIN_CM
        self.run = cal.shift_cm
        self.ready = self._configured()
        self.boxes = []
        self._follow()

    def _configured(self):
        cal = self.calibration
        settings = (self.half, self.margin, self.run, cal.length_cm,
                    cal.free_width_cm, cal.stop_cm, cal.detect_cm,
                    config.AVOID_TIMEOUT_SECONDS, config.AVOID_PROGRESS_SECONDS,
                    config.RECOVERY_TIMEOUT_SECONDS, config.AVOID_THROTTLE,
                    config.AVOID_MAX_STEERING)
        return (self.ground.calibrated
                and all(math.isfinite(value) and value > 0 for value in settings)
                and self.ground.near_cm <= cal.stop_cm
                and self.run + cal.stop_cm < cal.detect_cm <= self.ground.far_cm)

    def _follow(self):
        self.state = "FOLLOW_LINE"
        self.reason = ""
        self.deadline = None
        self.pose = None
        self._confirmed = 0
        self._centered = 0

    def stop(self, reason):
        """Lỗi trong lúc né phải dừng cho đến khi người vận hành khởi động lại."""
        self.state = "STOP"
        self.reason = reason
        self.deadline = None
        return STOP

    def _bounds(self, box):
        left, right = self.ground.project([(box.left, box.bottom), (box.right, box.bottom)])
        return left[0], right[0], left[1]

    def _approach(self, frame, error, turning, now):
        if not self.ready:
            if any(b.left < 0.75 and b.right > 0.25 for b in self.boxes):
                return self.stop("CALIBRATION_REQUIRED")
            return None

        target = None
        for box in self.boxes:
            if box.bottom < self.ground.y[0]:
                continue  # Vật nằm ngoài mốc xa nhất.
            if box.bottom > self.ground.y[-1] or box.bottom >= 1:
                return self.stop("TOO_CLOSE")
            left, right, distance = self._bounds(box)
            # Đừng đánh mất vật đang xác nhận chỉ vì chân vật rung 1–2 pixel.
            if distance > self.calibration.detect_cm and self.state != "CHECK":
                continue
            if left <= self.half + self.margin and right >= -self.half - self.margin:
                target = left, right, distance
                break

        if target is None:
            if self.state == "CHECK":
                return self.stop("TARGET_LOST")
            return None
        left, right, distance = target
        if distance <= self.calibration.stop_cm + self.run:
            return self.stop("TOO_CLOSE")
        if turning or error is None or abs(error) >= config.TURN_EXIT_ERROR:
            return self.stop("NOT_STRAIGHT")
        if len(self.boxes) != 1 or self.boxes[0].left <= 0 or self.boxes[0].right >= 1:
            return self.stop("AMBIGUOUS")

        # Ghi nhớ biên xa nhất về phía né. Không tự chọn bên chưa khảo sát.
        edge = max(self.side * left, self.side * right)
        if not self._confirmed:
            self.deadline = now + config.AVOID_TIMEOUT_SECONDS
            self._edge = edge
            self._initial_distance = self._front = distance
            self._back = distance + (right - left)  # Vật trụ, độ sâu xấp xỉ đường kính.
            self._last_pose = Pose(0.0, 0.0, 0.0)
            self.motion.start(frame, self.boxes)
        else:
            # ESC về neutral vẫn có thể còn trôi. So sánh với mặt sàn từ ảnh đầu,
            # chỉ đếm các ảnh liên tiếp đã ổn định trước khi bắt đầu đánh lái.
            pose = self.motion.update(frame, self.boxes)
            if pose is None:
                return self.stop("MOTION_LOST")
            if (pose.forward > self.calibration.stop_cm or abs(pose.x) > self.margin
                    or abs(pose.heading) > 0.08):
                return self.stop("STOP_OVERRUN")
            if (abs(distance + pose.forward - self._initial_distance) > self.margin
                    or abs(edge - self._edge) > self.margin):
                return self.stop("UNSTABLE_TARGET")
            dz = pose.forward - self._last_pose.forward
            if (math.hypot(pose.x - self._last_pose.x, dz) > 0.25
                    or abs(pose.heading - self._last_pose.heading) > 0.01):
                self._confirmed = 0
            self._last_pose = pose
            self._edge = max(self._edge, edge)
            self._front = min(self._front - dz, distance)
            self._back = max(self._back - dz, distance + right - left)
            if self._front <= self.calibration.stop_cm + self.run:
                return self.stop("TOO_CLOSE")
        self._offset = self._edge + self.half + 2 * self.margin
        if self._offset + self.half + self.margin > self.calibration.free_width_cm:
            return self.stop("NO_CLEARANCE")

        self._confirmed += 1
        if self._confirmed < max(2, config.OBSTACLE_CONFIRM_FRAMES):
            self.state = "CHECK"
            return STOP
        self.motion.start(frame, self.boxes)
        self.state = "AVOID_LEFT" if self.side < 0 else "AVOID_RIGHT"
        self.pose = Pose(0.0, 0.0, 0.0)
        self._progress = 0.0
        self._progress_time = now
        return self._steer()

    def _steer(self, error=None):
        """Bám một điểm nhìn trước trên đường cong chuyển ngang, rồi đi song song."""
        lookahead = self.run * 0.35
        progress = self.pose.forward
        returning = self.state == "RECOVER_LINE"
        if returning:
            progress -= self._return_start
        t = min(1.0, max(0.0, (progress + lookahead) / self.run))
        ramp = t * t * (3 - 2 * t)
        target_x = self.side * self._offset * (1 - ramp if returning else ramp)
        angle = math.atan2(target_x - self.pose.x, lookahead) - self.pose.heading
        if returning and progress >= 0.75 * self.run and error is not None:
            # Gần cuối đường trở về, dùng vạch thật để bù sai số theo dõi sàn.
            angle += max(-0.12, min(0.12, error * 0.4))
        limit = min(config.AVOID_MAX_STEERING, config.MAX_STEERING)
        steering = max(-limit, min(limit, 1.5 * angle))
        return Command(steering, min(config.BASE_THROTTLE_CUA, config.AVOID_THROTTLE))

    def _advance(self, frame, error, turning, now):
        self.pose = self.motion.update(frame, self.boxes)
        if self.pose is None:
            return self.stop("MOTION_LOST")
        x, forward, heading = self.pose
        if abs(heading) > math.pi / 4 or forward < -self.margin or self.side * x < -self.margin:
            return self.stop("OFF_COURSE")
        if forward >= self._progress + 1.0:
            self._progress, self._progress_time = forward, now
        elif now - self._progress_time >= config.AVOID_PROGRESS_SECONDS:
            return self.stop("NO_PROGRESS")

        # Kiểm tra cả đuôi xe khi thân xe đang xoay.
        cal = self.calibration
        rear = x - cal.length_cm * math.sin(heading)
        outer = max(self.side * x, self.side * rear) + self.half * math.cos(heading)
        if outer + self.margin > cal.free_width_cm:
            return self.stop("SIDE_LIMIT")
        if len(self.boxes) > 1:
            return self.stop("MULTIPLE_OBJECTS")
        if self.boxes:
            box = self.boxes[0]
            if self.state == "RECOVER_LINE" or forward > self._back:
                return self.stop("NEW_OBSTACLE")
            if box.bottom < self.ground.y[0]:
                return self.stop("NEW_OBSTACLE")
            if box.bottom > self.ground.y[-1] or box.bottom >= 1:
                # Khi đi ngang vật, chân vật có thể ra khỏi vùng đã đo.
                # Chỉ chấp nhận ở đúng phía và khi cả thân xe đã lệch đủ.
                beside = (box.left > 0.5 if self.side < 0 else box.right < 0.5)
                if (self.state != "PASS" or not beside
                        or self._front - forward > cal.stop_cm):
                    return self.stop("OUT_OF_RANGE")
            else:
                left, right, distance = self._bounds(box)
                danger = self.half + self.margin
                if distance <= cal.stop_cm and left <= danger and right >= -danger:
                    return self.stop("TOO_CLOSE")
                # Nếu vật không còn ở vị trí dự kiến, không tiếp tục theo quỹ đạo cũ.
                world_x = x + (left + right) / 2 * math.cos(heading) + distance * math.sin(heading)
                world_z = forward - (left + right) / 2 * math.sin(heading) + distance * math.cos(heading)
                if (not self._front - self.margin <= world_z <= self._back + self.margin
                        or self.side * world_x > self._edge + self.margin):
                    return self.stop("UNEXPECTED_OBSTACLE")

        if self.state != "RECOVER_LINE":
            if forward >= self.run:
                self.state = "PASS"
            if forward + cal.stop_cm + self.half * abs(math.sin(heading)) >= self._front:
                inner = min(self.side * x, self.side * rear) - self.half * math.cos(heading)
                if inner < self._edge + self.margin:
                    return self.stop("INSUFFICIENT_SHIFT")
            if forward >= self._back + cal.length_cm + self.margin + self.half * abs(math.sin(heading)):
                self.state = "RECOVER_LINE"
                self._return_start = forward
                self.deadline = min(self.deadline, now + config.RECOVERY_TIMEOUT_SECONDS)
        else:
            if forward - self._return_start > self.run + cal.length_cm + self.margin:
                return self.stop("LINE_LOST")
            centered = (not turning and error is not None and abs(error) <= config.RECOVERY_CENTER_ERROR
                        and abs(x) <= self.margin and abs(heading) < 0.15)
            self._centered = self._centered + 1 if centered else 0
            if self._centered >= config.RECOVERY_FRAMES:
                self._follow()
                return None
        return self._steer(None if turning else error)

    def update(self, frame, error, turning: bool, now: float) -> Optional[Command]:
        size = frame.shape[1::-1]
        frame = self.detector.working_frame(frame)
        self.boxes = self.detector.detect(frame)
        if self.state == "STOP":
            return STOP
        if self.calibration.image_size and size != self.calibration.image_size:
            return self.stop("CAMERA_SIZE_CHANGED")
        if self.deadline is not None and now >= self.deadline:
            return self.stop("TIMEOUT")
        if self.state in ("FOLLOW_LINE", "CHECK"):
            return self._approach(frame, error, turning, now)
        return self._advance(frame, error, turning, now)
