"""Tách vật xanh khỏi nền và vạch vàng. Tọa độ tính theo toàn khung ảnh."""

from typing import List, NamedTuple

import cv2
import numpy as np

from line_following import config


class Obstacle(NamedTuple):
    left: float
    top: float
    right: float
    bottom: float
    area: float

    @property
    def center(self):
        return (self.left + self.right) / 2

    @property
    def width(self):
        return self.right - self.left

    def pixels(self, shape):
        h, w = shape[:2]
        return ((int(self.left * w), int(self.top * h)),
                (int(self.right * w), int(self.bottom * h)))


class ObstacleDetector:
    def __init__(self):
        self._kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))

    @staticmethod
    def working_frame(frame):
        """Dùng chung ảnh nhỏ cho HSV và optical flow."""
        h, w = frame.shape[:2]
        if w > 480:
            return cv2.resize(frame, (480, round(h * 480 / w)), interpolation=cv2.INTER_AREA)
        return frame

    def detect(self, frame: np.ndarray) -> List[Obstacle]:
        """Trả về tất cả ứng viên, ưu tiên chân vật gần đáy ảnh nhất."""
        frame = self.working_frame(frame)
        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (3, 3), 0), cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, config.LOWER_OBSTACLE_HSV, config.UPPER_OBSTACLE_HSV)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel)
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        boxes = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < config.OBSTACLE_MIN_AREA * w * h:
                continue
            x, y, width, height = cv2.boundingRect(contour)
            if area < 0.35 * width * height:
                continue
            boxes.append(Obstacle(x / w, y / h, (x + width) / w, (y + height) / h,
                                  area / (w * h)))
        return sorted(boxes, key=lambda box: box.bottom, reverse=True)
