"""Chiếu điểm ảnh trên mặt sàn sang cm và đo chuyển động trong lúc né."""

import math
from typing import NamedTuple, Optional

import cv2
import numpy as np


class DistanceEstimator:
    """Camera cố định, tâm ảnh thẳng trục xe, sàn phẳng, không nghiêng ngang."""

    def __init__(self, rows):
        self.calibrated = len(rows) >= 2
        if not self.calibrated:
            return
        data = np.asarray(rows, dtype=float)
        if data.shape != (len(rows), 3) or not np.isfinite(data).all():
            raise ValueError("Cần các bộ (khoảng cách cm, y/H, chiều rộng cm)")
        distance, y, width = data[data[:, 1].argsort()].T
        if (y[0] < 0 or y[-1] > 1 or distance[-1] < 0 or width[-1] <= 0
                or np.any(np.diff(y) <= 0) or np.any(np.diff(distance) >= 0)
                or np.any(np.diff(width) >= 0)):
            raise ValueError("Hàng càng gần đáy ảnh phải càng gần xe và hẹp hơn")
        self.y = y
        self.near_cm = distance[-1]
        self.far_cm = distance[0]
        # Trên mặt phẳng, nội suy theo tỷ lệ phối cảnh thay vì tuyến tính theo cm.
        self._inverse_width = 1 / width
        self._depth_ratio = distance / width

    def project(self, points):
        """(x/W, y/H) -> (cm sang phải, cm phía trước đầu xe). Ngoài vùng đo là NaN."""
        if not self.calibrated:
            raise ValueError("Chưa có hai hàng hiệu chỉnh mặt sàn")
        x, y = np.asarray(points, dtype=float).reshape(-1, 2).T
        scale = np.interp(y, self.y, self._inverse_width, left=np.nan, right=np.nan)
        return np.column_stack((x - 0.5, np.interp(y, self.y, self._depth_ratio))) / scale[:, None]

    def estimate(self, bottom: float) -> Optional[float]:
        if not self.calibrated or not self.y[0] <= bottom <= self.y[-1]:
            return None
        return float(self.project([(0.5, bottom)])[0, 1])


class Pose(NamedTuple):
    x: float           # cm, dương sang phải
    forward: float     # cm đã tiến dọc vạch so với lúc bắt đầu né
    heading: float     # radian, dương khi mũi xe hướng sang phải


class GroundMotion:
    """Theo dõi điểm sàn bằng optical flow, bỏ vùng vật nhô lên khỏi mặt sàn."""

    def __init__(self, ground: DistanceEstimator):
        self.ground = ground
        self._transform = np.eye(3)
        self._previous = None

    def _sample(self, frame, boxes):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        mask = np.zeros_like(gray)
        top, bottom = self.ground.y[[0, -1]] * gray.shape[0]
        mask[math.ceil(top):int(bottom)] = 255
        for box in boxes:
            (x1, y1), (x2, y2) = box.pixels(gray.shape)
            cv2.rectangle(mask, (x1 - 8, y1 - 8), (x2 + 8, y2 + 8), 0, -1)
        return gray, mask

    def start(self, frame, boxes):
        self._transform = np.eye(3)
        self._previous = self._sample(frame, boxes)

    def update(self, frame, boxes) -> Optional[Pose]:
        previous, mask = self._previous
        current, current_mask = self._sample(frame, boxes)
        self._previous = current, current_mask
        if previous.shape != current.shape:
            return None
        points = cv2.goodFeaturesToTrack(previous, 100, 0.02, 8, mask=mask)
        if points is None or len(points) < 10:
            return None
        tracked, status, error = cv2.calcOpticalFlowPyrLK(
            previous, current, points, None, winSize=(17, 17), maxLevel=2)
        if tracked is None:
            return None
        h, w = current.shape
        src = points.reshape(-1, 2)
        dst = tracked.reshape(-1, 2)
        x, y = dst.T
        valid = ((status.ravel() == 1) & (error.ravel() < 20)
                 & (x >= 0) & (x < w) & (y >= 0) & (y < h))
        indices = np.flatnonzero(valid)
        ix, iy = dst[indices].astype(int).T
        indices = indices[current_mask[iy, ix] > 0]
        if len(indices) < 10:
            return None
        old = self.ground.project(src[indices] / (w, h))
        new = self.ground.project(dst[indices] / (w, h))
        # Đổi từ hệ tọa độ mới về hệ cũ để lấy chuyển động của xe.
        step, inliers = cv2.estimateAffinePartial2D(
            new, old, method=cv2.RANSAC, ransacReprojThreshold=0.8, maxIters=100)
        if step is None or not np.isfinite(step).all():
            return None
        good = old[inliers.ravel() != 0]
        if len(good) < max(8, 0.65 * len(old)) or np.ptp(good[:, 0]) < 5:
            return None
        scale = np.linalg.norm(step[:, 0])
        if not 0.96 <= scale <= 1.04 or step[0, 0] < 0 or abs(step[0, 1]) > 0.25:
            return None
        # Sàn đứng yên, không tích lũy độ lệch tỉ lệ giữa các khung hình.
        rotation = step[:, :2] / scale
        shift = np.median(good - new[inliers.ravel() != 0] @ rotation.T, axis=0)
        if np.linalg.norm(shift) > 10 or shift[1] < -1:
            return None
        delta = np.eye(3)
        delta[:2, :2], delta[:2, 2] = rotation, shift
        self._transform = self._transform @ delta
        t = self._transform
        return Pose(float(t[0, 2]), float(t[1, 2]), math.atan2(t[0, 1], t[1, 1]))
