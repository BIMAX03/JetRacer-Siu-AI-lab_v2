"""Sa bàn giả lập cho thử nghiệm kín vòng. Không truy cập xe hay camera."""

import argparse
import math
from unittest.mock import patch

import cv2
import numpy as np

from line_following import config
from line_following.distance_estimator import Pose
from line_following.obstacle_avoidance import Calibration
from tests.obstacle_preview import ObstaclePreview


def floor_row(z):
    """Phép chiếu của camera ảo, không dùng các mốc này cho xe thật."""
    return z, (0.94 - 0.004 * z) / (1 + 0.01 * z), 95 * (1 + 0.01 * z)


SETTINGS = dict(OBSTACLE_GROUND_ROWS=(floor_row(5), floor_row(110)),
                CAR_WIDTH_CM=16, CAR_LENGTH_CM=28, AVOID_FREE_WIDTH_CM=68,
                AVOID_MARGIN_CM=4, AVOID_SHIFT_CM=52, OBSTACLE_STOP_CM=12,
                OBSTACLE_DETECT_CM=105, AVOID_TIMEOUT_SECONDS=10, RECOVERY_TIMEOUT_SECONDS=4)
OBJECT_Z = 102


class Track:
    def __init__(self):
        self.floor = np.full((1000, 900, 3), 172, np.uint8)
        for px, py in np.random.RandomState(2).randint(0, 900, (4500, 2)):
            cv2.circle(self.floor, (int(px), int(py)), 3, (98, 98, 98), -1)
        self.floor[:, 440:461] = (0, 230, 230)
        self.corners = np.float32([[0, 0], [899, 0], [899, 999], [0, 999]])
        self.pose = Pose(0, 0, 0)

    def _local(self, px, pz):
        x, z, heading = self.pose
        dx, dz = px - x, pz - z
        c, s = math.cos(heading), math.sin(heading)
        return dx * c - dz * s, dx * s + dz * c

    @staticmethod
    def _pixel(x, z):
        _, y, width = floor_row(z)
        return round(480 * (0.5 + x / width)), round(270 * y)

    def frame(self, obstacle_z=OBJECT_Z):
        dst = np.float32([self._pixel(*self._local((u - 450) / 3, (920 - v) / 3))
                          for u, v in self.corners])
        image = cv2.warpPerspective(self.floor, cv2.getPerspectiveTransform(self.corners, dst),
                                    (480, 270))
        x, z = self._local(0, obstacle_z)
        if z > 0:
            px, py = self._pixel(x, z)
            r = round(480 * 5 / floor_row(z)[2])
            cv2.rectangle(image, (px - r, py - 2 * r), (px + r, py), (54, 96, 12), -1)
        return image

    def move(self, command):
        if command is None or not command.throttle:
            return
        # Mô hình xe đạp đơn giản, vị trí tham chiếu ở đầu xe.
        x, z, heading = self.pose
        step = 1.5 * command.throttle / 0.065
        delta = command.steering * 0.55
        self.pose = Pose(x + step * math.sin(heading + delta),
                         z + step * math.cos(heading + delta),
                         heading + step * math.sin(delta) / 20)


def simulation(side):
    with patch.multiple(config, AVOID_SIDE=side, **SETTINGS):
        track, preview = Track(), ObstaclePreview(Calibration.from_config())
        for index in range(310):
            image, status = preview.render(track.frame(), index / 30)
            state = preview.pilot.state
            yield index, state, status, track.pose, image
            if state in ("FOLLOW_LINE", "STOP"):
                break
            track.move(preview.command)


def overview(image, pose, trail):
    """Bên trái là ảnh mà thuật toán nhận, bên phải là vị trí thật trong mô phỏng."""
    panel = np.full((540, 320, 3), (33, 25, 19), np.uint8)
    x, z, a = pose
    front = (round(160 + 1.8 * x), round(463 - 1.8 * z))
    trail.append(front)
    cv2.line(panel, (160, 55), (160, 524), (15, 202, 255), 5)
    cv2.circle(panel, (160, round(463 - 1.8 * (OBJECT_Z + 5))), 10, (95, 198, 70), -1)
    cv2.polylines(panel, [np.int32(trail)], False, (235, 217, 64), 2)
    center = (front[0] - 25 * math.sin(a), front[1] + 25 * math.cos(a))
    car = cv2.boxPoints((center, (29, 50), math.degrees(a)))
    cv2.fillConvexPoly(panel, np.int32(car), (239, 233, 220))
    cv2.circle(panel, front, 5, (255, 110, 10), -1)
    cv2.putText(panel, "SIMULATION", (20, 32), cv2.FONT_HERSHEY_SIMPLEX,
                0.75, (240, 240, 240), 2, cv2.LINE_AA)
    return np.hstack([cv2.resize(image, (960, 540)), panel])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", choices=("left", "right"), default="left")
    parser.add_argument("--output", help="Ghi video mô phỏng .avi (MJPG)")
    args = parser.parse_args()
    writer = None
    trail = []
    previous = None
    returned = False
    try:
        if args.output:
            writer = cv2.VideoWriter(args.output, cv2.VideoWriter_fourcc(*"MJPG"), 30, (1280, 540))
            if not writer.isOpened():
                parser.error("Không ghi được video")
        for index, state, status, pose, image in simulation(args.side):
            if state != previous:
                print("{:.2f}s | {}".format(index / 30, status))
                returned = previous == "RECOVER_LINE" and state == "FOLLOW_LINE"
                previous = state
            if writer is not None:
                writer.write(overview(image, pose, trail))
    finally:
        if writer is not None:
            writer.release()
    if not returned:
        raise SystemExit("Xe mô phỏng chưa trở về vạch.")


if __name__ == "__main__":
    main()
