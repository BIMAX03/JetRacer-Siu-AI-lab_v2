"""Xem đề xuất né qua ảnh hoặc video. Không import Car, không mở I2C."""

import argparse
import math
from pathlib import Path

import cv2

from line_following import config
from line_following.detector import LineDetector
from line_following.obstacle_avoidance import ObstacleAvoidance
from line_following.obstacle_calibration import load_calibration


class ObstaclePreview:
    def __init__(self, calibration=None):
        self.line = LineDetector(config.LOWER_YELLOW, config.UPPER_YELLOW)
        self.pilot = ObstacleAvoidance(calibration or load_calibration())
        self.command = None

    def render(self, frame, now):
        error, mask, _ = self.line.get_line_error_moments(frame, draw_debug=False)
        direction, confidence = self.line.check_sharp_turn(mask)
        sharp = direction != 0 and confidence > config.SHARP_TURN_CONFIDENCE
        command = self.command = self.pilot.update(frame, error, sharp, now)
        image = frame.copy()
        h, w = image.shape[:2]
        scale = w / 1450
        unit = max(1, round(w / 55))
        cyan, orange, white = (230, 225, 40), (20, 155, 255), (245, 245, 245)
        dark = (32, 27, 22)

        def label(text, x, y, color):
            cv2.putText(image, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                        scale, color, max(1, round(scale * 2)), cv2.LINE_AA)

        cv2.line(image, (w // 2, 0), (w // 2, h), cyan, 1)
        measurements = []
        for box in self.pilot.boxes:
            (x1, y1), (x2, y2) = box.pixels(image.shape)
            expected = self.pilot.calibration.image_size
            distance = (self.pilot.ground.estimate(box.bottom)
                        if not expected or expected == (w, h) else None)
            cm = "{:.1f} cm".format(distance) if distance is not None else "-- cm"
            text = "y/H={:.3f}  w/W={:.3f}  {}".format(box.bottom, box.width, cm)
            measurements.append(text)
            cv2.rectangle(image, (x1, y1), (x2, y2), cyan, 2)
            cv2.circle(image, ((x1 + x2) // 2, y2), 5, orange, -1)
            x = min(x1, max(0, w - 25 * unit))
            y = y1 if y1 > 6 * unit else min(y2 + 2 * unit, h)
            cv2.rectangle(image, (x, y - 2 * unit), (x + 25 * unit, y), dark, -1)
            label(text, x + unit // 2, y - unit // 2, cyan)

        state = self.pilot.state
        if command is None:
            state = "LINE LOST" if error is None else ("TURN" if sharp else "FOLLOW_LINE")
        status = "{}  {}".format(state, self.pilot.reason).strip()
        info = "Objects: {}    Line: {}".format(
            len(measurements), "--" if error is None else "{:+.2f}".format(error))
        if command is not None:
            info += "    Steer: {:+.2f}    Gas: {:.3f}".format(*command)
        cv2.rectangle(image, (0, 0), (w, 4 * unit), dark, -1)
        label("TEST ONLY  |  " + status, unit, int(1.5 * unit), orange if state == "STOP" else cyan)
        label(info, unit, int(3.3 * unit), white)
        return image, " | ".join([status, info] + measurements)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--image")
    source.add_argument("--video")
    parser.add_argument("--output", help="Ảnh kết quả hoặc video .avi (MJPG)")
    args = parser.parse_args()
    if args.output and Path(args.output).resolve() == Path(args.image or args.video).resolve():
        parser.error("Tệp kết quả phải khác tệp gốc")
    preview = ObstaclePreview()
    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            parser.error("Không đọc được ảnh")
        result, status = preview.render(frame, 0.0)
        print(status)
        if args.output and not cv2.imwrite(args.output, result):
            parser.error("Không ghi được ảnh")
        return

    video = cv2.VideoCapture(args.video)
    writer = None
    try:
        fps = video.get(cv2.CAP_PROP_FPS)
        if not video.isOpened() or not math.isfinite(fps) or fps <= 0:
            parser.error("Không mở được video hoặc không có FPS")
        index = 0
        while True:
            ok, frame = video.read()
            if not ok:
                break
            result, status = preview.render(frame, index / fps)
            print("{:.3f}s | {}".format(index / fps, status))
            if args.output:
                if writer is None:
                    writer = cv2.VideoWriter(args.output, cv2.VideoWriter_fourcc(*"MJPG"),
                                             fps, frame.shape[1::-1])
                    if not writer.isOpened():
                        parser.error("Không tạo được video kết quả")
                writer.write(result)
            index += 1
        if not index:
            parser.error("Không đọc được khung hình nào")
    finally:
        video.release()
        if writer is not None:
            writer.release()


if __name__ == "__main__":
    main()
