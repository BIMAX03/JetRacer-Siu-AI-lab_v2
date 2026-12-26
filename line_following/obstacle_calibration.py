"""Đo trên camera của xe đang đứng yên. Không mở I2C hoặc điều khiển xe."""

import json
import math
from pathlib import Path
from statistics import median
from tempfile import NamedTemporaryFile
from time import monotonic

from line_following import config
from line_following.camera import PilotCamera
from line_following.detector import LineDetector
from line_following.obstacle_avoidance import Calibration, ObstacleAvoidance
from line_following.obstacle_detector import ObstacleDetector


PROFILE = Path(__file__).with_name("obstacle_profile.json")


def load_calibration():
    """Ưu tiên số đo lưu trên xe. Không bỏ qua tệp lỗi để tự chạy với số đo khác."""
    if not PROFILE.exists():
        return Calibration.from_config()
    try:
        data = json.loads(PROFILE.read_text(encoding="utf-8"))
        size = tuple(data["image_size"])
        if len(size) != 2 or any(type(n) is not int or n <= 0 for n in size):
            raise ValueError("Sai kích thước khung hình")
        data["image_size"] = size
        data["rows"] = tuple(tuple(row) for row in data["rows"])
        cal = Calibration(**data)
        if not isinstance(cal.source_id, str) or not cal.source_id:
            raise ValueError("Thiếu nguồn camera")
        values = (cal.width_cm, cal.length_cm, cal.free_width_cm, cal.shift_cm,
                  cal.stop_cm, cal.detect_cm)
        if (any(type(n) not in (int, float) for n in values)
                or any(type(n) not in (int, float) for row in cal.rows for n in row)
                or not ObstacleAvoidance(cal).ready):
            raise ValueError("Sai số đo hoặc thiếu khoảng cách để né")
        return cal
    except (ValueError, KeyError, TypeError, OverflowError) as exc:
        raise ValueError(f"Lỗi {PROFILE.name} ({exc}). Đo lại với --calibrate.") from exc


def _save(cal):
    with NamedTemporaryFile("w", dir=PROFILE.parent, delete=False) as tmp:
        path = Path(tmp.name)
        try:
            json.dump(cal._asdict(), tmp, indent=2, allow_nan=False)
            tmp.flush()
            path.replace(PROFILE)
        finally:
            if path.exists():
                path.unlink()


def _cm(label):
    while True:
        try:
            value = float(input(label + " (cm) > ").replace(",", "."))
            if math.isfinite(value) and value > 0:
                return value
        except ValueError:
            pass
        print("Cần nhập số cm dương.")


def _read(camera, size=None):
    ok, frame = camera.read()
    if not ok or frame is None or (size and frame.shape[1::-1] != size):
        raise RuntimeError("Mất ảnh hoặc thay đổi kích thước ảnh khi đo.")
    return frame


def _sample(camera, size, detector):
    # Bỏ ảnh còn chờ trong camera sau khi người đo vừa di chuyển vật.
    for _ in range(4):
        _read(camera, size)
    xs, ys = [], []
    for _ in range(7):
        boxes = detector.detect(_read(camera, size))
        if len(boxes) != 1:
            raise ValueError("Cần đúng một vật xanh, kiểm tra ánh sáng và ngưỡng HSV.")
        box = boxes[0]
        if box.left <= 0 or box.right >= 1 or box.bottom >= 1:
            raise ValueError("Vật bị cắt ở cạnh hoặc đáy ảnh.")
        xs.append(box.center)
        ys.append(box.bottom)
    if max(xs) - min(xs) > 0.015 or max(ys) - min(ys) > 0.015:
        raise ValueError("Vật dao động trên ảnh. Giữ yên vật và camera.")
    return median(xs), median(ys)


def _measure_row(camera, size, detector, distance):
    print(f"Đặt mép gần của vật cách đầu xe {distance:g} cm, tâm vật giữa vạch.")
    input("Rút tay khỏi ảnh rồi nhấn Enter. ")
    center, bottom = _sample(camera, size, detector)
    if abs(center - 0.5) > 0.08:
        raise ValueError("Vạch và tâm vật cần nằm gần giữa ảnh.")
    offset = _cm("Dịch vật sang một bên, giữ nguyên khoảng cách dọc. Nhập độ dịch ngang")
    other, y = _sample(camera, size, detector)
    if abs(y - bottom) > 0.015 or abs(other - center) < 0.06:
        raise ValueError("Dịch xa hơn theo chiều ngang và giữ nguyên mốc dọc.")
    width = offset / abs(other - center)
    print(f"Mốc {distance:g} cm, y/H = {bottom:.4f}, bề rộng sàn ≈ {width:.1f} cm.")
    return distance, bottom, width


def _check_target(camera, cal):
    """Đánh giá ở mốc thứ ba bằng đúng bộ điều khiển, bỏ toàn bộ lệnh ga/lái."""
    distance = round((cal.shift_cm + cal.stop_cm + cal.detect_cm) / 2, 1)
    input(f"Đặt lại vật giữa vạch, mép gần cách đầu xe {distance:g} cm. Nhấn Enter để kiểm tra. ")
    pilot = ObstacleAvoidance(cal)
    line = LineDetector(config.LOWER_YELLOW, config.UPPER_YELLOW)
    for _ in range(4):
        _read(camera, cal.image_size)
    for _ in range(max(2, config.OBSTACLE_CONFIRM_FRAMES) + 5):
        frame = _read(camera, cal.image_size)
        error, mask, _ = line.get_line_error_moments(frame, draw_debug=False)
        direction, confidence = line.check_sharp_turn(mask)
        sharp = direction != 0 and confidence > config.SHARP_TURN_CONFIDENCE
        command = pilot.update(frame, error, sharp, monotonic())
        if pilot.state == "STOP":
            raise ValueError(f"Kiểm tra tại chỗ thất bại ({pilot.reason}).")
        if len(pilot.boxes) != 1:
            raise ValueError("Không nhận rõ vật tại mốc kiểm tra.")
        estimate = pilot.ground.estimate(pilot.boxes[0].bottom)
        if estimate is None or abs(estimate - distance) > pilot.margin:
            raise ValueError(f"Mốc kiểm tra sai quá {pilot.margin:g} cm. Kiểm tra lại thước và góc máy.")
        if command and command.throttle:
            print(f"Đo được {estimate:.1f} cm, kiểm tra tại chỗ đạt ({pilot.state}).")
            return
    raise ValueError("Chưa xác nhận được vật ổn định trên vạch.")


def calibrate():
    print("Đo tại chỗ, không bật động cơ. Đặt xe thẳng trên vạch và cố định camera.")
    width = _cm("Rộng xe")
    length = _cm("Dài xe")
    side = input("Bên đã kiểm tra trống (left = trái, right = phải) > ").strip().lower()
    if side not in ("left", "right"):
        raise ValueError("Nhập left hoặc right.")
    free = _cm("Bề rộng trống nhỏ nhất từ tâm vạch đến biên bên né")
    shift = _cm("Quãng tiến để dịch ngang đủ và song song vạch")
    stop = _cm("Quãng dừng dự phòng gồm cả độ trễ")
    near = _cm(f"Mốc gần, không quá {stop:g} cm")
    minimum = shift + stop + max(stop, 2 * config.AVOID_MARGIN_CM) + config.AVOID_MARGIN_CM
    far = _cm(f"Mốc xa, lớn hơn {minimum:g} cm")
    if near > stop or far <= minimum:
        raise ValueError("Hai mốc không đủ bao phủ quãng dừng và chuyển ngang.")

    camera = PilotCamera()
    try:
        size = _read(camera).shape[1::-1]
        detector = ObstacleDetector()
        rows = []
        for distance in (near, far):
            while True:
                try:
                    rows.append(_measure_row(camera, size, detector, distance))
                    break
                except ValueError as exc:
                    print(f"{exc} Đo lại mốc này hoặc nhấn Ctrl+C để hủy.")
        # Chừa một khoảng đệm tại mốc xa cho nhiễu vị trí chân vật.
        detect = far - config.AVOID_MARGIN_CM
        cal = Calibration(tuple(rows), side, width, length, free, shift, stop, detect,
                          camera.source_id, size)
        if not ObstacleAvoidance(cal).ready:
            raise ValueError("Thông số chưa đủ để né vật.")
        _check_target(camera, cal)
    finally:
        camera.release()
    _save(cal)
    print(f"Đã lưu {PROFILE}. Mốc bắt đầu né {cal.detect_cm:g} cm.")
    return cal
