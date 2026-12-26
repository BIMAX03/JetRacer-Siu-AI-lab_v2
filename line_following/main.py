"""Line Following Autopilot — Vòng lặp chính điều khiển xe dò line."""

import argparse
import signal
import threading
from time import monotonic, sleep

if not __package__:
    # Chạy trực tiếp theo README cũng phải nạp config phần cứng từ thư mục gốc.
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import config as hardware
from line_following.camera import PilotCamera
from line_following.detector import LineDetector
from line_following.obstacle_avoidance import ObstacleAvoidance
from line_following.obstacle_calibration import calibrate, load_calibration
from line_following.pid import PIDController
from line_following import config
from car import Car, CommandWatchdog


def main(avoidance=None) -> None:
    """Chỉ mở bộ điều khiển xe sau khi kiểm tra camera đã hiệu chỉnh."""
    if avoidance is None and config.OBSTACLE_ENABLED:
        avoidance = ObstacleAvoidance(load_calibration())
    if avoidance and not avoidance.ready:
        raise ValueError("Chưa đủ số đo để né. Chạy với --calibrate trước.")

    cam = PilotCamera()
    try:
        if avoidance:
            cal = avoidance.calibration
            if cal.source_id:
                ok, frame = cam.read()
                if (not ok or frame is None or cam.source_id != cal.source_id
                        or frame.shape[1::-1] != cal.image_size):
                    raise RuntimeError("Ảnh khác camera khi đo. Kiểm tra camera hoặc chạy --calibrate.")
            print(f"[OBSTACLE] Chạy thật, né {cal.side}, mốc {cal.detect_cm:g} cm, "
                  f"giới hạn ga {config.AVOID_THROTTLE:g}. Ctrl+C để dừng.")
        _drive(cam, avoidance)
    finally:
        cam.release()


def _drive(cam, avoidance):
    car = Car()
    detector = LineDetector(config.LOWER_YELLOW, config.UPPER_YELLOW)
    pid = PIDController()
    drive_lock = threading.RLock()
    watchdog = CommandWatchdog(car.stop, drive_lock)

    turn_dir = 0
    turn_deadline = line_deadline = 0.0
    waiting_for_center = False
    stopped = False

    def stop_motion(wait_for_center):
        nonlocal turn_dir, waiting_for_center, stopped
        if not stopped:
            with drive_lock:
                car.stop()
                watchdog.cancel()
            pid.reset()
            stopped = True
            if not avoidance or avoidance.state == "FOLLOW_LINE":
                print("[STOP] Dừng xe, chờ tìm lại vạch.")
        turn_dir = 0
        waiting_for_center = wait_for_center

    def abort_avoidance(reason):
        avoidance.stop(reason)
        stop_motion(wait_for_center=True)
        print(f"[OBSTACLE] STOP {reason}")

    try:
        car.arm(duration=hardware.ESC_ARM_SECONDS)
        print("Xe bắt đầu chạy... Nhấn Ctrl+C để dừng.")
        while True:
            ok, frame = cam.read()
            if not ok or frame is None:
                if avoidance:
                    abort_avoidance("CAMERA_LOST")
                    break
                stop_motion(wait_for_center=True)
                sleep(1.0 / config.FRAME_FPS)
                continue

            frame_time = monotonic() if avoidance else None
            error, mask, _ = detector.get_line_error_moments(frame, draw_debug=False)
            direction, confidence = detector.check_sharp_turn(mask)
            now = monotonic()

            command = None
            if avoidance:
                previous = avoidance.state
                sharp = direction != 0 and confidence > config.SHARP_TURN_CONFIDENCE
                command = avoidance.update(frame, error, bool(turn_dir) or sharp, now)
                now = monotonic()
                if watchdog.expired or now - frame_time >= hardware.FRAME_TIMEOUT_SECONDS:
                    command = avoidance.stop("STALE_FRAME")
                hold = command is not None and not command.throttle
                if hold:
                    stop_motion(wait_for_center=True)
                if previous != avoidance.state:
                    print(f"[OBSTACLE] {avoidance.state} {avoidance.reason}")
                if avoidance.state == "STOP":
                    break
                if hold:
                    continue

            if command is None:
                if error is not None:
                    line_deadline = now + config.TURN_LINE_LOSS_SECONDS

                # Không vào lại cùng một cua ngay sau khi hết hạn.
                if error is not None and abs(error) < config.TURN_EXIT_ERROR:
                    turn_dir = 0
                    waiting_for_center = False
                elif turn_dir and (now >= turn_deadline or now >= line_deadline):
                    stop_motion(wait_for_center=True)
                    continue
                elif (not turn_dir and not waiting_for_center and error is not None
                      and direction and confidence > config.SHARP_TURN_CONFIDENCE):
                    turn_dir = direction
                    turn_deadline = now + config.TURN_TIMEOUT_SECONDS

            if command is not None:
                # Khi né, chỉ bộ né được quyết định ga và lái, kể cả khi khuất vạch.
                turn_dir = 0
                waiting_for_center = False
                pid.reset()
                steering, throttle = command
                turn_status = avoidance.state
            elif turn_dir:
                # 1. GẶP CUA: Lập tức khóa cứng vô lăng + hạ ga (Cùng một lúc)
                steering = turn_dir * config.MAX_STEERING
                throttle = config.BASE_THROTTLE_CUA
                pid.reset()
                turn_status = "TURN"

            elif error is not None and not waiting_for_center:
                # 2. ĐƯỜNG THẲNG: PID điều khiển lái + giữ ga nhanh
                steering, _ = pid.compute(error)
                throttle = config.BASE_THROTTLE
                turn_status = "PID "

            else:
                # 3. MẤT LINE: Dừng khẩn cấp
                stop_motion(wait_for_center=waiting_for_center)
                continue

            if avoidance:
                # Cùng mức ga đã đo quãng dừng, kể cả lúc đang bám vạch.
                throttle = min(throttle, config.AVOID_THROTTLE)
            with drive_lock:
                if watchdog.expired:
                    if avoidance:
                        abort_avoidance("STALE_FRAME")
                        break
                    stop_motion(wait_for_center=True)
                    continue
                timeout = hardware.FRAME_TIMEOUT_SECONDS
                if avoidance:
                    now = monotonic()
                    timeout -= now - frame_time
                    if command is not None:
                        timeout = min(timeout, avoidance.deadline - now)
                if turn_dir:
                    timeout = min(timeout, turn_deadline - now, line_deadline - now)
                if timeout <= 0:
                    if avoidance:
                        abort_avoidance("TIMEOUT")
                        break
                    stop_motion(wait_for_center=True)
                    continue
                watchdog.refresh(timeout)
                stopped = False
                car.steering(steering)
                car.throttle(throttle)

            # In log ra terminal
            err_str = f"{error:.1f}" if error is not None else "None"
            print(f"[{turn_status}] Error: {err_str:>6} | Steering: {steering:>5.2f} | Throttle: {throttle:>4.2f} | Turn Conf: {confidence:.2f}")

    except KeyboardInterrupt:
        print("\nĐã nhận Ctrl+C.")

    finally:
        # LUÔN dừng xe trước khi thoát
        try:
            with drive_lock:
                car.stop()
        finally:
            watchdog.close()
        print("Đã dừng xe.")


def cli(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--calibrate", action="store_true",
                      help="Đo camera và lưu thông số, không điều khiển xe")
    mode.add_argument("--avoid", action="store_true",
                      help="Chạy xe thật bám line và né vật xanh, hướng dẫn đo nếu chưa có")
    args = parser.parse_args(argv)
    try:
        if args.calibrate:
            calibrate()
        elif args.avoid:
            pilot = ObstacleAvoidance(load_calibration())
            if not pilot.ready:
                pilot = ObstacleAvoidance(calibrate())
                input("Dọn vùng chạy, đặt vật ở xa mốc bắt đầu né. Enter để chạy thật, Ctrl+C để hủy. ")
            main(pilot)
        else:
            main()
    except (KeyboardInterrupt, EOFError):
        print("\nĐã hủy.")
    except (ImportError, OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    cli()
