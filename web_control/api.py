"""REST API endpoints cho điều khiển JetRacer.

Mỗi endpoint nhận JSON, gọi CarController, trả JSON.
Sử dụng Flask Blueprint để tách riêng API routes khỏi page routes.

Endpoints:
    POST /api/control    {"steering": float, "throttle": float}
    POST /api/heartbeat  {"control_id": str} → giữ lệnh hiện tại
    POST /api/steering   {"value": float}   → điều khiển lái
    POST /api/throttle   {"value": float}   → điều khiển ga
    POST /api/stop       (không cần body)   → dừng khẩn cấp
"""

import math

from flask import Blueprint, request, jsonify

from web_control.controller import ControllerClosed


# Blueprint — nhóm các route bắt đầu bằng /api
api_bp = Blueprint("api", __name__, url_prefix="/api")

# Controller sẽ được inject từ app.py qua hàm init_api()
_controller = None
_collector = None


def init_api(controller, collector) -> None:
    """Inject CarController vào module này.

    Được gọi một lần duy nhất từ app.py khi khởi tạo Flask app.
    Cách này tránh import vòng (circular import) giữa các module.

    Args:
        controller: Instance CarController đã được tạo sẵn.
    """
    global _controller, _collector
    _controller = controller
    _collector = collector


def _control_value(value):
    """Loại dữ liệu không hữu hạn trước khi clamp có thể biến nó thành ga tối đa."""
    if isinstance(value, bool):
        raise ValueError("Expected a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("Expected a finite number")
    return number


@api_bp.errorhandler(ControllerClosed)
def controller_closed(_error):
    return jsonify(status="error", message="Controller shutting down"), 503


@api_bp.route("/heartbeat", methods=["POST"])
def heartbeat():
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or not isinstance(data.get("control_id"), str):
        return jsonify(status="error", message="Missing control_id"), 400
    if not _controller.heartbeat(data["control_id"]):
        return jsonify(status="error", message="Control expired"), 409
    return jsonify(status="ok")


@api_bp.route("/control", methods=["POST"])
def control():
    """Cập nhật đồng thời steering và throttle từ web controller."""
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or "steering" not in data or "throttle" not in data:
        return jsonify({
            "status": "error",
            "message": "Missing 'steering' or 'throttle'",
        }), 400
    try:
        steering_value = _control_value(data["steering"])
        throttle_value = _control_value(data["throttle"])
    except (TypeError, ValueError, OverflowError):
        return jsonify({"status": "error", "message": "Invalid control value"}), 400

    result = _controller.set_control(steering_value, throttle_value)
    return jsonify({"status": "ok", **result})


@api_bp.route("/steering", methods=["POST"])
def steering():
    """Đặt giá trị lái.

    Request JSON:
        {"value": -1.0 .. 1.0}

    Response JSON:
        {"status": "ok", "steering": float, "throttle": float}
    """
    data = request.get_json(silent=True)

    if not isinstance(data, dict) or "value" not in data:
        return jsonify({"status": "error", "message": "Missing 'value'"}), 400

    try:
        value = _control_value(data["value"])
    except (TypeError, ValueError, OverflowError):
        return jsonify({"status": "error", "message": "Invalid 'value'"}), 400

    result = _controller.set_steering(value)

    return jsonify({"status": "ok", **result})


@api_bp.route("/throttle", methods=["POST"])
def throttle():
    """Đặt giá trị ga.

    Request JSON:
        {"value": -1.0 .. 1.0}

    Response JSON:
        {"status": "ok", "steering": float, "throttle": float}
    """
    data = request.get_json(silent=True)

    if not isinstance(data, dict) or "value" not in data:
        return jsonify({"status": "error", "message": "Missing 'value'"}), 400

    try:
        value = _control_value(data["value"])
    except (TypeError, ValueError, OverflowError):
        return jsonify({"status": "error", "message": "Invalid 'value'"}), 400

    result = _controller.set_throttle(value)

    return jsonify({"status": "ok", **result})


@api_bp.route("/stop", methods=["POST"])
def stop():
    """Dừng khẩn cấp — không cần gửi body.

    Response JSON:
        {"status": "ok", "steering": 0.0, "throttle": 0.0}
    """
    result = _controller.stop()

    return jsonify({"status": "ok", **result})


@api_bp.route("/recording/start", methods=["POST"])
def recording_start():
    try:
        result = _collector.start()
    except RuntimeError as exc:
        return jsonify({"status": "error", "message": str(exc)}), 503
    return jsonify({"status": "ok", **result})


@api_bp.route("/recording/stop", methods=["POST"])
def recording_stop():
    return jsonify({"status": "ok", **_collector.stop()})


@api_bp.route("/recording/rate", methods=["POST"])
def recording_rate():
    data = request.get_json(silent=True)
    if data is None or "curve_mode" not in data or not isinstance(data["curve_mode"], bool):
        return jsonify({
            "status": "error",
            "message": "'curve_mode' must be true or false",
        }), 400
    try:
        result = _collector.set_curve_mode(data["curve_mode"])
    except RuntimeError as exc:
        return jsonify({"status": "error", "message": str(exc)}), 409
    return jsonify({"status": "ok", **result})


@api_bp.route("/recording/status", methods=["GET"])
def recording_status():
    return jsonify({"status": "ok", **_collector.status()})
