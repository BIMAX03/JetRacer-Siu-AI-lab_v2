"""Cấu hình cho thuật toán dò line (Line Following).

Chứa các tham số hiệu chỉnh màu sắc, bộ điều khiển PID và các thiết lập
vận hành của xe khi chạy chế độ dò line.
"""

import numpy as np

# --- Cấu hình lọc màu HSV (Yellow Line) ---
# Dải màu vàng mặc định cho sa bàn (cần tinh chỉnh tùy điều kiện ánh sáng thực tế)
LOWER_YELLOW = np.array([20, 100, 100], dtype=np.uint8)
UPPER_YELLOW = np.array([30, 255, 255], dtype=np.uint8)

# --- Cấu hình Vùng quan tâm (ROI) ---
# Chỉ xử lý phần dưới của bức ảnh để tránh nhiễu và tăng tốc độ xử lý
ROI_START_ROW_PCT = 0.3  # phần trăm chiều cao ảnh được giữ lại

# --- Đường quét đích (Scan Line) ---
## Tỷ lệ chiều cao dòng quét trên vùng ROI dùng để tính sai số lệch tâm
SCAN_LINE_Y_PCT = 0.6    # Nằm ở 60% chiều cao của vùng ROI

# Cấu hình Camera
CSI_CAPTURE_SIZE = (1280, 720)  # Chọn (1920, 1080) nếu cảm biến cần chế độ này ở 30 FPS
CAMERA_INDEX = 0          # 0: Camera mặc định / USB Cam, hoặc đường dẫn RTSP / video file
FRAME_WIDTH = 640         # Khuyến nghị 320x240 hoặc 640x360 để giữ FPS > 30 trên Raspberry Pi/Jetson
FRAME_HEIGHT = 480
FRAME_FPS = 30

# Thông số PID cho vô lăng (steering)
KP = 0.3 # Tỷ lệ phần trăm vô lăng cần bẻ so với góc lệch tâm
KI = 0.0 # Tỷ lệ phần trăm vô lăng cần bẻ so với tổng sai số tích lũy
KD = 0.07 # Tỷ lệ phần trăm vô lăng cần bẻ so với tốc độ thay đổi của sai số

BASE_THROTTLE = 0.09# Tốc độ cơ bản khi chạy thẳng
BASE_THROTTLE_CUA = 0.08 # Tốc độ cơ bản khi cua

MAX_STEERING = 1.0 # gốc lái tối đa

# Ngưỡng quyết định rẽ gấp (Tăng lên nếu xe bị rẽ nhầm ở đoạn thẳng)
SHARP_TURN_CONFIDENCE = 0.46
TURN_EXIT_ERROR = 0.4            # Vạch đã về gần tâm, có thể trả lái cho PID
TURN_TIMEOUT_SECONDS = 1.5       # Thời gian tối đa giữ lái hết cỡ
TURN_LINE_LOSS_SECONDS = 0.20    # Cho phép vạch khuất ngắn trong cua

PRE_TURN_CONFIDENCE = 0.20

# --- Né một vật xanh tĩnh trên đoạn thẳng ---
OBSTACLE_ENABLED = False        # --avoid bật riêng cho lần chạy hiện tại
LOWER_OBSTACLE_HSV = np.array([65, 65, 25], dtype=np.uint8)
UPPER_OBSTACLE_HSV = np.array([102, 255, 255], dtype=np.uint8)
OBSTACLE_MIN_AREA = 0.0012       # Tỉ lệ diện tích khung hình
OBSTACLE_CONFIRM_FRAMES = 3

# Bộ thông số ban đầu. --calibrate đo hình học camera riêng trên từng xe
# và lưu kết quả vào obstacle_profile.json. Không suy ra ảnh từ kích thước xe.
# Mỗi hàng gồm (cm từ đầu xe, y/H, bề rộng sàn cả khung hình ở hàng đó).
OBSTACLE_GROUND_ROWS = ()
CAR_WIDTH_CM = 19.2
CAR_LENGTH_CM = 24.3
AVOID_SIDE = "left"             # Một phía cố định đã kiểm tra trên sa bàn
AVOID_FREE_WIDTH_CM = 40.0      # Từ tâm vạch đến biên bên né
AVOID_MARGIN_CM = 5.0
AVOID_SHIFT_CM = 55.0           # Quãng chuyển ngang dự kiến, cần kiểm tra trên xe
OBSTACLE_STOP_CM = 15.0         # Quãng dừng dự phòng gồm cả độ trễ
OBSTACLE_NEAR_CM = 10.0         # Mốc gần để đặt vật khi đo
OBSTACLE_FAR_CM = 110.0         # Mốc xa để đặt vật khi đo
OBSTACLE_DETECT_CM = OBSTACLE_FAR_CM - AVOID_MARGIN_CM
AVOID_THROTTLE = 0.065
AVOID_MAX_STEERING = 0.65
AVOID_TIMEOUT_SECONDS = 8.0
AVOID_PROGRESS_SECONDS = 0.7    # Dừng nếu không đo được thêm 1 cm tiến
RECOVERY_TIMEOUT_SECONDS = 3.0
RECOVERY_CENTER_ERROR = 0.12
RECOVERY_FRAMES = 4
