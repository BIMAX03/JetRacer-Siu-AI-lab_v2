# 🏎️ JetRacer Autonomous Car

Dự án điều khiển và tự hành cho mô hình xe **JetRacer** chạy trên nền tảng **NVIDIA Jetson**.

---

## 🛠️ Cấu trúc dự án

* **`car.py` & `config.py`**: Lớp điều khiển xe cấp cao (lái, ga) và cấu hình phần cứng.
* **`drivers/`**: Driver giao tiếp I2C/PWM (`PCA9685`, `Servo`, `ESC`, `INA219`).
* **`web_control/`**: Giao diện Web điều khiển từ xa, xem camera trực tuyến & thu thập dữ liệu (Dataset).
* **`line_following/`**: Chế độ bám làn đường bằng xử lý ảnh (OpenCV + PID).
* **`auto_car/`**: Tự hành bằng AI/Deep Learning (PyTorch & tối ưu TensorRT).

---

## 🚀 Hướng dẫn nhanh

### 1. Chạy Web Điều khiển & Thu thập dữ liệu
```bash
python3 web_control/main.py
```
👉 Truy cập giao diện web tại: `http://<IP_JETSON>:5000`

Khi giữ cần ga, vô lăng hoặc bật cruise, trình duyệt tự gia hạn lệnh. Chuyển
sang tab khác, mất tiêu điểm hoặc nhấn phím cách sẽ gửi lệnh dừng. Nếu
không nhận được lệnh mới hoặc heartbeat trong 0,5 giây, server tự dừng xe.

Nếu điều khiển bằng API riêng, gửi lệnh mới định kỳ hoặc dùng `control_id`
từ `POST /api/control` để gọi `POST /api/heartbeat` với JSON
`{"control_id": "..."}`. Giao diện web chờ 125 ms giữa lần xác nhận và lần
gia hạn kế tiếp. Khi nhận HTTP 409, bỏ lệnh cũ và chờ thao tác mới.

### 2. Chạy bám làn đường (Line Following)
```bash
python3 line_following/main.py
```

Xe dừng ngay khi camera báo lỗi hoặc mất vạch trên đường thẳng. Trong cua
gắt, xe cho phép vạch khuất tối đa 0,2 giây và giữ lái tối đa 1,5 giây.
Sau lỗi camera hoặc quá hạn trong cua, xe chờ ảnh mới có vạch gần tâm.
Chỉnh `TURN_LINE_LOSS_SECONDS`, `TURN_TIMEOUT_SECONDS` và `TURN_EXIT_ERROR`
trong [line_following/config.py](line_following/config.py).

### Bám vạch và né vật xanh trên xe thật

Dừng các chương trình khác đang giữ camera hoặc điều khiển xe. Trên Jetson,
đặt xe trên vạch vàng thẳng, chọn một bên đã kiểm tra trống rồi chạy

```bash
python3 -m line_following.main --avoid
```

Lần đầu, lệnh hướng dẫn [đo xe và camera](line_following/OBSTACLES.md) nếu
thiếu số đo. **Khi đã có số đo, lệnh khởi động ESC và xe có thể chạy ngay.**
Nhấn `Ctrl+C` để dừng. Dùng `--calibrate` thay cho `--avoid` để chỉ đo.
Chế độ mặc định và dịch vụ bám line vẫn dùng lệnh cũ.

### 3. Chạy [Autopilot với TensorRT](auto_car/Readme.MD)

Khi đã có `auto_car/road_following_trt.pth` trên Jetson, chạy từ thư mục gốc.

```bash
python3 -m auto_car.autopilot
```

Autopilot dừng và thoát vòng điều khiển khi camera báo lỗi. Trong cả hai
chế độ tự hành, nếu xe đang chạy mà camera hoặc xử lý ảnh bị treo, bộ
giám sát sẽ đưa ga và lái về 0 sau tối đa 0,5 giây theo cấu hình mặc định.

---

## ⚙️ Cấu hình phần cứng
Chỉnh kênh PWM, giới hạn góc lái, dải ga và thời gian chờ cho web
(`CONTROL_TIMEOUT_SECONDS`) và tự hành (`FRAME_TIMEOUT_SECONDS`) trong
[`config.py`](config.py).

## Kiểm thử không cần phần cứng

Các lệnh sau dùng xe và camera giả lập. Phần xử lý ảnh dùng OpenCV và NumPy.
Kiểm thử web dùng Flask và Node.js 22.

```bash
python3 -m unittest tests.test_line_safety tests.test_obstacle_avoidance tests.test_web_safety tests.test_autopilot
node tests/web/test_controller.js
```

Các script `tests/test_esc.py` và `tests/test_servo.py` giao tiếp trực tiếp
với phần cứng khi được import.
