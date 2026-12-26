# auto_car

Module chạy tự động (autopilot) cho JetRacer, dùng model behavior cloning
đã train (`ResNet-18 + steering_prev/throttle multi-input`).

## Cấu trúc

```
auto_car/
├── convert_trt.py            # convert .pth -> TensorRT (.pth -> _trt.pth)
├── autopilot.py               # vòng lặp inference thật, điều khiển xe
├── road_following_model.pth   # <- copy model đã train từ server vào đây
├── road_following_trt.pth     # <- sinh ra sau khi chạy convert_trt.py
└── Readme.MD
```

## Quy trình sử dụng

### 1. Copy model đã train

Từ server đã chạy `train.py`, copy file `road_following_model.pth` vào
đúng thư mục `auto_car/` trên Jetson Nano. Nếu đã có
`road_following_trt.pth` cho Jetson này, đặt file đó vào `auto_car/` và
chuyển đến bước 3.

```bash
scp road_following_model.pth jet-ai-lab@jetailab-desktop:~/Jetracer/JetRacer/auto_car/
```

### 2. Convert sang TensorRT (chạy TRÊN Jetson Nano)

`convert_trt.py` cần import `MultiInputSteeringNet` từ `xe_tu_chay.model`.
Module này phải lấy từ mã nguồn huấn luyện và có trong đường dẫn import của
Python trên Jetson. Repo hiện không kèm module đó hoặc trọng số mô hình.

```bash
cd ~/Jetracer/JetRacer
python3 -m auto_car.convert_trt
```

Kết quả được lưu ở `auto_car/road_following_trt.pth`.

### 3. Chạy autopilot

**Trước tiên, đặt xe lên giá đỡ (bánh không chạm đất)** để kiểm tra servo
phản ứng hợp lý theo camera trước khi cho xe chạy thật.

```bash
python3 -m auto_car.autopilot
```

Mặc định `throttle = 0.2` (rất chậm) — chỉnh trong `autopilot.py`
(`DEFAULT_THROTTLE`) sau khi đã xác nhận an toàn.

Autopilot dùng `Car` trong [car.py](../car.py) để khởi động ESC, giới hạn
lái và ga theo [config.py](../config.py). Khi nhấn `Ctrl+C`, camera báo
lỗi hoặc suy luận thất bại, xe dừng và thoát vòng điều khiển. Nếu camera
hoặc suy luận bị treo khi xe đang chạy, bộ giám sát gọi `Car.stop()` sau
`FRAME_TIMEOUT_SECONDS` tính từ lệnh gần nhất và bỏ qua kết quả đến muộn.

## Lưu ý quan trọng

- `model.py` phải **khớp tuyệt đối** với kiến trúc dùng lúc train — nếu
  `train.py` bên ngoài `xe_tu_chay/` định nghĩa `MultiInputSteeringNet`
  riêng, nên sửa `train.py` để import từ `xe_tu_chay.model` thay vì định
  nghĩa lặp lại, tránh lệch kiến trúc giữa train và inference.
- `convert_trt.py` phải chạy **trên chính Jetson Nano**, không chạy trên
  server train — TensorRT tối ưu theo phần cứng cụ thể.
