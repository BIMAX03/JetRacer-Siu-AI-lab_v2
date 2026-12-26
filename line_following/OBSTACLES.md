# Bám vạch và né vật xanh trên JetRacer

Bản đầu tiên dành cho **một vật trụ xanh đứng yên trên vạch vàng thẳng**.
Chọn trước một bên đã kiểm tra có đủ chỗ trên sa bàn. Xe có thể rời vạch,
đi qua vật và quay về vạch. Xe không tự nhận dạng mép đường, người, vật
khác màu hay các chướng ngại bên hông.

## Chạy thật trên Jetson

Từ thư mục gốc, dừng web điều khiển, web thử camera và các tiến trình tự hành
đang chạy. Nếu dùng systemd, kiểm tra `jetracer.service` và `line_following.service`.
Đặt xe giữa vạch, chọn đoạn thẳng trống đủ dài để xe quay lại và chuẩn bị
ngắt nguồn động cơ khi cần.

```bash
python3 -m line_following.main --avoid
```

**Lệnh này điều khiển servo và ESC.** Khi thiếu số đo, chương trình hướng dẫn
đo tại chỗ rồi chờ Enter trước khi khởi động xe. Khi đã có số đo, lệnh trên
khởi động ESC ngay sau khi kiểm tra camera. Nhấn `Ctrl+C` để trả ga về 0
và lái về giữa. Lệnh không có `--avoid` vẫn chạy bám vạch mặc định.

Đặt vật xa hơn mốc bắt đầu né mà chương trình in ra. **Vị trí cách đầu xe
10 cm trong ảnh mẫu dùng để kiểm tra nhận diện.** Nếu khoảng cách còn lại
không đủ cho quãng chuyển ngang và quãng dừng, xe trả ga về 0 và kết thúc
phiên. Xe không lùi để lấy đà.

### Đo tại chỗ, không bật động cơ

Muốn đo riêng hoặc cập nhật số đo, chạy

```bash
python3 -m line_following.main --calibrate
```

Nhấn **Enter** để dùng bộ thông số sẵn có hoặc gõ `sua` để chỉnh từng giá trị.
Trong lúc chỉnh, Enter giữ số trong ngoặc vuông. Nếu nhập sai một mốc, chỉ
cần nhập lại mốc đó.

| Thông số | Mặc định |
|---|---|
| Xe dài × rộng | 24,3 × 19,2 cm |
| Phía né và bề rộng trống tính từ tâm vạch | Trái, 40 cm |
| Quãng tiến để chuyển ngang | 55 cm |
| Quãng dừng dự phòng, gồm độ trễ và phần xe còn trôi | 15 cm |
| Mốc gần và xa | 10 cm và 110 cm |
| Mốc bắt đầu kiểm tra né | 105 cm |

Các quãng đường trên là giá trị thử ban đầu. Kiểm tra khoảng trống bên trái
trên toàn đoạn và đo lại quãng chuyển ngang, quãng dừng trên đoạn trống
với mức ga đang dùng (`--avoid` giới hạn ga ở `0.065`).

Cố định góc camera, để xe đứng yên thẳng vạch và dùng thước đo từ đầu xe
đến mép gần nhất của vật. Với bộ mặc định, thực hiện lần lượt các bước sau.

1. Đặt vật giữa vạch ở **10 cm**. Rút tay, nhấn Enter. Dịch vật ngang
   **7 cm** theo thước, giữ nguyên khoảng cách dọc rồi nhấn Enter.
2. Đặt lại vật giữa vạch ở **110 cm**. Nhấn Enter. Dịch vật ngang
   **20 cm** rồi nhấn Enter. Ở cả hai mốc, nếu dịch khác số gợi ý, hãy
   nhập số cm đã dịch thực tế. Giữ hai cạnh và chân vật trong ảnh.
3. Đặt lại vật giữa vạch ở **87,5 cm** rồi nhấn Enter để kiểm tra. Chương
   trình kiểm tra khoảng cách, vạch, khoảng trống đã khai báo và khả năng
   theo dõi sàn. Khi đạt, số đo được lưu vào `line_following/obstacle_profile.json`
   trên xe. Nếu kiểm tra thất bại, tệp cũ vẫn còn nguyên.

Đo lại khi thay đổi vị trí camera, ga, lái, tải xe, mặt sàn hoặc bên né.
Chương trình đối chiếu nguồn và độ phân giải, không tự phát hiện được việc
camera bị nghiêng hay dịch chuyển. Thử trên sa bàn trống có người giám sát.
Kiểm tra tại chỗ chưa xác nhận được quỹ đạo thực tế khi xe di chuyển.

## Thử trên máy tính

Từ thư mục gốc, chạy với Python, NumPy và OpenCV. Các lệnh thử dưới đây
không phát lệnh tới phần cứng.

```bash
python3 -m tests.obstacle_demo --output /tmp/ne-trai.avi
python3 -m tests.obstacle_demo --side right --output /tmp/ne-phai.avi
python3 -m unittest -v tests.test_obstacle_avoidance tests.test_obstacle_live
```

Mô phỏng tạo ảnh từ vị trí xe ở từng bước. Lệnh lái tính từ ảnh sẽ quyết định
vị trí và ảnh tiếp theo. Bên trái video là ảnh camera giả lập, bên phải là
đường xe đi nhìn từ trên. Các số đo trong mô phỏng chỉ dùng cho sa bàn ảo.

Để thử ảnh hoặc video thật, thay tên tệp đầu vào trong các lệnh sau.

```bash
python3 -m tests.obstacle_preview --image anh.png --output /tmp/nhan-dien.jpg
python3 -m tests.obstacle_preview --video chay.mp4 --output /tmp/kiem-tra.avi
```

Một ảnh đơn dùng để thử nhận diện. Khi xem lại video, lệnh đề xuất không
thay đổi được quỹ đạo đã ghi. Có thể bỏ `--output` để chỉ xem log.

## Xem camera thật trên Jetson

Dừng các tiến trình khác đang giữ camera CSI. Chạy lệnh sau rồi truy cập
`http://<IP-JETSON>:5050` và chọn **Né vật cản · mô phỏng**.

```bash
python3 -m tests.test_camera
```

Khung xanh bao quanh vật. Chấm cam đánh dấu chân vật. `y/H` là vị trí chân vật
từ mép trên chia chiều cao ảnh, `w/W` là bề rộng khung vật chia bề rộng ảnh.
`-- cm` nghĩa là chưa đủ mốc hoặc điểm nằm ngoài vùng đo. Chọn lại chế độ
mô phỏng để khởi tạo phiên mới sau khi dừng. Khi đo nhiều mốc, có thể giữ
nguyên chế độ vì khung nhận diện vẫn cập nhật cả khi hiện `STOP`.

Ảnh mẫu ở khoảng 10 cm cho `y/H ≈ 0.756` và `w/W ≈ 0.296`. Đo lại trên
luồng camera thật vì ảnh chụp màn hình có thể bị cắt. Nếu CSI không hỗ trợ
1280×720 ở 30 FPS, thử `CSI_CAPTURE_SIZE = (1920, 1080)` theo
[hướng dẫn căn camera](../tests/web/README.md). Giữ nguyên chế độ và góc
camera từ lúc đo đến khi chạy.

## Nhập số đo thủ công trong [config.py](config.py)

Nếu đã dùng `--calibrate`, bỏ qua phần này. Chế độ xem trước và chạy thật
đều ưu tiên tệp số đo trên xe. Khi chưa có tệp, có thể nhập thủ công như sau.

1. Đặt xe trên sàn phẳng, đầu xe hướng dọc vạch, camera ở giữa và cân ngang.
   Dùng thước đặt các mốc từ đầu xe đến điểm tiếp xúc gần nhất của vật với sàn.
   Ghi ít nhất hai mốc, nên có thêm các mốc trung gian và một mốc xa hơn vị trí bắt đầu né.
2. Ở mỗi mốc, ghi `y/H` và đo bề rộng sàn ứng với toàn bộ chiều ngang khung
   hình tại hàng đó. Có thể dùng một đoạn thước nằm ngang trên sàn. Nếu đoạn
   dài 20 cm chiếm 1/4 chiều ngang ảnh ở hàng đang đo thì bề rộng là 80 cm.
3. Điền `OBSTACLE_GROUND_ROWS` theo dạng `((d1, y1, w1), (d2, y2, w2), ...)`.
   Mỗi bộ gồm khoảng cách cm, `y/H` và bề rộng sàn cm. Hàng càng gần đáy ảnh,
   khoảng cách và bề rộng càng nhỏ. Kiểm tra sai số ở một mốc chưa dùng để
   hiệu chỉnh. Không nhập trực tiếp `w/W` vào cột bề rộng sàn.
4. Điền các số đo còn lại bên dưới. Chạy lại màn hình mô phỏng và kiểm tra
   khi đẩy xe bằng tay dọc theo đường né. Cần có đủ chi tiết trên mặt sàn
   để theo dõi chuyển động. Sàn trơn hoặc phản sáng có thể làm mất dấu.

| Cấu hình | Dữ liệu cần đo hoặc chọn |
|---|---|
| `CAR_WIDTH_CM`, `CAR_LENGTH_CM` | Kích thước bao ngoài của xe |
| `AVOID_SIDE` | `"left"` hoặc `"right"`, cố định cho cả lượt |
| `AVOID_FREE_WIDTH_CM` | Bề rộng trống nhỏ nhất từ tâm vạch đến biên bên né trên toàn đoạn |
| `AVOID_MARGIN_CM` | Khoảng dự phòng cho sai số đo và khoảng hở |
| `AVOID_SHIFT_CM` | Quãng tiến dọc đường để xe dịch ngang đủ và trở lại hướng song song |
| `OBSTACLE_STOP_CM` | Quãng đường từ lúc cần dừng đến lúc đứng yên, gồm cả độ trễ. Phải nằm trong vùng đo |
| `OBSTACLE_DETECT_CM` | Lớn hơn tổng quãng chuyển ngang và quãng dừng, không vượt mốc xa nhất |

## Đọc trạng thái khi chạy

| Trạng thái | Hành vi |
|---|---|
| `CHECK` | Trả ga về 0, đợi xe hết trôi theo ảnh sàn và xác nhận vật qua nhiều ảnh |
| `AVOID_LEFT` / `AVOID_RIGHT` | Tạm ngưng PID, dịch ngang về phía đã chọn |
| `PASS` | Ước lượng vị trí xe từ chuyển động của mặt sàn. Vật biến mất khỏi ảnh chưa đủ để rẽ về |
| `RECOVER_LINE` | Trở về sau khi đuôi xe đã qua vị trí ước tính của vật. Cần vạch ổn định qua nhiều ảnh để giao lại PID |
| `STOP` | Trả ga về 0 và kết thúc lượt chạy thật. Kiểm tra nguyên nhân trước khi chạy lại |

`CALIBRATION_REQUIRED` báo thiếu số đo. `TOO_CLOSE` hoặc `NO_CLEARANCE` báo
thiếu chỗ để né. `STOP_OVERRUN` báo xe trôi xa hoặc lệch quá mức khi trả ga.
`CAMERA_LOST`, `CAMERA_SIZE_CHANGED` hoặc `STALE_FRAME` báo ảnh bị mất,
thay đổi kích thước hoặc quá hạn. `MOTION_LOST` và `NO_PROGRESS` báo mất điểm theo dõi hoặc
không đo được xe tiến. `TIMEOUT` và `LINE_LOST` giới hạn thời gian và quãng
đường tìm lại vạch. Các giới hạn chỉ dùng để dừng, không dùng thời gian
để kết luận xe đã vượt vật.
