# Hướng dẫn chuẩn bị Vòng chung kết – Smart City (27/12/2026)

Mọi lệnh chạy trong thư mục `jetracer_llm`. Trên xe luôn dùng `env -u PYTHONPATH python3 ...` (xem mục E2 trong `NHAT_KY_LOI_JETRACER.md`).
Những gì ghi "mô phỏng" là **chưa thử trên xe thật**.

## 0. Bức tranh chung

| Hạng mục | Điểm | Cần gì | Trạng thái code |
|---|---|---|---|
| SEE – bám làn, đúng thứ tự điểm dừng | 12 | Bám làn trên lưới ô bàn cờ, rẽ ở ngã tư | `lane.py` (chế độ left/right/straight) + `behavior.Junctions`: 5/5 ca ngã ba/ngã tư trong `tools/sim_city.py` ở 0.8 m/s |
| SEE – biển báo (7 loại) | 13 | Model nhận diện + hành vi | `signs.py` (chạy model) + `behavior.Behavior`; **chưa có model**: phải thu ảnh và train (mục 3) |
| SEE – đèn tín hiệu | 6 | Model + **không bao giờ vượt đỏ** | Có; đèn đỏ chỉ được nhả khi thấy xanh chắc chắn |
| SEE – dừng đúng vạch | 4 | Tìm vạch dừng | `lane.py` báo `stop_line`; ngưỡng `stop_row` phải đo trên xe |
| SENSE – vật cản cấp 1–3 | 25 | LiDAR | `avoid.py` + verifier; **xe chưa có driver LiDAR** |
| SENSE – vùng thiếu sáng | 5 | Dựa vào LiDAR khi camera kém | Chưa làm |
| SENSE – vật thấp dưới mặt quét LiDAR | 5 | Camera thấy vật trên mặt đường | Chưa làm |
| DECIDE – nút giao xung đột | 15 | Biển rẽ trái + làn trái bị chặn: dừng, chọn hướng khác | Chưa làm |
| DECIDE – đỗ xe vào ô | 15 | Điều khiển Ackermann vào ô, sai số ≤ 10 cm | Chưa làm |
| Technical Paper | 20% | 6–8 trang IEEE, nộp **23:59 ngày 20/12** | Số liệu thu dần ở mỗi buổi (mục 5) |
| Oral Defense | 10% | 6 phút trình bày + 6 phút hỏi đáp; mọi thành viên phải hiểu hệ thống | |

Luật quan trọng:
- Mỗi bài có 2 lượt; điểm = 0.6 × lượt cao + 0.4 × lượt thấp. **Ổn định quan trọng hơn một lượt đẹp.**
- **Vượt đèn đỏ: hủy cả lượt.**
- Bốc thăm kịch bản 5 phút trước lượt. Trong 5 phút đó chỉ được chỉnh tham số (`--set/--aset/--bset/--jset`, ga), **không sửa code, không đổi model**. Vì vậy code không được viết cứng theo một bố trí sa bàn.
- Phải nộp log chứng minh camera và LiDAR được dùng để ra quyết định. `tools/city_run.py` ghi `frames.csv`, `detections.jsonl`, `scans.jsonl`, `events.csv`. Định dạng chính xác chờ Technical Guideline; nếu bắt buộc rosbag thì chạy thêm `rosbag record /scan` ở terminal ROS.

## 1. Việc gấp, làm ngay tuần này

1. **Hỏi BTC về driver LiDAR** (`rplidar_ros` chưa có trên xe, mục D2 trong nhật ký). Không có LiDAR thì mất 25–30 điểm SENSE và cả bài DECIDE.
2. **Xin tài liệu chuyên môn Vòng chung kết (Technical Guideline)**: kích thước sa bàn, màu vạch dừng, ý nghĩa biển "cấm đi ngược chiều", ngưỡng tốc độ ở biển giới hạn, thời gian dừng ở biển STOP, kích thước vật cản, định dạng log, danh mục tham số được phép chỉnh.
3. **Chụp ảnh sa bàn Smart City thật** (nếu đã dựng): bề rộng đường, khoảng cách các ngã tư, màu viền và màu vạch dừng. Gửi lại để chỉnh `tools/sim_city.py` cho đúng.

## 2. Mỗi buổi lab (2 giờ) làm gì

Nguyên tắc chung: một người gõ lệnh, một người giữ xe; mỗi lần chạy một `--record` tên mới; ghi nhật ký; **sao lưu `rec/` trước khi trả xe**.

### Buổi 1 – Kiểm tra xe và thu ảnh đợt đầu
```bash
env -u PYTHONPATH python3 tools/check_car.py            # chép kết quả vào nhật ký
source ~/catkin_ws/devel/setup.bash && python tools/check_car.py --ros
python3 -m unittest discover -s tests                   # trên Nano, Python 3.6
env -u PYTHONPATH python3 tools/city_run.py --dry-run --yes --seconds 20 --record rec/city_dry1
env -u PYTHONPATH python3 tools/collect.py --out data/raw/b1_sang --hz 2 --seconds 600
```
- `check_car.py` cho biết xe có TensorRT, torch, onnxruntime không, và quyết định cách chạy model (mục 3.5).
- `city_run --dry-run`: xem `start_check.png` và `frames.csv` (cột `junction`, `junction_near`, `stop_line`) khi đẩy tay xe qua ngã tư.
- Thu ảnh: đẩy xe bằng tay qua mọi biển và đèn (mục 3.1).

### Buổi 2 – Hiệu chuẩn camera và thu ảnh đợt hai
```bash
env -u PYTHONPATH python3 tools/collect.py --out data/raw/calib --hz 1 --seconds 120    # bàn cờ 9x6, 25 mm
python3 tools/calib_fisheye.py --images 'data/raw/calib/*.jpg' --cols 9 --rows 6 --square 0.025 --out calib_out --balance 0 0.5 1
```
- Bàn cờ phải in phẳng, đo đúng cạnh ô. Chụp 30–40 tấm, cho bàn cờ đi khắp ảnh, **nhất là ở rìa**.
- Thu thêm ảnh biển báo ở điều kiện khác buổi 1 (giờ khác, đèn phòng khác, vùng thiếu sáng).

### Buổi 3 – Đưa model lên xe (sau khi train ở nhà, mục 3)
```bash
/usr/src/tensorrt/bin/trtexec --onnx=best.onnx --saveEngine=signs.engine --fp16      # 5-15 phút, làm MỘT lần trên xe
env -u PYTHONPATH python3 tools/city_run.py --dry-run --yes --signs signs.engine --seconds 60 --record rec/det1
```
- Đẩy tay xe về phía từng biển. Trong `detections.jsonl` ghi lại: biển được nhận ra từ khoảng cách bao nhiêu, cột `ms` (thời gian chạy model).
- **Đo hai ngưỡng dừng**: đặt mũi xe đúng tại vạch dừng, đọc cột `stop_line` trong `frames.csv` → `--bset stop_row=<số đó>`. Đọc chiều cao khung đèn hoặc biển STOP lúc đó (`b[3]-b[1]`, chia 360) → `--bset stop_h=<số đó>`.

### Buổi 4 – Ngã tư trên sa bàn thật
```bash
env -u PYTHONPATH python3 tools/city_run.py --yes --max-throttle 0.13 --seconds 40 --route left --record rec/j1 --jset v_full=<đo>
```
- Thử từng ca: ngã ba / ngã tư × trái / phải / thẳng. Quay phim.
- Rẽ rộng, chạm vạch ngoài: tăng `--set turn_ff=0.5`. Cắt góc, chạm vạch trong: giảm xuống `0.2`. Bắt đầu rẽ muộn: giảm `--jset enter_turn=0.2`.
- Đo `v_full`: bấm giờ xe đi 2 m ở `--max-throttle` đang dùng.

### Buổi 5 – LiDAR và vật cản (khi đã có driver)
Làm theo mục 3 và 5 của `HUONG_DAN_LAB.md` (`--lidar-check`, đo `brake_decel`), sau đó chạy `city_run.py --lidar`. Thử: vật cấp 1, nhiều vật, vùng thiếu sáng (che đèn), vật thấp.

### Buổi 6–8 – Chạy trọn kịch bản, thu số liệu cho báo cáo
- Dựng 4 kịch bản khác nhau (giống cách BTC bốc thăm). Chạy mỗi kịch bản 3 lần với **cùng một cấu hình**, ghi điểm tự chấm theo bảng của thể lệ.
- Chốt cấu hình sớm. Từ buổi cuối trước 19/12 không thêm tính năng mới.

## 3. Train model nhận diện biển báo và đèn

### 3.1 Thu ảnh
- Lớp (thứ tự cố định, theo `CLASSES` trong `src/jetracer_llm/signs.py`): `stop, speed_limit, turn_left, turn_right, go_straight, no_entry, pedestrian, light_red, light_yellow, light_green`.
- Số lượng tối thiểu: **≥150 khung mỗi lớp**, cộng **≥300 ảnh không có biển** (ảnh âm). Ảnh âm giúp giảm báo nhầm.
- Thay đổi khi thu: khoảng cách 0.3–1.5 m; xe ở trái, giữa, phải làn; biển ở rìa ảnh; đèn phòng bật/tắt; vùng thiếu sáng; biển bị che một phần; đèn ở cả 3 màu.
- Mỗi lần thu đặt một tên thư mục riêng (`b1_sang`, `b2_toi`…). Khi chia train/val, cả phiên thu sẽ nằm trọn ở một bên, tránh việc ảnh gần giống nhau làm điểm val cao giả.
- `collect.py` lưu ảnh 640×360 (không bóp méo), cùng kích thước `city_run.py` dùng khi chạy.

### 3.2 Gán nhãn
- Dùng Roboflow (dễ nhất, chạy trên web), CVAT hoặc labelImg. Xuất định dạng **YOLO** (mỗi ảnh một file `.txt`).
- Khung ôm sát **phần biển** (không lấy cột). Đèn: khung ôm **cả hộp đèn**, lớp theo màu đang sáng.
- Biển quá nhỏ hoặc quá mờ (người nhìn còn khó đoán) thì không gán.
- Chia việc gán nhãn cho cả đội; một người kiểm lại 10% ảnh ngẫu nhiên.

### 3.3 Train (laptop có GPU hoặc Colab/Kaggle, KHÔNG train trên Nano)
```bash
pip install ultralytics
python tools/train_signs.py split --labelled data/labelled --out data/yolo --val 0.2
python tools/train_signs.py train --data data/yolo/signs.yaml --epochs 120 --imgsz 320
python tools/train_signs.py export --weights runs/detect/train/weights/best.pt --imgsz 320
```
- `split` in số mẫu mỗi lớp, lớp nào quá ít thì báo `<-- too few`.
- Đã tắt lật ngang ảnh (`fliplr=0`): lật biển rẽ trái thì thành biển rẽ phải.
- Đọc kết quả: mAP50 trên val **≥ 0.9** mới đáng đưa lên xe. Xem `confusion_matrix.png` để biết lớp nào hay bị nhầm.

### 3.4 Thí nghiệm cho Technical Paper (nên làm)
- YOLOv8n ở `imgsz` 320 so với 416: độ chính xác so với thời gian chạy trên Nano.
- Có và không khử biến dạng mắt cá (`--undistort calib_out/remap_balance_0.5.npz`): tỷ lệ nhận diện biển **ở rìa ảnh**. Thể lệ khuyến khích đúng thí nghiệm này.
- Khoảng cách nhận diện được đối với từng lớp (đo ở buổi 3).

### 3.5 Chạy trên Nano
- Có `tensorrt` (thường có sẵn trong JetPack): build `signs.engine` bằng `trtexec` **trên chính xe đó**. Engine build ở máy khác hoặc phiên bản TensorRT khác sẽ không chạy.
- Không có `tensorrt` nhưng có `onnxruntime`: dùng thẳng `best.onnx`.
- Chỉ có OpenCV: `cv2.dnn` cần OpenCV ≥ 4.5.4 và chạy rất chậm trên CPU. Hỏi BTC về việc cài thêm.
- Model chạy ở luồng riêng: vòng điều khiển không chờ model. Mỗi kết quả mang thời điểm chụp ảnh của nó, kết quả cũ hơn 0.6 s bị bỏ qua.

## 4. Tham số chỉnh được trong 5 phút sau bốc thăm

| Nhóm | Tham số | Ý nghĩa |
|---|---|---|
| ga | `--max-throttle`, `--min-throttle` | tốc độ chung |
| `--route` | `left,straight,...` | hướng mặc định ở các ngã tư tiếp theo khi không đọc được biển |
| `--bset` | `stop_row`, `stop_h`, `stop_hold`, `limit_scale`, `limit_time`, `ped_scale`, `min_h`, `confirm` | vạch dừng, biển STOP, giới hạn tốc độ, độ chắc chắn |
| `--jset` | `enter_turn`, `enter`, `turn_deg`, `cross_d`, `v_full` | thời điểm rẽ ở ngã tư |
| `--set` | `turn_ff`, `kp`, `tol_l`, `junction_w` | bám làn, độ gắt khi rẽ |
| `--aset` | `slow`, `clear`, `look`, `confirm` | né vật bằng LiDAR |
| model | `--conf` | ngưỡng tin cậy |

Phải kiểm lại bảng này với danh mục chính thức của BTC.

## 5. Số liệu ghi ở mọi buổi (cho Technical Paper và Oral Defense)

Sau mỗi lần chạy, ghi một dòng vào bảng chung:

| ngày | xe | lệnh (nguyên văn) | kịch bản | kết quả (điểm tự chấm) | lỗi | thư mục `rec/` |
|---|---|---|---|---|---|---|

- Độ trễ: `summary.json` → `latency_ms` (p50, p95). Model: cột `ms` trong `detections.jsonl`.
- Bám làn: số lần chạm vạch trên mỗi vòng (quay phim, đếm).
- Mỗi lỗi cần một ảnh và khung giờ trong `frames.csv`. Mục Discussion của báo cáo cần chính những lỗi này.
- Đã có sẵn số liệu mô phỏng: Speed Track v7 với v8 (`NHAT_KY_LOI_JETRACER.md` mục F3–F4), ngã tư (`tools/sim_city.py`), lọc LiDAR quét trúng sàn (mục F2).

## 6. Chưa làm, theo thứ tự nên làm

1. Vật thấp dưới mặt quét LiDAR: camera thấy một "lỗ" không phải màu đường nằm trên mặt đường phía trước → bật bộ né vật (hiện bộ né chỉ bật khi LiDAR thấy vật).
2. Vùng thiếu sáng: khi camera mất đường (`lost`) mà LiDAR còn tốt → đi chậm bám theo hành lang LiDAR.
3. DECIDE, nút giao xung đột: biển rẽ trái + LiDAR thấy nhánh trái bị chặn → dừng, rồi chọn thẳng hoặc phải, ghi sự kiện vào log.
4. DECIDE, đỗ xe: cần kích thước ô đỗ chính thức; dùng LiDAR đo hai vật đỗ hai bên để căn giữa.
5. Biển "cấm đi ngược chiều": chờ BTC định nghĩa, hiện chỉ ghi log (`--bset no_entry=log`).

Mỗi mục làm xong phải có test và chạy thử ở một buổi lab trước khi gộp vào cấu hình thi.
