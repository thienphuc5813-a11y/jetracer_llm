# Hướng dẫn một ca lab 2 giờ (Speed Track)

Mọi lệnh chạy trong thư mục `jetracer_llm`. Các số (0.45, 0.12, ...) là ví dụ, thay bằng số đo được.

## Nguyên tắc
- Một người gõ lệnh, một người đứng cạnh xe, tay gần công tắc nguồn. Mất Wi-Fi thì Ctrl+C không tới được xe.
- Luôn đặt `--seconds`. Mỗi lần chạy dùng tên `--record` mới. Mỗi lần chỉ đổi một thứ.
- Không chạy cùng `slam.launch`, gscam hay notebook (tranh camera và động cơ).
- `--lidar` tự bật verifier (lớp chặn cuối, phía LiDAR). Không tắt khi chạy thật. Cột `avoid` trong `frames.csv` ghi `verifier slower` / `verifier STOP` mỗi lần nó can thiệp.

## 1. Nhận xe, chép code (0-15 phút)
Chụp ảnh xe, ghi số xe và mức pin. Tắt kernel notebook.

    unzip jetracer_llm_v9.zip && cd jetracer_llm_v9/jetracer_llm
    python3 -c "import cv2, numpy, jetcam, jetracer; print(cv2.__version__)"
    python3 -m unittest discover -s tests      # phải OK; chậm hơn laptop nhiều, có thể vài phút

## 2. Lái và ga, KÊ BÁNH KHỎI MẶT ĐẤT (15-30 phút)

    python3 -i -c "
    from jetracer.nvidia_racecar import NvidiaRacecar as N
    c=N(); c.throttle=0; c.throttle_gain=1.0
    c.steering_motor.set_pulse_width_range(500,2500); c.steering_gain=-1.0"

(dán 3 dòng trong dấu nháy không thụt đầu dòng)

| Gõ | Cần thấy | Nếu sai |
|---|---|---|
| `c.steering=0.5` | bánh rẽ phải | dùng `--steer-sign -1` |
| `c.steering=0` | bánh thẳng | `--steer-offset`, thử 0.05 hoặc -0.05 |
| `c.throttle=0.05`, 0.07, 0.09... | ghi số lúc bánh bắt đầu quay | quay ngược: dừng, hỏi lab |

Xong: `c.throttle=0`, `exit()`. `--min-throttle` = số vừa ghi + khoảng 0.02.

## 3. Camera và LiDAR, động cơ không chạy (30-45 phút)

    python3 tools/speed_track.py --dry-run --yes --seconds 20 --record rec/dry

Mở `rec/dry/start_check.png`: vùng xanh phải phủ đúng mặt đường, không tràn qua viền trắng. Thiếu: `--set tol_l=85`. Tràn: `--set tol_l=55`. Viền màu khác cam: `--set 'line_hue=[0,30]'`. Thấy `WARNING: the learnt road is bright`: xe đứng trên vệt lóa, dời xe. Xem thêm `XU_LY_LOI.md`.

Đo bằng thước: bề rộng đường, bề rộng xe, trục sau đến mũi xe, cao camera, **cao mặt quét LiDAR**, khoảng cách hai chân khung cổng và chiều cao thanh ngang thấp nhất (nếu sa bàn có cổng). Đặt xe giữa đoạn thẳng:

    python3 tools/speed_track.py --cam-fit --aset road_w=0.45 --aset cam_h=0.12

Chép lại `cam_pitch_deg` và `cam_hfov_deg`; chỉ dùng nếu rms < 1.5.

Terminal 1 (tên launch phải kiểm trên xe):

    source ~/catkin_ws/devel/setup.bash
    ls $(rospack find jetracer)/launch
    roslaunch jetracer lidar.launch

Terminal 2 (không cần catkin_make):

    source ~/catkin_ws/devel/setup.bash
    python scripts/scan_bridge_node.py

Terminal 3: đặt hộp trước / trái / phải xe, cột tương ứng phải giảm. Sai: `--aset lidar_yaw_deg=180` hoặc `--aset lidar_flip=true`.

    python3 tools/speed_track.py --lidar-check

## 4. Bám làn, CHƯA có vật (45-80 phút)

    python3 tools/speed_track.py --min-throttle 0.10 --max-throttle 0.15 --seconds 10 --record rec/lane1

10 giây, rồi 30, rồi đủ 2 vòng. Ổn thì tăng ga 0.01-0.02; văng một lần thì lùi lại mức trước.

| Hiện tượng | Thử |
|---|---|
| Lắc qua lại | `--set kp=2.0` hoặc giảm ga |
| Vào cua không đủ lái | `--set kp=3.2` hoặc giảm ga |
| Lệch đều một bên | `--steer-offset` |
| Đứng giữa cua | tăng `--min-throttle` 0.01 |
| Dừng vì mất đường | xem ảnh, chỉnh `tol_l` |

Chốt ga xong: bấm giờ đi 2 m đoạn thẳng, `v_full = 2 / số giây`. Đổi ga phải đo lại.

Đo phanh: đang chạy đều thì cho dừng, đo quãng đường từ lúc dừng ga đến lúc xe đứng yên: `brake_decel = v*v / (2 * quãng đường)`, lấy số NHỎ NHẤT trong 3 lần rồi nhân 0.8. Xe chỉ trôi, không phanh thì số này nhỏ; đừng để mặc định 1.5.

## 5. Né vật (80-105 phút)

    python3 tools/speed_track.py --lidar --min-throttle 0.10 --max-throttle 0.15 --seconds 15 --aset road_w=0.45 --aset car_w=0.20 --aset front=0.25 --aset cam_h=0.12 --aset cam_pitch_deg=20 --aset cam_hfov_deg=160 --aset v_full=0.5 --aset brake_decel=1.0 --record rec/obs1

Nhớ thêm `--steer-sign`, `--steer-offset`, `lidar_yaw_deg`, `lidar_flip`, `--set ...` đã tìm ra ở trên.
Thứ tự: không vật (không được né bậy), hộp sát mép, hộp lệch giữa, 2 hộp, hộp ở cua, hộp thấp. Dùng hộp giấy rỗng.

Giới hạn: vật thấp hơn mặt quét LiDAR thì không né; khe dưới khoảng 0.30 m thì dừng và đứng luôn; LiDAR mất khi đang né thì dừng đến khi có lại.

## 6. Chốt và trả xe (105-120 phút)
Từ phút 105 không thử thứ mới. Chạy 2 vòng liên tiếp bằng cấu hình tốt nhất, quay phim. Sao lưu TRƯỚC khi trả xe:

    tar czf rec_xe1_$(date +%d%m).tgz rec runs

Nếu không có thư mục `runs` thì bỏ chữ đó. Tải về laptop, mở thử, chép thêm lên Drive.

## Sự cố
- Camera không mở: tắt hết notebook, `sudo systemctl restart nvargus-daemon`.
- Xe chạy bậy: tắt công tắc nguồn.
- LiDAR không có dữ liệu: công tắc LiDAR, terminal 1 và 2.
- `Address already in use`: còn một `speed_track.py` khác đang chạy.

## Bảng ghi (mỗi xe một bảng)
| Mục | Giá trị |
|---|---|
| Số xe / ngày | |
| steer-sign / steer-offset | |
| min-throttle / max-throttle / v_full / brake_decel | |
| road_w / car_w / front | |
| cam_h / cam_pitch_deg / cam_hfov_deg | |
| lidar_yaw_deg / lidar_flip / cao mặt quét LiDAR | |
| `--set` đã dùng | |
| Lệnh tốt nhất (nguyên văn) | |
| Kết quả: số vòng, thời gian, lỗi | |

## Ở nhà

    py -3.14 tools/speed_track.py --replay rec/lane1/images --out dbg

Xem `summary.json` (latency_ms, lost, over_300ms, watchdog_trips) và `frames.csv`. Độ trễ này chưa gồm phơi sáng và đệm camera. Ghi nhật ký: lần nào được, lần nào hỏng, đã đổi gì.
