# Nhật ký lỗi JetRacer – Team LLM (27/11/2026)

Tổng hợp các lỗi đã gặp khi chạy mô phỏng trên laptop và khi làm việc với xe `jetracer-1`.
Mỗi mục ghi: dấu hiệu, nguyên nhân, cách xử lý, trạng thái.

**Ký hiệu trạng thái:** ✅ đã xử lý (có xác nhận từ log của bạn) · ⚠️ chưa xác nhận (nguyên nhân là suy luận) · ❌ còn mở.

## 0. Thông tin môi trường đã biết

| Mục | Giá trị |
|---|---|
| Xe | `jetracer-1`, Jetson Nano, Ubuntu 18.04.6, ROS Melodic, Python 3.6 |
| Mạng | Hotspot trên laptop, xe nhận IP `192.168.137.127` (laptop là `192.168.137.1`) |
| Vào xe | `ssh jetson@192.168.137.127`, Jupyter `http://192.168.137.127:8888/lab` |
| Code trên xe | `~/Public/jetracer_llm` (chưa nằm trong `~/catkin_ws/src`) |
| Workspace ROS | `~/catkin_ws/src` có `jetracer`, `jetracer_ros` |
| Phiên bản code | `jetracer_llm_v9.zip` (v3 → v5 → v7 → v8: lọc LiDAR quét trúng sàn, tốc độ theo cua, mục F2–F4 → v9: chuẩn bị chung kết, xem `HUONG_DAN_CHUNG_KET.md`) |
| LiDAR | RPLIDAR (chữ in trên nắp), file launch dùng `/dev/ttyACM1`, 115200 baud |
| Máy xe | Xe thi của ban tổ chức: **không cài tùy tiện** |

---

## A. Chạy mô phỏng trên laptop (Docker + ROS Noetic)

### A1. `permission denied ... /var/run/docker.sock` ✅
- **Nguyên nhân:** user chưa nằm trong nhóm `docker` (hoặc phiên terminal chưa nhận nhóm mới).
- **Xử lý:** `sudo usermod -aG docker $USER`, rồi đăng xuất/đăng nhập lại (WSL: `wsl --shutdown` ở PowerShell). Chạy tạm: `sg docker -c 'docker run ...'`.
- **Kèm:** `newgrp: command not found` (Ubuntu mới tách sang gói `util-linux-extra`). Dùng `sg docker -c '...'` thay thế. `getent group docker` đã thấy tên user trong nhóm.

### A2. `RLException: [sim.launch] is neither a launch file in package [jetracer_llm]...` ✅
- **Nguyên nhân:** thư mục mount rỗng (đường dẫn Windows/WSL sai nên Docker tạo thư mục rỗng), rồi mount thừa một cấp (`/ws/src/jetracer_llm/jetracer_llm`).
- **Xử lý:** trong WSL dùng `/mnt/c/Users/<user>/Downloads/jetracer_llm_v3`. Kiểm tra `ls /ws/src/jetracer_llm` thấy `package.xml`. ROS quét đệ quy nên vẫn tìm được gói khi có thêm một cấp. Sau đó `catkin_make`, `source devel/setup.bash`.
- **Kết quả:** `roslaunch jetracer_llm sim.launch obstacle:=low fault:=none` chạy, xe dừng cách vật 0.22 m ở t=6.1 s.

### A3. `python3 -m unittest discover -s tests` báo "Start directory is not importable" ✅
- **Nguyên nhân:** thư mục `tests/` thiếu `__init__.py`.
- **Xử lý:** thêm `tests/__init__.py` rỗng, hoặc chạy từng module (`test_core`, `test_lane`, ...).
- **Kết quả test của v7:** 90 test OK trên Python 3.13 (laptop). Chưa chạy trên Python 3.6 của Nano.

### A4. Colab/Kaggle ✅ (hạn chế đã biết)
- Không chạy được `roslaunch` (Ubuntu 22.04 không có ROS 1, không có Docker). Chỉ chạy được phần không cần ROS (`tools/sim_scenarios.py`, test).

---

## B. Kết nối xe

### B1. OLED không hiện IP / không có cáp LAN, HDMI ✅
- **Cách đã dùng:** bật hotspot trên laptop với đúng tên và mật khẩu mà xe đã lưu, xe tự nối và nhận IP `192.168.137.x`.
- **Phương án dự phòng (chưa dùng):** micro-USB device mode, địa chỉ mặc định `192.168.55.1` (chưa kiểm tra với image của lab).

### B2. Trình duyệt `ERR_CONNECTION_REFUSED` tại `192.168.137.127` ✅
- **Nguyên nhân:** thiếu cổng `:8888` (Chrome gọi cổng 80). Ngoài ra Jupyter chưa chạy.
- **Xử lý:** SSH vào xe, chạy `jupyter lab --ip=0.0.0.0 --no-browser`, mở `http://192.168.137.127:8888/lab`.
- **Lưu ý:** chạy ở foreground thì đóng SSH là Jupyter tắt. Muốn chạy nền: `nohup jupyter lab --ip=0.0.0.0 --no-browser > ~/jupyter.log 2>&1 &`.

### B3. Đưa code lên xe ✅
- Upload zip bằng nút mũi tên lên trong Jupyter (đưa File Browser về thư mục home trước), rồi `unzip` trong Terminal. Code hiện nằm ở `~/Public/jetracer_llm`.
- **Còn làm:** muốn `catkin_make` được thì gói phải nằm trong `~/catkin_ws/src/`.

---

## C. Điều khiển xe

### C1. Cảnh báo `Carrier board is not from a Jetson Developer Kit...` ✅ (vô hại)
- Board Waveshare không phải kit chính hãng nên Jetson.GPIO chỉ cảnh báo. Xe vẫn được khởi tạo (`NvidiaRacecar()` không lỗi).
- **Chưa xác nhận:** bánh lái và động cơ có quay thật khi gán `steering` / `throttle` hay không.

### C2. `IndentationError: unexpected indent` khi dán lệnh `python3 -i -c` ✅
- **Nguyên nhân:** dán thụt lề vào lệnh một dòng. Dán lại không thụt lề thì chạy được.

### C3. `c.throttle_gain = 1.0` ⚠️
- Là mức tối đa. Khi thử xe nên đặt `0.3–0.5` rồi tăng dần; kê xe lên, tay gần công tắc nguồn.

---

## D. LiDAR và ROS trên xe

### D1. `Unable to register with master node [http://localhost:11311]: master may not be running yet` ✅
- **Nguyên nhân:** chạy `scan_bridge_node.py` (Terminal 2) khi chưa có ROS master (Terminal 1 chưa chạy).
- **Xử lý:** chạy Terminal 1 trước (`roslaunch jetracer lidar.launch`), rồi mới tới Terminal 2.
- **Chú ý:** node cầu nối chạy im lặng là bình thường. Kiểm tra bằng `rostopic hz /scan` (chưa làm được vì chưa có `/scan`).

### D2. `ERROR: cannot launch node of type [rplidar_ros/rplidarNode]: rplidar_ros` ❌ (đang mở)
- **Dấu hiệu:**
  - `rospack find rplidar_ros` → `package 'rplidar_ros' not found`
  - `ls /opt/ros/melodic/share | grep -i rplidar` → trống
  - `find / -iname "*rplidar*"` → không có file nào
  - `rospack list | grep -i -E "lidar|laser|scan|slam"` → trống (cũng không có `gmapping`, `slam_karto`)
- **Nguyên nhân:** driver `rplidar_ros` chưa được cài trên xe. `lidar.launch` đúng với LiDAR (RPLIDAR A1/A2, 115200). Vì không có `gmapping`, nhiều khả năng `slam.launch` (hướng dẫn LiDAR của lab) cũng không chạy được. **Chưa mở `slam.launch` để xác nhận.**
- **Ràng buộc:** đây là xe thi của ban tổ chức, không tự cài `apt` hay sửa `~/catkin_ws` khi chưa được phép.
- **Việc cần làm:** hỏi ban tổ chức (xem mẫu tin nhắn dưới đây).
- **Việc chưa kiểm tra:** `ls /dev/ttyUSB* /dev/ttyACM*` và `lsusb` để xem LiDAR có được máy nhận không, và cổng thật có phải `/dev/ttyACM1` không.
- **Phương án sau khi được phép (chưa thử):**
  - `sudo apt install ros-melodic-rplidar-ros` (cần internet trên xe).
  - Hoặc tải mã nguồn `Slamtec/rplidar_ros` trên laptop, upload, `catkin_make` trong workspace riêng. Chưa kiểm tra nhánh nào build được với Melodic.

**Mẫu tin nhắn gửi ban tổ chức:**
> Xe `jetracer-1`: chạy `roslaunch jetracer lidar.launch` báo `cannot launch node of type [rplidar_ros/rplidarNode]: rplidar_ros`. `rospack list` không có gói `rplidar_ros` hay `gmapping`/`slam_*`. Cho em hỏi xe này cần bật LiDAR bằng cách nào, hoặc bên em có thể cài sẵn driver `rplidar_ros` giúp không ạ? Nếu được cho phép, em xin tự cài gói đó trong thư mục riêng (không đụng `~/catkin_ws` và hệ thống).

### D3. Tên launch file ⚠️
- Đoạn hướng dẫn ghi "tên launch phải kiểm trên xe". Đã thấy `lidar.launch` và `slam.launch` đều tồn tại trong `~/catkin_ws/src/jetracer_ros/launch`.

---

## E. Chạy `tools/speed_track.py`

### E1. `FileExistsError: [Errno 17] File exists: 'rec/dry/images'` ✅
- **Nguyên nhân:** thư mục `--record` đã tồn tại, công cụ cố tình không ghi đè.
- **Xử lý:** dùng tên mới (`rec/dry2`, `rec/lane2`) hoặc đổi tên thư mục cũ (`mv rec/dry rec/dry_old`).

### E2. `ModuleNotFoundError: No module named 'jetracer.nvidia_racecar'` ✅ (nguyên nhân đã xác nhận)
- **Xác nhận:** `jetracer.__file__` là `/home/jetson/catkin_ws/devel/lib/python3/dist-packages/jetracer/__init__.py` (gói ROS), và `PYTHONPATH` bắt đầu bằng `~/catkin_ws/devel/lib/python3/dist-packages`.
- **Nguyên nhân:** sau khi `source ~/catkin_ws/devel/setup.bash`, gói ROS `jetracer` che mất thư viện `jetracer` của Nvidia/Waveshare (có `nvidia_racecar`). `--dry-run` không tạo đối tượng xe nên không gặp lỗi.
- **Xử lý:**
  ```
  env -u PYTHONPATH python3 tools/speed_track.py ...
  ```
  hoặc chạy trong Terminal Jupyter mới, **không** `source ~/catkin_ws/devel/setup.bash`.
- **Kiểm tra:** `env -u PYTHONPATH python3 -c "import jetracer.nvidia_racecar as n; print(n.__file__)"`. Nếu vẫn lỗi, thử `env PYTHONPATH=/home/jetson/.local/lib/python3.6/site-packages python3 ...`.
- **Quy tắc:** terminal cho ROS (`source` catkin_ws) và terminal cho `speed_track.py` (không `source`) tách riêng.

### E3. Camera bị chiếm ⚠️
- Notebook (jetcam), `gscam` (trong `slam.launch`) và `speed_track.py` không dùng chung được camera. Tắt kernel notebook trước. Gặp `camera delivers no frames` thì xem `XU_LY_LOI.md` (có `sudo systemctl restart nvargus-daemon`).

---

## F. Xe chạy lệch hẳn một bên, chạm vạch trắng ❌ (đang mở)

**Dấu hiệu đã thấy:** dry-run in `road colour (Lab): [83 133 122]`, `visible road 100%, lost=False, steer=-1.00`. Khi chạy thật xe lệch về một bên và chạm vạch trắng.
**Chưa có:** ảnh `start_check.png`, ảnh trong `rec/lane1/images`, `frames.csv`, hướng lệch (trái/phải) và lệch ngay từ đầu hay dần dần.

**Các nguyên nhân có thể (chưa xác nhận cái nào):**
1. Servo lái không về giữa ở `steering=0` → `--steer-offset ±0.05`.
2. Dấu lái ngược → `--steer-sign -1`.
3. Camera không nhìn thẳng dọc trục xe (độ lệch cố định).
4. Màu đường học sai (đặt xe lên vệt lóa hoặc vạch) hoặc vạch trắng bị coi là đường.

**Cách phân biệt (không cần chạy xe):**
```
python3 - <<'E'
import csv
r=list(csv.DictReader(open('rec/lane1/frames.csv')))
s=[float(x['steer']) for x in r]
print(len(s),'frames  steer min %.2f max %.2f mean %.2f'%(min(s),max(s),sum(s)/len(s)))
print(sum(int(x['lost']) for x in r),'lost frames')
E
python3 tools/speed_track.py --replay rec/lane1/images --out dbg
```
- `mean` gần ±1 suốt lần chạy → nhận diện/camera sai (nguyên nhân 3, 4).
- Steer dao động quanh 0 mà xe vẫn trôi → servo hoặc dấu lái (nguyên nhân 1, 2).
- Steer có dấu ngược hướng xe thực sự đi → dấu lái.

**v7 sửa gì và chưa sửa gì:**
- Có: học màu đường từ ô tối nhất, `tol_l` 45→70, lấp vệt lóa giữa hai đoạn đường (`glare_gap`), cảnh báo `WARNING: the learnt road is bright`.
- Không: chiều lái, servo, độ lệch trục camera.
- Rủi ro của v7: vùng xanh rộng hơn có thể tràn qua viền (xử lý: `--set tol_l=55`, hoặc `--set glare_gap=0`). Chưa kiểm tra trên ảnh xe thật.

**Quy tắc khi chạy lại:** kê xe lên hoặc đặt trên đường, `--max-throttle 0.12`, tay gần công tắc nguồn, mỗi lần chỉ đổi một thứ, mỗi lần dùng `--record` tên mới.

**Bổ sung 27/11 (sau v7):** `speed_track.py` in `WARNING: steer ... in the start picture` khi lái lúc khởi động vượt ±0.5 (như `-1.00` ở trên). Chạy với `--yes` (không phải `--dry-run`) thì từ chối chạy.

### F2. Xe "tưởng vật cản", né ra ngoài viền trên sàn nhăn ⚠️ (đã sửa phần LiDAR, phần camera cần ảnh thật)
- **Bối cảnh:** lúc đó xe chạy **không có LiDAR** (mục D2: chưa có driver). Nên lỗi lần đó là do **camera**, không phải bộ né vật.
- **Camera (nghi ngờ, chưa xác nhận):** mặt bạt bóng, nhăn, có vệt lóa sát viền trắng. Vệt lóa sát viền bị coi là viền, đường trông hẹp lại ở phía đó, xe bị đẩy sang phía kia. Màu đường học được L=83 (xám) cũng cho thấy lóa nhiều. Đã thử một bản sửa (phân biệt mép thật/mép lóa) trong mô phỏng: **không tốt hơn nên đã bỏ**. Cần ảnh thật: `rec/.../images` của lần chạy đó, rồi `--replay`.
- **LiDAR (đã sửa, chỉ kiểm bằng mô phỏng):** khi xe chồng chềnh trên nếp nhăn, LiDAR có thể quét trúng sàn một lần. Trước đây chỉ 2 điểm trong một scan là xe bắt đầu né. Giờ vật ở xa hơn 0.25 m trước mũi xe phải xuất hiện ở **2 scan liên tiếp, cùng chỗ** thì mới né (`confirm`, `confirm_d`, `instant`). Verifier vẫn phanh ngay với mọi điểm trong hành lang. Mô phỏng sàn nhăn + quét trúng sàn: số khung né nhầm giảm từ ~280 xuống ~40 mỗi vòng, vật thật vẫn né được (test ClosedLoop).

### F3. Tốc độ theo gợi ý của thầy ✅ (mô phỏng)
- **Khởi động chậm, tăng ga từ từ:** ga chỉ được tăng tối đa `accel` = 0.25 phần/giây (từ 0 lên tối đa mất ~4 s), giảm thì giảm ngay. Sau cua, sau khi né vật hoặc verifier dừng xe cũng tăng lại từ từ.
- **Giảm tốc trước cua:** đo độ lệch giữa phần đường xa và phần đường gần (`bend`). Cua phía trước thì giảm tốc trước khi phải đánh lái, và không vọt ga ở đoạn giữa hai cua chữ S (trước đây ga vọt 0.5 → 0.98 trong ~0.2 s).
- **Mô phỏng (sa bàn mẫu):** ở cùng tốc độ thì chậm hơn ~15% mỗi vòng. Đổi lại chịu được ga cao hơn nhiều: ở vmax 2.0 m/s, logic cũ ra khỏi đường 8.5–17.5% thời gian, logic mới 0%. Nghĩa là có thể tăng `--max-throttle` dần mà vẫn an toàn.
- **Tắt / chỉnh:** `--set accel=0` (tắt tăng ga từ từ), `--set v_bend=0` (tắt giảm tốc trước cua), `--set accel=0.4` (tăng ga nhanh hơn).
- **Còn mở:** mô phỏng đường hẹp 0.35 m văng ở một khúc cua gắt, cả code cũ lẫn mới (không phải lỗi mới).

### F4. Chạy thật 27/11: quá chậm, thấy cua muộn, chạm vạch ⚠️ (đã chỉnh, chỉ kiểm bằng mô phỏng)
- **Dấu hiệu:** chậm so với các đội khác. Xe tới sát vạch mới thấy cua: cua trái chạm vạch phải và ngược lại. Có lúc xe vẫn chạm vạch phía trong.
- **Nguyên nhân (mô phỏng):** `roi_top=0.42` chỉ nhìn được khoảng 0.6 m trước xe. Với độ trễ 0.2–0.3 s, xe vào cua còn nhanh, lúc thấy cua thì góc lái lên kịch (−1) mà vẫn không đủ, nên chạm vạch ngoài. Mô phỏng mặt bạt trơn (bánh trượt khi cua nhanh) cho thấy độ bám **không** phải nguyên nhân chính ở các tốc độ này. Chạm vạch trong là do bẻ lái gấp khi thấy muộn.
- **Đã đổi mặc định (`lane.py`), chỉ phần tốc độ:** `bend_full` 0.35→0.2 (phanh sớm và mạnh hơn trước cua), `v_curve` 0.8→1.0, `v_min` 0.35→0.25 (chậm hơn trong cua), `accel` 0.25→0.4 (lên ga nhanh hơn trên đoạn thẳng). **Cách lái giữ nguyên v7.**
- **Đã thử mà không đặt làm mặc định:** `k_ff` (lái sớm theo cua phía trước), `roi_top=0.36` (nhìn xa hơn), `kd=0.3`. Chúng giúp ở một mức trễ nhưng hại ở mức khác (camera cao 0.18 m: chạm vạch trong tới 26%). Vẫn dùng được bằng `--set`, xem `XU_LY_LOI.md`.
- **Mô phỏng** (sa bàn mẫu, viền trắng, servo 0.1 s, bánh trượt ở 2.5 m/s²; ô ghi khe hở nhỏ nhất, hoặc % thời gian chạm vạch):

| | trễ 0.1 | trễ 0.2 | trễ 0.3 | camera cao 0.18 | camera chúc 10° |
|---|---|---|---|---|---|
| v7, vmax 1.2 | +39 mm | chạm 17.3% | văng | chạm 5.3% | chạm 5.2% |
| Mới, vmax 1.2 | +22 mm | +47 mm | chạm 1.9% | +4 mm | +20 mm |
| Mới, vmax 1.6 | +39 mm | chạm 2.5% | văng | +12 mm | +8 mm |

  Nghĩa là ở cùng mức ga, xe mới an toàn hơn hẳn khi độ trễ lớn. Ga tối đa an toàn phụ thuộc độ trễ thật của xe: phải dò trên xe.
- **Điều kiện chưa an toàn trong mô phỏng:** trễ 0.3 s. Nếu `frames.csv` cho thấy cột `total` khoảng 0.2–0.3 s thì giảm ga.

---

## G. Việc còn mở (ưu tiên)

1. Gửi tin nhắn cho ban tổ chức về `rplidar_ros` (mục D2).
2. Chẩn đoán lệch một bên: chạy đoạn mã `frames.csv`, xem `--replay`, thử `--steer-offset` / `--steer-sign` (mục F).
3. Đo bằng thước: bề rộng đường, bề rộng xe, trục sau → mũi xe, cao camera, cao mặt quét LiDAR; rồi `--cam-fit`.
4. `ls /dev/ttyUSB* /dev/ttyACM*` và `lsusb` để xác nhận LiDAR và cổng.
5. Xem thể lệ: vòng loại 29/11 có dùng LiDAR hay chỉ camera không.
6. Chạy lại test v7 trên Nano (Python 3.6): `python3 -m unittest discover -s tests` (nhớ có `tests/__init__.py`).
7. Sao lưu log trước khi trả xe: `tar czf rec_xe1_$(date +%d%m).tgz rec runs`.

## H. Lệnh dùng hằng ngày

```bash
# SSH vào xe
ssh jetson@192.168.137.127

# Jupyter (mở trên laptop): http://192.168.137.127:8888/lab

# Chạy speed_track không bị gói ROS che
cd ~/Public/jetracer_llm
env -u PYTHONPATH python3 tools/speed_track.py --dry-run --yes --seconds 3 --record rec/dry_<tên_mới>

# Xem lại ảnh đã ghi (không cần xe)
python3 tools/speed_track.py --replay rec/<run>/images --out dbg
```
