# Các lỗi có thể gặp và cách xử lý (Speed Track)

Chạy mọi lệnh trong thư mục `jetracer_llm`. Lệnh đầy đủ của từng bước có trong `HUONG_DAN_LAB.md`.
Các cách xử lý dưới đây suy ra từ code và mô phỏng, **chưa thử trên xe thật**. Gặp cách nào hiệu quả hay không, ghi vào nhật ký.

**Quy tắc chung:** mỗi lần chỉ đổi một thứ. Mỗi lần chạy dùng một `--record` tên mới. Không biết lỗi do đâu thì quay về cấu hình chạy tốt gần nhất.

## 0. Sa bàn đổi vào ngày thi
Không cần train lại. Mỗi lần khởi động, code tự học màu mặt đường từ 10 ảnh đầu, lấy ở vùng giữa, sát đáy ảnh. Mép đường lấy từ ảnh camera, không phải bản đồ cố định.

Khi được đặt xe:
1. Đặt xe **giữa một đoạn thẳng**, thẳng hàng với đường. Phía trước mũi xe phải là mặt đường, không có vạch hay vật.
2. Chạy `python3 tools/speed_track.py --dry-run --yes --seconds 3 --record rec/thi_check`, xem dòng `visible road ...%` và `lost=`.
   - `lost=False` và tỷ lệ đường cao như lúc tập: chạy bằng lệnh đã chốt.
   - Không được: xem mục 2.
3. Đường hẹp hoặc rộng hơn lúc tập: không cần đổi `road_w` (chỉ `--cam-fit` dùng nó). Nhưng khe giữa vật và mép có thể khác, xe có thể dừng trước vật nhiều hơn.
4. Màu viền khác màu cam: đổi `line_hue` (mục 2).
5. Không được chạy thử trên sa bàn mới: giảm `--max-throttle` khoảng 0.02 so với lệnh đã chốt. Đổi ga thì `v_full` cũ không còn đúng, xem mục 5.

## 1. Trước khi chạy (cài đặt, kết nối)
| Dấu hiệu | Nguyên nhân có thể | Cách xử lý |
|---|---|---|
| `ImportError` cv2/jetcam/jetracer | Sai Python, chạy `python` thay vì `python3` | Dùng `python3`, riêng `scan_bridge_node.py` dùng `python` |
| Test chạy rất lâu | Nano chậm | Bình thường, chờ. Chỉ lo khi có `FAIL`/`ERROR`: chụp màn hình gửi lại |
| `camera delivers no frames` | Notebook hoặc chương trình khác giữ camera | Tắt kernel notebook, `sudo systemctl restart nvargus-daemon`, chạy lại |
| `Address already in use` | Còn một `speed_track.py` khác đang chạy | `pkill -f speed_track.py` |
| `no scan yet` hoặc `no fresh scan arrives` | LiDAR chưa bật, chưa chạy driver hoặc cầu nối | Công tắc LiDAR, terminal 1 (`roslaunch ...lidar...`), terminal 2 (`scan_bridge_node.py`) |
| Topic không phải `/scan` | Launch file đặt tên khác | `rostopic list`, rồi `python scripts/scan_bridge_node.py /scan:=/ten_topic` |
| Mất Wi-Fi giữa chừng | Mạng lab | Người đứng cạnh xe tắt nguồn. Chạy bằng `--seconds`, không chạy vô hạn |
| Hết pin, xe yếu dần | Pin | Ghi mức pin mỗi lần chạy. Ga chốt lúc pin đầy có thể yếu khi pin cạn |

## 2. Lúc khởi động (camera, màu đường)
| Dấu hiệu | Nguyên nhân có thể | Cách xử lý |
|---|---|---|
| `no lane in the start picture` | Xe đặt lệch, vùng lấy mẫu rơi vào vạch, sàn hoặc bóng | Đặt lại giữa đoạn thẳng, chạy lại |
| `start_check.png` thiếu vùng xanh | Ánh sáng không đều, `tol_l` quá chặt | `--set tol_l=60`, cần thì `tol_l=75` |
| Vùng xanh tràn ra sàn | `tol_l` quá rộng, sàn và đường gần màu | `--set tol_l=35` |
| Viền không được nhận | Viền khác màu cam hoặc quá tối | `--set 'line_hue=[0,30]'`, viền tối thì `--set line_min_v=50` |
| Vệt sáng đèn trên đường bị coi là "không phải đường" | Phản chiếu | Tăng `tol_l`, đổi góc xuất phát. Cuối cùng mới thử `--set adapt=0.02` (chưa thử) |
| Ảnh nhòe, tối | Ống kính bẩn, nắp còn | Lau ống kính, kiểm tra nắp |
| `cam-fit FAILED` | Không thấy cả hai mép | Đặt giữa đoạn thẳng, xe song song với đường |
| `rms` > 1.5 | Đo sai `road_w`/`cam_h`, xe không song song | Đo lại. Vẫn cao thì giữ mặc định `cam_pitch_deg`, `cam_hfov_deg` |

## 3. Đang chạy: bám làn
| Dấu hiệu | Nguyên nhân có thể | Cách xử lý |
|---|---|---|
| Rẽ ngược hướng ngay lập tức | Chiều lái ngược | Tắt ngay. `--steer-sign -1` |
| Lệch đều về một bên | Bánh không thẳng ở `steering=0` | `--steer-offset 0.05` hoặc `-0.05` |
| Lắc qua lại, càng lúc càng mạnh | `kp` cao hoặc nhanh quá | `--set kp=2.0`, giảm ga 0.01-0.02 |
| Cua không kịp, văng ra ngoài | Nhanh quá, lái không đủ | Giảm ga trước, sau đó `--set kp=3.2` |
| Văng đúng một khúc cua | Khúc đó bị chói hoặc tối | Xem ảnh trong `rec/.../images` ở khúc đó, chỉnh `tol_l` |
| Đứng lại giữa cua | Ga ở cua thấp hơn mức xe nhúc nhích | Tăng `--min-throttle` 0.01 |
| Dừng hẳn, `frames.csv` có `lost=1` | Mất đường quá `lost_hold` (0.4 s) | Xem ảnh lúc mất, chỉnh màu. Không tăng `lost_hold` để "chạy tiếp" |
| Cột `total` > 300 ms, `over_300ms` > 0 | Nano bận, ghi ảnh nặng | Tắt chương trình khác, `--record-hz 4` |
| `watchdog_trips` > 0 | Vòng lặp bị treo | Kiểm tra CPU (`tegrastats`), giảm tải |
| Xe chạy bậy, không dừng khi Ctrl+C | Mất kết nối | **Tắt nguồn**, không đuổi theo bắt xe |

## 4. Đang chạy: né vật (`--lidar`)
| Dấu hiệu | Nguyên nhân có thể | Cách xử lý |
|---|---|---|
| Né hướng ngược, hoặc né khi không có vật | LiDAR lắp xoay hoặc lật | Chạy lại `--lidar-check`: `--aset lidar_yaw_deg=180` hoặc `--aset lidar_flip=true` |
| Đường trống vẫn chậm, `verifier slower` | Thấy thân xe hoặc vạch nổi | Xem `--lidar-check` khi không có vật, đo lại `front`, `car_w`, `lidar_x` |
| Dừng trước vật, đứng luôn | Khe hẹp hơn khoảng 0.30 m, hoặc thực sự không qua được | Đúng thiết kế. Khe đủ rộng mà vẫn dừng: đo lại `car_w`, thử `--aset edge_over=0.06` |
| `verifier STOP` liên tục dù vật còn xa | `brake_decel` khai thấp, `v_full` khai cao | Đo lại cả hai (mục 5) |
| Đâm vật thấp | Vật thấp hơn mặt quét LiDAR | Code hiện **không xử lý** được. Đo cao mặt quét, báo BTC hoặc chạy chậm |
| Đâm vật dù LiDAR thấy | Phanh yếu hơn khai báo, ga quá cao | Đo lại `brake_decel` (lấy số nhỏ nhất × 0.8), giảm ga |
| Né xong không quay lại làn | Camera mất đường sau khi né | Xem ảnh ngay sau vật, chỉnh màu. Chạy chậm hơn ở đoạn đó |
| Dừng giữa chừng, LiDAR mất (`age` lớn) | Dây, nguồn LiDAR, cầu nối chết | Kiểm tra terminal 1 và 2. Xe tự chạy lại khi có scan mới |
| Quẹt vật bằng hông xe | `car_w` khai nhỏ | Đo lại `car_w`, cộng 1-2 cm |

## 5. Tốc độ, phanh và số đo
| Dấu hiệu | Nguyên nhân có thể | Cách xử lý |
|---|---|---|
| Không biết `v_full` sau khi đổi ga | `v_full` gắn với `--max-throttle` | Đo lại 2 m. Không kịp đo thì giữ ga như lúc đo |
| Xe trôi xa khi dừng ga | Xe chỉ trôi, không phanh | `brake_decel` nhỏ (có thể dưới 1.0), phải khai đúng |
| Mỗi lần đo một số | Pin, mặt sàn | Lấy số nhỏ nhất trong 3 lần, nhân 0.8 |
| Nhanh lúc tập, chậm lúc thi | Pin yếu | Sạc đầy trước lượt thi, chạy thử 10 s nếu được |

## 6. Sau khi chạy
| Dấu hiệu | Nguyên nhân có thể | Cách xử lý |
|---|---|---|
| Không thấy `summary.json` | Chưa vào vòng chạy (lỗi lúc khởi động) | Đọc dòng lỗi cuối trên terminal |
| Mất log sau khi trả xe | Chưa sao lưu | `tar czf rec_xe1_$(date +%d%m).tgz rec runs` **trước** khi trả xe, tải về, chép lên Drive |
| Xe hôm sau khác xe hôm trước | Lab đổi xe | Làm lại mục 2 trong `HUONG_DAN_LAB.md` (lái, ga, LiDAR). Không dùng lại `--steer-offset` cũ |

## 7. Khi không biết lỗi do đâu
1. Dừng xe, ghi lại: lệnh, số xe, pin, chuyện gì xảy ra ở giây thứ mấy.
2. Mở `frames.csv` ở giây đó. Cột `lost` cho biết lỗi camera, cột `avoid` cho biết lỗi né vật hoặc verifier, cột `total` cho biết lỗi độ trễ.
3. Chạy lại lệnh tốt gần nhất. Vẫn lỗi thì do xe, pin hoặc sa bàn, không phải do tham số vừa đổi.
4. Gửi thư mục `rec/` và mô tả cho người sửa code.
