# jetracer_llm (Team LLM)

Di lab: doc HUONG_DAN_LAB.md truoc. Vong chung ket (Smart City): HUONG_DAN_CHUNG_KET.md,
chuong trinh tools/city_run.py, train model bien bao tools/train_signs.py.

Mot goi catkin duy nhat. Loi (verifier, health, latency) la Python thuan, tuong thich 2.7 va 3.

    jetracer_llm/
      config/params.yaml        moi nguong; dung chung cho node va mo phong
      launch/sim.launch         mo phong vong kin (khong can Gazebo)
      scripts/verifier_node.py  node ROS cua verifier (da sua, chua chay tren xe that)
      scripts/sim_world_node.py "the gioi + xe" gia lap de chay that verifier_node
      src/jetracer_llm/         verifier.py, health.py, latency.py
      tools/                    calib_fisheye.py, measure_braking.py, sim_scenarios.py, make_sim_images.py
      tests/                    86 test, khong can ROS (node duoc thu bang rospy gia)

## Test (khong can ROS)
    python3 -m unittest discover -s tests
    python3 tools/sim_scenarios.py --sweep      # 5 kich ban + do nhay voi phanh/tre that khac tham so

## Mo phong co ROS
    roslaunch jetracer_llm sim.launch obstacle:=low fault:=none
    # fault: camera_dropout | camera_black | lidar_dropout | detector_dropout
    # sim_brake:=1.0 latency:=0.3   thu khi xe that phanh yeu / tre lon hon tham so
    # cam_min_range:=0.6 blind:=0.9 thu vat bien mat trong vung mu (latch)

## Hop dong voi node phat hien vat thap (QUAN TRONG)
Node do PHAI phat /lowobj_footprints (PoseArray, he truc SAU xe) o MOI khung xu ly, ke ca
danh sach RONG. Do la nhip tim cua detector; im qua health.detector_max_age => camera bi coi la hong.
Sau khi xe dung vi vat bien mat trong vung mu: publish std_msgs/Empty len /verifier_reset de nha.

## Kiem tra tren Nano (Melodic, Python 2.7) - lam truoc khi tin ket qua
    cd ~/catkin_ws/src && cp -r <thu muc nay> . && cd .. && catkin_make && source devel/setup.bash
    python -m unittest discover -s src/jetracer_llm/tests      # Python 2.7 cua Melodic
    roslaunch jetracer_llm sim.launch                          # phai in DUNG AN TOAN
    rostopic hz /scan   # roi dat health.lidar_max_age ~ 2 x chu ky quet

## Phai DO tren xe that truoc khi tin so lieu (config/params.yaml)
- front_offset (truc sau -> can truoc), lidar_offset_x, wheelbase, width
- brake_decel va thoi gian tre cap hanh: tools/measure_braking.py (ESC co the de xe troi, khong phanh)
- cam_blind_range: khoang gan nhat camera con thay vat (+ ~0.15 m) ; goc 0 cua LiDAR co huong ra truoc xe khong
- /jetracer hieu /cmd_vel la toc do goc hay goc lai (verifier coi angular.z la goc lai; control_adapter phai doi)

## Gioi han da biet
- Khi chi camera hong ma co vat thap: xe bo 0.3 m/s (cam_bad_policy: crawl) hoac dung (stop). Chon co chu y.
- Khi chi LiDAR hong va vat nam trong mat phang ma camera khong bao: khong cam bien nao thay.
- Ket qua mo phong chi chung minh logic va day noi; do chinh xac phu thuoc so do thuc te.

## Speed Track (khong can train, khong can ROS)
    python3 tools/sim_track.py --suite                                   # mo phong tren sa ban mau
    python3 tools/speed_track.py --dry-run --seconds 20 --record rec/dry # tren xe, dong co khong chay
    python3 tools/speed_track.py --max-throttle 0.15 --record rec/run1   # chay that, bat dau tu ga thap
    python3 tools/speed_track.py --replay rec/run1/images --out dbg      # o nha, xem lai tung khung
Khong chay cung slam.launch / gscam / notebook (tranh camera va dong co).
Chinh tham so: --set kp=2.0 --set 'line_hue=[3,25]' ; lai nguoc: --steer-sign -1.
Mo phong chi chung minh logic, chua chay tren xe that.

## Ne vat can bang LiDAR (khong can biet truoc kich thuoc vat)
Terminal 1 - CHI driver LiDAR, KHONG slam.launch (slam.launch bat ca gscam va node dong co):
    ls $(rospack find jetracer)/launch           # tim launch chi co LiDAR, ten co the la lidar.launch
    roslaunch jetracer lidar.launch
Terminal 2:
    rosrun jetracer_llm scan_bridge_node.py
Terminal 3:
    python3 tools/speed_track.py --lidar-check   # dat hop TRUOC xe: cot FRONT phai giam; sai thi --aset lidar_yaw_deg=180 hoac lidar_flip=true
    python3 tools/speed_track.py --cam-fit --aset road_w=0.45 --aset cam_h=0.12   # xe dung giua doan thang
    python3 tools/speed_track.py --lidar --aset road_w=0.45 --aset cam_h=0.12 --aset cam_pitch_deg=20 --aset cam_hfov_deg=160 --aset v_full=0.5 --max-throttle 0.15 --record rec/run2
--lidar tu bat verifier phia LiDAR lam lop chan cuoi (--aset gate=false chi de go loi).
v_full = toc do that (m/s) o muc --max-throttle dang dung; khai sai co the va cham.
Gioi han: vat thap hon mat quet LiDAR thi khong ne; khe < ~0.30 m thi dung lai va dung luon.
