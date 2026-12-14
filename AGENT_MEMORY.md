# 📒 AGENT_MEMORY — Dự án Drone NCKH

> Cập nhật lần cuối: **08/12/2026**
> File này ghi lại toàn bộ ngữ cảnh, quyết định kỹ thuật, và tiến độ dự án.

---

## 🎯 Mục tiêu dự án

> _(Chưa xác định chi tiết — cần hỏi người dùng để điền vào đây)_

- **Tên dự án:** Drone NCKH — Hạ cánh chính xác & Định vị đa bãi đáp (ArUco Nano + RArUco + PX4)
- **Mục tiêu chính:** Phát triển hệ thống drone tự hành tìm kiếm, lập bản đồ mốc (ID 1–4) và hạ cánh chính xác bằng thị giác đa tỷ lệ (RArUco / ArUco Nano) kết hợp PX4 EKF2/GPS + Offboard ROS 2.
- **Deadline / Mốc thời gian:** Giai đoạn A2 (Đang triển khai) — Tối ưu độ chính xác hạ cánh (**sai số tâm < 5 cm** ổn định cho cả 4/4 bãi đáp).
- **Phần cứng mục tiêu:** Quadcopter PX4 (SITL: `gz_x500_mono_cam_down`), camera RGB đơn hướng xuống (sau này port lên Jetson / Raspberry Pi 5 + Global Shutter).
- **Stack kỹ thuật:** Ubuntu (22.04 ROS 2 Humble hoặc 24.04 ROS 2 Jazzy) + PX4 v1.15 SITL + Gazebo Harmonic + uXRCE-DDS + Python (`rclpy`) + OpenCV (`cv2.aruco`, `solvePnP`).

---

## 🛠️ Môi trường & Tools đã thiết lập

### Antigravity Skills/Plugins đã cài:

#### ✅ Robotics Plugin (Antigravity Official)
- MuJoCo simulation (vật lý 3D)
- Collision-free motion planning
- Visual servoing (điều khiển bằng camera)
- Sim-to-Real transfer workflow
- MuJoCo Studio (3D web viewer)
- 3D asset authoring (MJCF)

#### ✅ drone-cv-expert (`curiositech/windags-skills`)
- Path: `~\.gemini\config\skills\drone-cv-expert`
- PID controller tuning & flight modes
- SLAM / Visual Odometry (ORB-SLAM)
- Sensor Fusion: EKF, UKF
- Edge AI: YOLO, TensorRT, ONNX, ByteTrack trên NVIDIA Jetson
- MAVLink, Pixhawk, PX4, ArduPilot integration
- Path planning: A*, RRT*

#### ✅ ros-robotics (`wzyn20051216/ros-robotics-skill`)
- Path: `~\.gemini\config\skills\ros-robotics`
- ROS 1 / ROS 2 (catkin, colcon, ament)
- Navigation2 (Nav2), TF, RViz
- URDF/Xacro modeling
- ros2_control, MAVROS
- micro-ROS (MCU integration)
- ⚠️ Có security alerts (High Risk từ Socket/Snyk) — dùng cẩn thận

#### ❌ robotics-skills-suite — Không cài được (repo thiếu SKILL.md)

---

## 📁 Cấu trúc thư mục dự án

```
d:\DRONE_NCKH\
├── GEMINI.md              ← Rule tự động load context (đừng xóa!)
├── AGENT_MEMORY.md        ← File này — bộ nhớ dự án
└── ...                    ← (các file dự án sẽ được thêm vào đây)
```

---

## 📋 Lịch sử phiên làm việc

### Phiên 1 — 28/11/2026
- ✅ Tìm kiếm và đánh giá các skills/plugins phù hợp cho drone dev
- ✅ Cài **Robotics Plugin** từ Antigravity Marketplace
- ✅ Cài **drone-cv-expert** từ `curiositech/windags-skills`
- ✅ Cài **ros-robotics** từ `wzyn20051216/ros-robotics-skill`
- ✅ Tạo hệ thống bộ nhớ persistent (GEMINI.md + AGENT_MEMORY.md)
- ⏳ Chưa bắt đầu phát triển thực tế — đang trong giai đoạn thiết lập

### Phiên 2 — 02/12/2026
- ✅ Thực hiện `/grill-me` chốt toàn bộ kiến trúc **Giai đoạn A (PX4 SITL + Gazebo + ROS 2)**
- ✅ Tiếp nhận tài liệu tổng hợp 10 công trình nghiên cứu ArUco/Fiducial Marker (2017–2026), trọng tâm **RArUco (2026)** & **ArUco Nano (2026)**
- ✅ Xác nhận môi trường máy hiện tại: **Ubuntu 24.04.5 LTS (`noble`)** (chưa cài ROS 2 / PX4 / Gazebo)
- ✅ Sinh toàn bộ bộ khung Giai đoạn A trong `/media/lateboy/PHUC/DRONE_NCKH`:
  - `scripts/setup_ubuntu_env.sh`, `scripts/run_sim.sh`, `scripts/generate_raruco_pads.py`, `README.md`
  - `gazebo/worlds/landing_arena.sdf` + 4 model bãi đáp `gazebo/models/raruco_pad_{1..4}`
  - Package `ros2_ws/src/drone_precision_landing`: `mission_params.yaml`, `sim_bridge.launch.py`, `mission.launch.py`, `aruco_detector.py`, `vision_node.py`, `landmark_map_node.py`, `mission_state_machine.py`

### Phiên 3 — 02/12/2026
- ✅ Cài đặt thành công toàn bộ môi trường mô phỏng trên Ubuntu 24.04.5 LTS:
  - **ROS 2 Jazzy** + `ros-jazzy-ros-gz-sim` (**Gazebo Sim 8.15.0 / Harmonic**)
  - **Micro-XRCE-DDS-Agent v2.4.3** (`/usr/local/bin/MicroXRCEAgent`)
  - **PX4 v1.15 SITL** (`~/PX4-Autopilot/build/px4_sitl_default/bin/px4`)
  - Sinh xong 4 texture bãi đáp `raruco_pad_{1..4}.png` và build xong `px4_msgs` + `drone_precision_landing`
- 🔧 Khắc phục tương thích Ubuntu 24.04 trong `scripts/setup_ubuntu_env.sh` & `scripts/generate_raruco_pads.py`:
  - Nâng `Micro-XRCE-DDS-Agent` từ `v2.4.2` lên `v2.4.3`, thêm `PIP_BREAK_SYSTEM_PACKAGES=1` và `--no-sim-tools` cho `ubuntu.sh` của PX4 v1.15
  - Hạ `numpy<2` (`1.26.4`) cho tương thích `python3-opencv` (4.6) và bổ sung fallback `cv2.aruco.drawMarker`

### Phiên 4 — 06/12/2026
- ✅ Chạy thử thành công toàn bộ mô phỏng PX4 v1.15 SITL + Gazebo Harmonic + ROS 2 Jazzy qua `scripts/run_sim.sh`
- 🔧 Các lỗi đã khắc phục khi chạy thử:
  - Tạo model `gazebo/models/x500_mono_cam_down/` (camera hướng xuống dưới gầm `0.10 0 -0.05`) và sửa `scripts/run_sim.sh` chạy Gazebo standalone + source ROS 2 trước PX4 (nạp `libgz-utils2.so.2`)
  - Bổ sung `AirPressure`, `Contact`, `ApplyLinkWrench` vào `gazebo/worlds/landing_arena.sdf` (khắc phục `Preflight Fail: barometer 0 missing`)
  - Sửa segfault OpenCV 4.6 trong `aruco_detector.py` (ưu tiên `DetectorParameters_create()`)
  - Sửa `landmark_map_node.py`: bỏ check `lat_lon_valid` (PX4 v1.15) và bổ sung bù góc nghiêng 3D bằng quaternion `/fmu/out/vehicle_attitude`
  - Thêm cơ chế phục hồi mất marker > 1.5s về `TRANSIT_TO_PAD` trong `mission_state_machine.py` và tinh chỉnh `mission_params.yaml` (`touchdown_altitude_m: 0.48`, `align_tolerance_final_m: 0.08`, `landing_mode: "auto_land"`, `kp_xy: 0.55`, `kd_xy: 0.25`, `transit_altitude_m: 3.0`)
- 📊 Kết quả test thực tế:
  - Lock cả 4 bãi đáp trong ~5 giây (`GRID_SEARCH`)
  - **Không còn vòng lặp mất marker:** Đạt `MISSION_COMPLETE (All pads visited)` liên tiếp 4/4 bãi đáp:
    - Pad 1: `Final handoff (last z=0.48m, err=0.144m)`
    - Pad 2: `Touchdown (z=0.59m, err=0.059m)`
    - Pad 3: `Final handoff (last z=0.21m, err=0.204m)`
    - Pad 4: `Final handoff (last z=0.38m, err=0.157m)`

### Phiên 5 — 08/12/2026
- ✅ Chuẩn bị cấu hình và mã nguồn cho phần cứng thật (**F450 + Pixhawk 6C + Raspberry Pi 5 + Pi Camera V2**, không LiDAR):
  - Tham số hóa bộ lọc EMA độ cao thấp (`ema_altitude_threshold_m`, `ema_alpha_low_alt`) trong `vision_node.py`
  - Bổ sung chế độ an toàn `single_pad_mode` & `manual_takeoff_handoff` trong `mission_state_machine.py` (phi công cất cánh bằng tay ở Position mode rồi gạt sang Offboard)
  - Tạo `ros2_ws/src/drone_precision_landing/config/mission_params_real.yaml` với PID êm hơn (`kp_xy: 0.45`, `ki_xy: 0.05`, `kd_xy: 0.16`, `max_horiz_vel_mps: 0.35`, `auto_land` ở `0.55 m`) và hỗ trợ `use_real:=true` trong `mission.launch.py`
  - Tạo tài liệu `REAL_HARDWARE_BRINGUP.md` (tham số Pixhawk 6C, `camera_ros` khóa màn trập 1–2 ms, quy trình bay thử 4 bước)
  - Build kiểm tra thành công `colcon build --packages-select drone_precision_landing` (ROS 2 Jazzy)
  - Bổ sung cửa sổ xem camera trực tiếp (`show_debug_window`) trong `vision_node.py` và node `camera_ros` (`ExposureTime: 1500` µs) trong `mission.launch.py` khi `use_real:=true`
  - Bổ sung **Hysteresis một chiều** chống ping-pong mã lớn/nhỏ trong `aruco_detector.py` (khóa mã nhỏ sau 3 frame ở `z < 1.0 m`, không nhảy ngược về mã lớn trừ khi mất > `0.6 s` hoặc `z > 1.5 m`) và rút ngắn timeout mất dấu tầm siêu thấp (`z <= 0.60 m` -> `0.5 s`) sang `auto_land` trong `mission_state_machine.py`
  - Xây dựng hệ thống ghi log Benchmark & xuất báo cáo Giai đoạn A2:
    - Thêm `benchmark_logger.py` (buffered RAM, flush khi chuyển trạng thái/hoàn tất bãi đáp) tích hợp vào `mission_state_machine.py`, xuất `config_snapshot.yaml`, `timeseries.csv`, `summary_pads.csv`, `summary.json` vào `benchmark_logs/<run_id>/` (bật/tắt qua `enable_benchmark_log`, gán nhãn qua `config_tag`, giữ nguyên `landing_benchmark.csv` cũ)
    - Thêm `scripts/generate_benchmark_report.py`: xuất bảng `benchmark_summary_table.{md,csv}`, 4 biểu đồ PNG 300 DPI (`plots/`), và báo cáo `Dữ liệu kỹ thuật - <config_tag>_<run_id>.{docx,pdf}`
    - Cách dùng: `python3 scripts/generate_benchmark_report.py --latest` (hoặc `--runs benchmark_logs/<run1> benchmark_logs/<run2>`)
  - Bay thử SITL thu thập log thật (`benchmark_logs/20261208_020012_baseline`): **4/4 bãi đáp `SUCCESS` (`MISSION_COMPLETE`)**, `Mean err_xy = 0.0367 m`, `Max err_xy = 0.0526 m` (Pad 1: `0.0255 m`, Pad 2: `0.0526 m`, Pad 3: `0.0404 m`, Pad 4: `0.0285 m`) — đạt 3/4 bãi `< 0.05 m`, Pad 2 còn lệch nhẹ `5.26 cm` (kèm 10 lần mất dấu marker); đã xuất đầy đủ Word + PDF + 4 biểu đồ PNG.

---

## 🗺️ Roadmap / Việc cần làm tiếp theo

- [x] Xác định rõ mục tiêu và yêu cầu kỹ thuật của NCKH (Giai đoạn A)
- [x] Chọn stack: PX4 v1.15 SITL + Gazebo Harmonic + uXRCE-DDS + ROS 2 (Python `rclpy`)
- [x] Sinh bộ khung ROS 2 workspace, Gazebo world + marker ID 1–4 và script cài đặt
- [x] Kiểm tra phiên bản Ubuntu trên máy (`Ubuntu 24.04.5 LTS`)
- [x] Chạy `scripts/setup_ubuntu_env.sh` để cài ROS 2 Jazzy + PX4 v1.15 SITL + Gazebo Harmonic + uXRCE-DDS và sinh texture PNG cho 4 bãi đáp
- [x] Chạy thử mô phỏng bằng `scripts/run_sim.sh` và tinh chỉnh PD/ngưỡng hạ cánh — hoàn thành **4/4 bãi đáp (`MISSION_COMPLETE`)** không còn vòng lặp

### 🎯 Giai đoạn A2: Tối ưu độ chính xác hạ cánh (< 5 cm)
- **Tiêu chí đạt (KPI):** Sai số tâm ngang (XY) khi chạm/chuyển giao cuối **< 0.05 m (5 cm)** ổn định trên cả **4/4 bãi đáp** (ID 1–4), giữ tỷ lệ hoàn thành `MISSION_COMPLETE` 100%.
- [ ] Tinh chỉnh bộ điều khiển (`kp_xy`, `kd_xy`, vận tốc tiếp cận tối đa) và tốc độ hạ độ cao ở pha cuối trong `mission_params.yaml`
- [ ] Rà soát ngưỡng độ cao chuyển giao (`touchdown_altitude_m`), `align_tolerance_final_m` và cơ chế `auto_land` / `force_disarm`
- [ ] Giảm nhiễu / độ trễ ước lượng `solvePnP` ở độ cao thấp (`vision_node` / `aruco_detector`) nếu cần
- [ ] Chạy kiểm thử lặp lại nhiều lượt và ghi nhận bảng thống kê sai số 4 bãi đáp

---

## 💡 Quyết định kỹ thuật đã đưa ra

1. **Môi trường & Ngôn ngữ:**
   - Chạy trên máy cài Ubuntu trực tiếp (hỗ trợ cả Ubuntu 22.04/Humble và 24.04/Jazzy, dùng PX4 v1.15 + Gazebo Harmonic + `uXRCE-DDS`).
   - Cả 3 ROS 2 nodes viết bằng **Python (`rclpy`)** trong Giai đoạn A; tách lớp detector để sau có thể bọc **ArUco Nano (C++ header-only)** qua `pybind11` khi lên phần cứng nhúng.
2. **Mô hình Drone & Bãi đáp (Gazebo):**
   - Drone SITL: `gz_x500_mono_cam_down` (chỉ camera RGB hướng xuống + EKF2/GPS/Baro mặc định của PX4, đo $Z$ trực tiếp qua `solvePnP`).
   - 4 bãi đáp riêng biệt tại 4 vị trí (ID 1–4), thiết kế **đồng tâm đa tỷ lệ kiểu RArUco** (cùng ID hoặc cặp lồng ngoài–trong tương thích `cv2.aruco` + texture RArUco) để bám mượt từ độ cao quét 4 m xuống 15–20 cm.
3. **Node Thị giác (`vision_node`):**
   - Đọc ảnh từ `ros_gz_bridge`, tiền xử lý đa tỷ lệ (CLAHE / image pyramid / adaptive threshold) + `cv2.aruco`, ước lượng 6-DoF & độ cao $Z$ qua `solvePnP`, xuất tọa độ tương đối theo Camera/Body frame.
4. **Node Bản đồ mốc (`landmark_map_node`):**
   - Lưu **Local NED $(X_i, Y_i)$** theo gốc EKF2 (đã fuse GPS) làm chuẩn điều khiển trực tiếp cho `TrajectorySetpoint`, kèm `(lat, lon)` tham chiếu và lọc trung bình trượt giảm nhiễu khi quét trên cao.
5. **Node Điều khiển & Trạng thái (`mission_state_machine`):**
   - Chuỗi: `Takeoff` $\rightarrow$ `Grid Search` (quỹ đạo **Lawnmower** ở độ cao cấu hình ~4.0 m) $\rightarrow$ `Approach/Landing` (NED) lần lượt qua các bãi ID 1–4 (hoặc chuyển tới $(X_i, Y_i)$ ở độ cao 2–3 m bằng EKF2/GPS khi bãi mục tiêu bị khuất FOV rồi khóa thị giác trở lại).
   - Ở độ cao thị giác **15–20 cm** và sai số tâm **$< 5\text{ cm}$** ổn định: hỗ trợ cấu hình YAML giữa **Force Disarm (`param2=21196`)** (mặc định trong SITL) và **PX4 `AUTO.LAND`**; hỗ trợ 2 chế độ chuyển bãi (`hover/chờ` rồi bay lên 2–3 m hoặc `disarm -> chờ -> re-arm`).

---

## 📝 Ghi chú khác

_(Thêm vào đây khi cần)_
