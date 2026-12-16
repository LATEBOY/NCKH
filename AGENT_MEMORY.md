# 📒 AGENT_MEMORY — Dự án Drone NCKH

> Cập nhật lần cuối: **17/12/2026**
> File này ghi lại toàn bộ ngữ cảnh, quyết định kỹ thuật, và tiến độ dự án.

---

## 🎯 Mục tiêu dự án

> _(Chưa xác định chi tiết — cần hỏi người dùng để điền vào đây)_

- **Tên dự án:** Drone NCKH — Hạ cánh chính xác & Định vị đa bãi đáp (ArUco Nano + RArUco + PX4)
- **Mục tiêu chính:** Phát triển hệ thống drone tự hành tìm kiếm, lập bản đồ mốc (ID 1–4) và hạ cánh chính xác bằng thị giác đa tỷ lệ (RArUco / ArUco Nano) kết hợp PX4 EKF2/GPS + Offboard ROS 2.
- **Deadline / Mốc thời gian:** Giai đoạn A3 (Hoàn thành kiểm thử SITL gió/nhiễu + vật cản tĩnh; chuẩn bị lắp ráp & bring-up phần cứng thật).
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

### Phiên 6 — 09/12/2026
- ✅ Tinh chỉnh hoàn thiện bộ điều khiển Giai đoạn A2 (`config_tag: "tuned_a2"` trong `mission_params.yaml`):
  - Cập nhật PID & pha cuối: `kp_xy: 0.65`, `ki_xy: 0.12`, `kd_xy: 0.28`, `align_tolerance_final_m: 0.04`, `touchdown_altitude_m: 0.58`, `touchdown_timeout_sec: 8.0`, `stable_hold_sec: 0.5`.
- 📊 Kết quả Benchmark tổng hợp 3 lượt chạy liên tiếp (`benchmark_logs/compare_20261209_025825/` — tổng **12/12 lượt hạ cánh thành công**, 100%):
  - **Pad 1:** Mean `0.0341 m` (Max `0.0373 m`) — **ĐẠT (< 0.05 m)**
  - **Pad 2:** Mean `0.0302 m` (Max `0.0325 m`) — **ĐẠT (< 0.05 m)**
  - **Pad 3:** Mean `0.0399 m` (Max `0.0485 m`) — **ĐẠT (< 0.05 m)**
  - **Pad 4:** Mean `0.0393 m` (Max `0.0447 m`) — **ĐẠT (< 0.05 m)**
  - **Tổng thể (OVERALL):** `Mean err_xy = 0.0359 m`, `Std = 0.0066 m`, `Min = 0.0263 m`, `Max = 0.0485 m` — **100% đạt KPI `< 5 cm`**; đã xuất đầy đủ bảng tổng hợp, biểu đồ và báo cáo `.docx`/`.pdf`.
- ⚠️ Ghi nhận điểm còn cần tối ưu: vẫn còn xuất hiện `marker_loss_count` (1–5 lần/bãi đáp) trong quá trình hạ cánh.

### Phiên 7 — 15/12/2026
- ✅ Thiết lập và chạy thử thành công mô phỏng hoàn chỉnh trên máy Ubuntu 24.04.4 LTS (`trietphan`, workspace `/media/trietphan/Data/Du_An_NCKH/NCKH`) với **ROS 2 Jazzy + Gazebo Harmonic 8.16.0 + PX4 v1.16.0 SITL**:
  - Cài thêm `ros-jazzy-ros-gz-image`, build & cài `Micro-XRCE-DDS-Agent v2.4.3` (`/usr/local/bin/MicroXRCEAgent`), clone `px4_msgs` nhánh `release/1.16` (khớp PX4 v1.16.0) và build thành công `ros2_ws`.
  - Gỡ các gói `gz-jetty` xung đột trực tiếp với `gz-harmonic` (gây lỗi `gz-rendering-ogre2` v10 đè v8 và trùng protobuf descriptor).
  - Cập nhật tương thích PX4 v1.16 & đa máy:
    - `mission_state_machine.py`: subscribe song song `/fmu/out/vehicle_status` và `/fmu/out/vehicle_status_v1`, bỏ hardcode đường dẫn `/media/lateboy/...` sang đường dẫn tương đối (`logs/`, `benchmark_logs/`).
    - `mission_params.yaml`: đổi `benchmark_csv_path` và `benchmark_log_dir` sang đường dẫn tương đối.
    - `gazebo/worlds/landing_arena.sdf`: bổ sung plugin `gz-sim-magnetometer-system` và `<magnetic_field>` (khắc phục `Preflight Fail: Found 0 compass` trên PX4 v1.16).
    - `scripts/run_sim.sh`: cô lập `PYTHONNOUSERSITE=1` (tránh `numpy 2.x` trong `~/.local` làm hỏng `cv_bridge`), tách `source /opt/ros/jazzy/setup.bash` chỉ cho ROS 2 nodes (tránh `gz_transport_vendor` đè `gz-transport13` của hệ thống), truyền `PX4_GZ_MODELS`, chạy `px4 -d`, và tự động set `NAV_DLL_ACT 0` cho SITL.
- 📊 Kết quả bay thử thực tế (`benchmark_logs/20261215_233853_tuned_a2`):
  - **4/4 bãi đáp `SUCCESS` (`MISSION_COMPLETE`)**, đạt **4/4 KPI < 5 cm**:
    - `Mean err_xy = 0.0227 m (2.27 cm)`, `Max err_xy = 0.0406 m (4.06 cm)`
    - Pad 1: `0.0159 m` (1.59 cm), Pad 2: `0.0290 m` (2.90 cm), Pad 3: `0.0055 m` (0.55 cm), Pad 4: `0.0406 m` (4.06 cm)
- ✅ Nâng cấp bãi đáp lên **ArUco lồng đồng tâm (`DICT_6X6_50`)** & làm mượt quá trình đáp (loại bỏ khựng):
  - `scripts/generate_raruco_pads.py`: lồng mã nhỏ `128 px` (`0.125 m`, ID 11–14) chính giữa ô trắng `192 px` (`2x2` ô trung tâm) của mã lớn `768 px` (`0.75 m`, ID 1–4) tại tâm `(0, 0)`, giữ quiet-zone trắng sạch `128 px` xung quanh.
  - `aruco_detector.py` & `vision_node.py`: thay hysteresis khóa cứng cũ bằng nội suy tuyến tính liên tục (`blend`) giữa `large` (`z >= 1.50 m`) và `small` (`z <= 0.85 m`), không bỏ frame khi chỉ thấy 1 mã.
  - `mission_state_machine.py` & `mission_params.yaml` (`config_tag: nested_a2`): thay hạ độ cao bậc thang bằng ramp tuyến tính mượt theo `z` + taper mềm theo `horiz_err`, hạ `touchdown_altitude_m` xuống `0.38 m`, thêm cờ `_recovering_transit` chống ping-pong sau mất dấu.
  - Build ROS 2 + `5/5` unit/integration tests PASS (`test_concentric_nested_pad_smooth_scale_transition`).
- 📊 Kết quả bay thử lồng đồng tâm (`benchmark_logs/20261215_235924_nested_a2`):
  - **4/4 bãi đáp `SUCCESS` (`touchdown_gated`, 0 retry, 4/4 KPI < 5 cm)** với thời gian đáp đồng đều **9.5–10.4 s/bãi**:
    - `Mean err_xy = 0.0295 m (2.95 cm)`, `Max err_xy = 0.0316 m (3.16 cm)`, độ cao handoff `z = 0.35–0.37 m`
    - Pad 1: `2.65 cm` (`loss=0`), Pad 2: `3.11 cm` (`loss=1`), Pad 3: `3.16 cm` (`loss=1`), Pad 4: `2.88 cm` (`loss=5`)

### Phiên 8 — 16/12/2026
- ✅ Giảm tốc độ bay toàn hành trình cho drone bay từ từ, êm mượt:
  - `mission_state_machine.py`: nối tham số `cruise_speed_mps` (`0.9 m/s`) và thêm `climb_speed_mps` (`0.7 m/s`) vào bộ nội suy điểm đặt mượt (`smooth=True` trong `_publish_pos_setpoint`) cho `ARM_AND_TAKEOFF`, `GRID_SEARCH`, `TRANSIT_TO_PAD` (kèm giữ XY khi cất cánh khỏi mặt đất `z < 0.8 m` và giới hạn leash).
  - `mission_params.yaml` & `mission_params_real.yaml` & `scripts/launch_gui.sh`: hạ tốc độ tiếp cận thị giác (`max_horiz_vel_mps: 0.32`, `descent_speed_far_mps: 0.28`, `descent_speed_near_mps: 0.10`, `kp_xy: 0.55`, `ki_xy: 0.10`, `kd_xy: 0.24`, `touchdown_timeout_sec: 10.0`).
  - `scripts/run_sim.sh`: đặt giới hạn PX4 SITL (`MPC_XY_VEL_MAX=1.2`, `MPC_XY_CRUISE=0.9`, `MPC_Z_VEL_MAX_UP=0.8`, `MPC_Z_VEL_MAX_DN=0.5`, `MPC_LAND_SPEED=0.35`, `MPC_ACC_HOR=1.5`, `MPC_ACC_HOR_MAX=2.0`).
- 📊 Kết quả bay thử SITL (`benchmark_logs/20261216_001706_nested_a2`):
  - Tốc độ thực tế giảm rõ rệt: `GRID_SEARCH` `vxy_max` `7.46 -> 1.21 m/s` (TB `0.79 m/s`), `ARM_AND_TAKEOFF` `vz_max` `3.19 -> 0.99 m/s`, `TRANSIT_TO_PAD` `vxy_max` `4.19 -> 1.33 m/s`, `VISUAL_APPROACH` `vz_max` `0.82 -> 0.44 m/s`, chạm đất `AUTO.LAND` `0.35 m/s`.
  - **4/4 bãi đáp `SUCCESS` (`touchdown_gated`, 0 retry, 4/4 KPI < 2 cm)**: `Mean err_xy = 0.0101 m (1.01 cm)`, `Max err_xy = 0.0189 m (1.89 cm)` (Pad 1: `1.89 cm`, Pad 2: `1.34 cm`, Pad 3: `0.58 cm`, Pad 4: `0.25 cm`).

### Phiên 9 — 16/12/2026
- ✅ Tái cấu trúc mã nguồn theo từng module độc lập trong `ros2_ws/src/drone_precision_landing/drone_precision_landing/`:
  - `pid_controller.py`: PID 2D (`PrecisionLandingPID`) + `SmoothCarrotPlanner`.
  - `ekf_estimator.py`: Bộ lọc EKF 6 trạng thái (`TargetPoseEKF`) làm mượt tọa độ `solvePnP` trong `vision_node.py`.
  - `obstacle_avoidance.py`: Tránh vật cản dựa trên bản đồ (`ObstacleAvoidancePlanner`) dùng **A\* 8 hướng + làm mượt line-of-sight + khiên đẩy APF**.
  - `arena_spawner.py` & `scripts/spawn_arena.py`: Tự động sinh 8 bãi đáp ArUco lồng đồng tâm (`raruco_pad_1..8`, ID lớn `1–8`, ID nhỏ `11–18`) + 6 cột vật cản ngẫu nhiên mỗi lượt chạy trong sân `14m × 14m`, xuất `gazebo/worlds/landing_arena.sdf` và `config/arena_layout.json` (ENU + PX4 NED).
- ✅ Kiểm thử: `10/10` unit tests PASS (`test_aruco_tracking.py` + `test_modular_components.py`).
- 📊 Kết quả bay thử SITL (`benchmark_logs/20261216_223201_modular_8pad`, Seed `656715`, 8 bãi ngẫu nhiên + 6 vật cản):
  - **8/8 bãi đáp `SUCCESS` (`MISSION_COMPLETE`, `touchdown_gated`, 0 va chạm, 8/8 KPI < 5 cm)**:
  - `Mean err_xy = 0.0194 m (1.94 cm)`, `Max err_xy = 0.0340 m (3.40 cm)` (Pad 1: `1.79 cm`, Pad 2: `0.99 cm`, Pad 3: `3.40 cm`, Pad 4: `1.13 cm`, Pad 5: `2.57 cm`, Pad 6: `1.32 cm`, Pad 7: `3.24 cm`, Pad 8: `1.07 cm`).
- ✅ Nâng cấp nhiệm vụ Giao hàng tự động & An toàn:
  - `delivery_manager.py`: Quản lý đơn hàng (`/delivery/orders`, `/delivery/status`), tối ưu lộ trình **A\* + Nearest-Neighbor + 2-opt**, hỗ trợ `multi_stop` và `hub_and_spoke`, tự quay về **Home `(0, 0)` (`RETURN_HOME`)**.
  - `safety_monitor.py`: Giám sát pin PX4 (`/fmu/out/battery_status`) tính ngân sách năng lượng từng chặng + RTL an toàn, kiểm tra khoảng cách vật cản / góc nghiêng / tốc độ trôi ngang trước khi chạm đất.
  - `12/12` unit tests PASS; bay thử SITL (`benchmark_logs/20261216_224834_delivery_8pad`): lộ trình tối ưu `[3, 8, 6, 4, 5, 2, 1, 7]` (`35.3 m`), **8/8 `SUCCESS` + `Returned Home safely`**, `Mean err_xy = 2.01 cm`, `Max err_xy = 2.61 cm`.

### Phiên 10 — 17/12/2026
- ✅ Triển khai Giai đoạn A3 (chống mất dấu marker, kịch bản gió/nhiễu SITL, tương thích PX4 v1.18) và hợp nhất hoàn chỉnh với kiến trúc module 8 bãi đáp giao hàng từ `origin/main`:
  - **Thị giác (`aruco_detector.py`, `vision_node.py`, `test_aruco_tracking.py`):** Tinh chỉnh tham số OpenCV 4.6, pipeline tiền xử lý fallback theo tầng nhanh (Gaussian denoise → chuẩn hóa ánh sáng nền → CLAHE + unsharp → 2× pyramid → inpaint che khuất), kiểm tra hợp lệ `solvePnP` + fallback `SOLVEPNP_ITERATIVE`, hỗ trợ đầy đủ 8 bãi đáp lồng đồng tâm (ID `1–8` / `11–18`), và tích hợp `TargetPoseEKF` với reset trạng thái stale sau dropout `> 0.5 s` (`ekf_reset_timeout_sec`).
  - **Gazebo & SITL (`arena_spawner.py`, `landing_arena.sdf`, `x500_mono_cam_down/model.sdf`, `scripts/run_sim.sh`):** Bổ sung `gz-sim-wind-effects-system` + `<wind>` vào cả `arena_spawner.py` (mọi sân 8 bãi + 6 vật cản sinh ngẫu nhiên) và `landing_arena.sdf`, camera Gaussian noise trên `x500_mono_cam_down`, tùy chọn CLI/env `--scenario <clean|windy|noisy|stress>`, `--wind`, `--wind-gust`, `--camera-noise`, `--seed`, `--skip-spawn`, `--headless`, và tự định vị `gz` trong shell non-interactive mà vẫn giữ nguyên cô lập `gz_transport_vendor` của Phiên 7.
  - **Điều khiển, An toàn & Phần cứng thật (`mission_state_machine.py`, `landmark_map_node.py`, `mission_params.yaml`, `mission_params_real.yaml`):** Giữ trọn kiến trúc module 8 bãi (`ObstacleAvoidancePlanner` A\*+APF, `DeliveryManager` A\*+2opt + `RETURN_HOME`, `SafetyMonitor`, `PrecisionLandingPID`, `SmoothCarrotPlanner`), bổ sung tương thích uORB versioned PX4 v1.18 (`_px4_topic` cho cả `VehicleLocalPosition`, `VehicleStatus`, `BatteryStatus` — vẫn tương thích v1.15/v1.16), tích hợp cửa sổ grace/coast mất dấu ngắn (`marker_loss_grace_sec: 0.30 s`) chống trôi gió, và đồng bộ toàn bộ tham số module với mặc định an toàn vào `mission_params_real.yaml` (`use_real:=true`).
- 📊 Kết quả kiểm thử sau hợp nhất (hệ thống hợp nhất 8 bãi + 6 cột vật cản + `RETURN_HOME`, Seed `128602`, PX4 v1.18 + Gazebo Harmonic + ROS 2 Jazzy):
  - **Build & Unit Tests:** `colcon build --packages-select drone_precision_landing` **PASS**, `pytest` **19/19 PASS** (`test_aruco_tracking.py` + `test_modular_components.py`), `gz sdf -k` & `bash -n scripts/run_sim.sh` **PASS**.
  - **Kịch bản `clean`** (`310.1 s`, tuyến A\*+2opt `[3, 8, 6, 4, 5, 2, 7, 1]`): **8/8 bãi đáp `SUCCESS` + `RETURN_HOME` (`MISSION_COMPLETE`)**, `Mean err_xy = 1.74 cm`, `Max err_xy = 2.84 cm` (Pad 5), **`marker_loss_count = 0`** cả 8/8 bãi, **0 va chạm** (min clearance `1.094 m` / 14,741 mẫu).
  - **Kịch bản `stress`** (gió `3.5 2.0 0.0 m/s` + gust `1.0` + camera noise `0.035`, `311.1 s`, tuyến `[2, 5, 4, 6, 8, 3, 7, 1]`): **8/8 bãi đáp `SUCCESS` + `RETURN_HOME` (`MISSION_COMPLETE`)**, `Mean err_xy = 2.15 cm`, `Max err_xy = 3.74 cm` (Pad 7), **`marker_loss_count = 0`** cả 8/8 bãi, **0 va chạm** (min clearance `1.061 m` / 14,806 mẫu).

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
- [x] Tinh chỉnh bộ điều khiển (`kp_xy`, `kd_xy`, vận tốc tiếp cận tối đa) và tốc độ hạ độ cao ở pha cuối trong `mission_params.yaml`
- [x] Rà soát ngưỡng độ cao chuyển giao (`touchdown_altitude_m`), `align_tolerance_final_m` và cơ chế `auto_land` / `force_disarm`
- [x] Giảm nhiễu / độ trễ ước lượng `solvePnP` ở độ cao thấp (`vision_node` / `aruco_detector`) nếu cần
- [x] Chạy kiểm thử lặp lại nhiều lượt và ghi nhận bảng thống kê sai số 4 bãi đáp (`compare_20261209_025825`: 12/12 lượt, Mean `3.59 cm`, Max `4.85 cm`; `20261216_001706_nested_a2`: Mean `1.01 cm`, Max `1.89 cm`)

### 🚀 Giai đoạn A3 & Phần cứng thật
- [x] Hợp nhất kiến trúc module 8 bãi giao hàng (`A*+2opt` + `EKF` + `PID` + `SafetyMonitor` + `RETURN_HOME`) với detector chống mất dấu, tương thích PX4 v1.18, và kịch bản gió/nhiễu (`clean` & `stress`, Seed `128602`): **8/8 `SUCCESS` + `RETURN_HOME`**, `marker_loss_count = 0`, 0 va chạm, Mean `1.74 cm` (`clean`) / `2.15 cm` (`stress`), **19/19 pytest PASS**
- [ ] Lắp ráp & bring-up phần cứng thật theo `REAL_HARDWARE_BRINGUP.md`

---

## 🔧 Danh sách linh kiện phần cứng (BOM)

| STT | Hạng mục | Linh kiện / Model |
|---:|---|---|
| 1 | Khung drone | F450 |
| 2 | Động cơ | X3115 900KV |
| 3 | ESC | DAKEFPV 3-8S 70A 4-in-1 brushless ESC |
| 4 | Pin | Ovonic 4S1P 5200mAh 14.8V 90C (XT60) |
| 5 | Cánh quạt | 1045 |
| 6 | Bộ điều khiển bay | Pixhawk 6C |
| 7 | Module nguồn | PM07 |
| 8 | GPS / GNSS | GPS M10 |
| 9 | Máy tính nhúng | Raspberry Pi 5 (8GB) |
| 10 | Camera | Raspberry Pi Camera Module V2 |
| 11 | Telemetry | Holybro SiK Telemetry Radio V3 433MHz |
| 12 | Tay điều khiển | RadioMaster Pocket ELRS 2.4GHz |
| 13 | Vi điều khiển | Arduino Nano |
| 14 | Phụ kiện | Dây ràng pin |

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
