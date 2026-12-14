# Drone NCKH — Hạ cánh chính xác & Định vị đa bãi đáp (Giai đoạn A)

Hệ thống mô phỏng drone tự hành tìm kiếm, lập bản đồ mốc (ID 1–4) và hạ cánh chính xác sử dụng **PX4 v1.15 SITL (`gz_x500_mono_cam_down`)**, **Gazebo Harmonic**, **uXRCE-DDS** và **ROS 2 (`rclpy`)**.

## Cấu trúc thư mục

- `scripts/setup_ubuntu_env.sh`: Cài đặt ROS 2 Jazzy (Ubuntu 24.04) hoặc Humble (Ubuntu 22.04), Micro-XRCE-DDS-Agent, PX4 v1.15 SITL, sinh texture RArUco và build `ros2_ws`.
- `scripts/generate_raruco_pads.py`: Sinh ảnh PNG cho 4 bãi đáp đồng tâm đa tỷ lệ RArUco (`DICT_4X4_50`, ID 1–4).
- `scripts/run_sim.sh`: Khởi chạy toàn bộ stack mô phỏng và nhiệm vụ.
- `gazebo/worlds/landing_arena.sdf` & `gazebo/models/raruco_pad_{1..4}`: Môi trường Gazebo Harmonic và 4 bãi đáp.
- `ros2_ws/src/drone_precision_landing/`:
  - `config/mission_params.yaml`: Cấu hình camera, kích thước marker ngoài/trong, quỹ đạo Lawnmower, EKF2/PID và chế độ hạ cánh (`force_disarm` / `auto_land`).
  - `drone_precision_landing/aruco_detector.py`: Lớp detector đa tỷ lệ (OpenCV RArUco + interface chuẩn bị cho ArUco Nano C++/pybind11).
  - `drone_precision_landing/vision_node.py`: Node thị giác ước lượng 6-DoF & độ cao $Z$ qua `solvePnP`.
  - `drone_precision_landing/landmark_map_node.py`: Node lưu bản đồ mốc Local NED $(X_i, Y_i)$ và lọc trung bình trượt.
  - `drone_precision_landing/mission_state_machine.py`: Node điều khiển `Takeoff -> Lawnmower Grid Search -> Approach/Landing` lần lượt qua ID 1–4.

## Hướng dẫn chạy nhanh (Ubuntu 24.04)

```bash
chmod +x scripts/setup_ubuntu_env.sh scripts/run_sim.sh
./scripts/setup_ubuntu_env.sh
./scripts/run_sim.sh
```

## Benchmark & Tạo biểu đồ / Báo cáo

Dữ liệu bay thử và ảnh chụp cấu hình được tự động lưu vào `benchmark_logs/<run_id>/` (gồm `config_snapshot.yaml`, `timeseries.csv`, `summary_pads.csv`, `summary.json`).

Để tạo 4 biểu đồ PNG (`plots/`), bảng tổng hợp (`benchmark_summary_table.{md,csv}`) và báo cáo Word/PDF:

```bash
# Tạo báo cáo cho lượt chạy mới nhất
python3 scripts/generate_benchmark_report.py --latest

# Hoặc chỉ định cụ thể / so sánh nhiều lượt chạy
python3 scripts/generate_benchmark_report.py --runs benchmark_logs/<run1> benchmark_logs/<run2>
```

## Chạy trên phần cứng thật

- Cấu hình PID & an toàn cho phần cứng thật (`F450 + Pixhawk 6C + Raspberry Pi 5 + Pi Camera V2`): `ros2_ws/src/drone_precision_landing/config/mission_params_real.yaml` (kích hoạt qua `use_real:=true` trong `mission.launch.py`).
- Hướng dẫn đấu nối, tham số Pixhawk và quy trình bay thử 4 bước: xem [`REAL_HARDWARE_BRINGUP.md`](REAL_HARDWARE_BRINGUP.md).

