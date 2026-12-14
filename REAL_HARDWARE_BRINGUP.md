# 🚁 Hướng dẫn Bringup Phần Cứng Thật (F450 + Pixhawk 6C + Raspberry Pi 5 + Pi Camera V2)

> Tài liệu này tổng hợp cấu hình thực tế và quy trình 4 bước để đưa bộ điều khiển PID vòng ngoài từ SITL lên drone thật (không có LiDAR/rangefinder).

---

## 1. Cấu trúc 2 tầng điều khiển
- **Vòng trong (Pixhawk 6C / PX4):** Giữ thăng bằng, góc nghiêng, tốc độ góc và giữ độ cao (EKF2 + Baro + GPS M10). Không can thiệp từ Pi 5.
- **Vòng ngoài (Raspberry Pi 5 / ROS 2):** `mission_state_machine` xuất lệnh vận tốc ngang $(v_x, v_y)$ và $v_z$ qua `uXRCE-DDS` vào `TrajectorySetpoint`. Cấu hình riêng nằm tại [mission_params_real.yaml](file:///media/lateboy/PHUC/DRONE_NCKH/ros2_ws/src/drone_precision_landing/config/mission_params_real.yaml).

---

## 2. Tham số PX4 khuyến nghị trên Pixhawk 6C (QGroundControl)
| Tham số PX4 | Giá trị khuyến nghị | Mục đích |
|---|---|---|
| `UXRCE_DDS_CFG` | `TELEM2` (hoặc cổng nối Pi 5) | Bật uXRCE-DDS client trên Pixhawk 6C |
| `SER_TEL2_BAUD` | `921600` | Băng thông đủ cao cho Offboard 20 Hz + Telemetry |
| `COM_RCL_EXCEPT` | `4` (Offboard) | Cho phép Offboard hoạt động khi cần, vẫn giữ RC Kill/Mode switch |
| `MPC_XY_VEL_MAX` | `3.0` m/s (hoặc thấp hơn khi test) | Giới hạn vận tốc ngang an toàn |
| `MPC_LAND_SPEED` | `0.5` m/s | Tốc độ hạ cánh của PX4 `AUTO.LAND` ở pha chạm đất cuối |
| `EKF2_HGT_REF` | `Barometer` (hoặc `GNSS`) | Không có LiDAR, dùng Baro + GPS M10 |

---

## 3. Cấu hình Camera trên Raspberry Pi 5 (`camera_ros`)
Để giảm nhòe chuyển động (motion blur) làm sai số `solvePnP`:
- Khóa màn trập nhanh (**1–2 ms**, tức `1000–2000` µs) khi bay ngoài trời đủ sáng.
- Chạy `camera_ros` ở `640x480`, `30 FPS`, tắt auto-exposure nếu ánh sáng ổn định:
```bash
ros2 run camera_ros camera_node --ros-args \
  -p width:=640 -p height:=480 -p format:=BGR888 \
  -p AeEnable:=false -p ExposureTime:=1500
```
- Nhớ chạy `camera_calibration` trước để lấy đúng ma trận `K` và `D` cho Pi Camera V2.

---

## 4. Quy trình bay thử 4 bước an toàn
1. **Bước 1 — Chống rung & Hiệu chuẩn:**
   - Gắn Pixhawk 6C bằng xốp 3M dày, khóa ren ốc motor/cánh 1045, đặt GPS M10 lên trụ cao.
   - Chạy đầy đủ **Sensors Calibration** (Accel, Gyro, Compass, Level Horizon) sau khi lắp hoàn chỉnh.
2. **Bước 2 — Bay tay kiểm tra vòng trong:**
   - Bay ở chế độ **Position / Stabilized**, kiểm tra nút **Kill Switch** và công tắc chuyển mode trên tay cầm **ELRS**.
   - Đảm bảo drone hover êm, không rít/rung tần số cao trước khi thử Offboard.
3. **Bước 3 — Thử nghiệm Single-Pad Offboard:**
   - Chạy node trên Pi 5 (tự động mở `camera_ros` ở `640x480`, `ExposureTime: 1500` µs + toàn bộ 3 node điều khiển):
     ```bash
     ros2 launch drone_precision_landing mission.launch.py use_real:=true
     ```
   - Phi công cất cánh bằng tay ở **Position mode**, đưa drone lên ~2.5 m phía trên bãi đáp ID 1, sau đó gạt công tắc sang **Offboard**.
   - Drone sẽ tự động bám tâm với PID êm (`kp_xy: 0.45`, `ki_xy: 0.05`, `kd_xy: 0.16`, `max_horiz_vel_mps: 0.35`) và chuyển sang `AUTO.LAND` tại `touchdown_altitude_m: 0.55` m.
4. **Bước 4 — Ghi log & Tinh chỉnh:**
   - Mỗi lần chỉ sửa **1 tham số** trong `mission_params_real.yaml`, bay 2–3 lượt rồi kiểm tra PX4 `.ulog` và `/home/pi/drone_logs/landing_benchmark_real.csv`.
