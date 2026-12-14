# 🚁 Drone NCKH — Agent Context

> **Đây là file bộ nhớ dự án.** Mỗi khi mở cuộc trò chuyện mới trong folder này,
> hãy đọc file này và `AGENT_MEMORY.md` để nắm bắt ngay toàn bộ bối cảnh dự án.
> Sau mỗi phiên làm việc quan trọng, cập nhật `AGENT_MEMORY.md` với tiến độ mới.

## Hành động bắt buộc khi bắt đầu cuộc trò chuyện mới

1. Đọc `d:\DRONE_NCKH\AGENT_MEMORY.md` để nắm ngữ cảnh đầy đủ
2. Chào người dùng và tóm tắt ngắn gọn trạng thái dự án hiện tại
3. Hỏi họ muốn tiếp tục ở đâu hoặc làm gì tiếp theo

## Skills & Plugins đã cài (tính đến 28/11/2026)

| Skill / Plugin | Nguồn | Mục đích chính |
|---|---|---|
| **Robotics Plugin** | Antigravity Marketplace (official) | MuJoCo sim, motion planning, sim2real, visual servoing |
| **drone-cv-expert** | `curiositech/windags-skills` | MAVLink, PX4, ArduPilot, PID, SLAM, YOLO/Jetson |
| **ros-robotics** | `wzyn20051216/ros-robotics-skill` | ROS 1/2, Nav2, TF, URDF, ros2_control |

## Quy tắc làm việc trong dự án này

- Ngôn ngữ giao tiếp: **Tiếng Việt**
- Workspace: `d:\DRONE_NCKH`
- Khi viết code drone/robotics, luôn ưu tiên dùng các skills đã cài ở trên
- **Phong cách Ponytail (tối giản & tái sử dụng):** Luôn ưu tiên tái sử dụng code, helper, cấu trúc ROS 2 và thư viện sẵn có; viết ít code mới nhất có thể (chỉ viết mới hoặc phức tạp hóa khi thuật toán/yêu cầu bắt buộc)
- Cập nhật `AGENT_MEMORY.md` sau mỗi milestone quan trọng
