#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PARAMS_FILE="${REPO_DIR}/ros2_ws/src/drone_precision_landing/config/mission_params.yaml"
BASE_WORLD="${REPO_DIR}/gazebo/worlds/landing_arena.sdf"

OUTPUT=$(zenity --forms \
  --title="Drone NCKH — Thiết lập mô phỏng" \
  --text="Chọn trường hợp & thông số trước khi bắt đầu mô phỏng:" \
  --ok-label="Bắt đầu mô phỏng" \
  --cancel-label="Hủy" \
  --add-combo="Trường hợp mô phỏng" --combo-values="Bình thường (4 bãi rõ)|Che một phần Pad 2 (lá/tờ báo)|Che hoàn toàn Pad 2" \
  --add-entry="Nhãn benchmark (config_tag) [nested_a2]" \
  --add-entry="kp_xy [0.55]" \
  --add-entry="kd_xy [0.24]" \
  --add-entry="max_horiz_vel_mps [0.32]" \
  --add-entry="align_tolerance_final_m [0.04]" \
  --add-combo="Chế độ hạ cánh" --combo-values="auto_land|force_disarm" \
  --add-combo="Cửa sổ camera (debug)" --combo-values="true|false" \
  2>/dev/null) || exit 0

IFS='|' read -r SCENARIO TAG KP KD MAX_VEL ALIGN_TOL LAND_MODE DEBUG_WIN <<< "$OUTPUT"

TAG="${TAG:-nested_a2}"
KP="${KP:-0.55}"
KD="${KD:-0.24}"
MAX_VEL="${MAX_VEL:-0.32}"
ALIGN_TOL="${ALIGN_TOL:-0.04}"
SCENARIO="${SCENARIO:-Bình thường (4 bãi rõ)}"
LAND_MODE="${LAND_MODE:-auto_land}"
DEBUG_WIN="${DEBUG_WIN:-true}"

# Cập nhật mission_params.yaml
python3 - <<EOF
import re
from pathlib import Path

p = Path("${PARAMS_FILE}")
text = p.read_text(encoding="utf-8")
replacements = {
    r"(config_tag:\s*).*": r'\g<1>"$TAG"',
    r"(kp_xy:\s*).*": r"\g<1>$KP",
    r"(kd_xy:\s*).*": r"\g<1>$KD",
    r"(max_horiz_vel_mps:\s*).*": r"\g<1>$MAX_VEL",
    r"(align_tolerance_final_m:\s*).*": r"\g<1>$ALIGN_TOL",
    r"(landing_mode:\s*).*": r'\g<1>"$LAND_MODE"',
    r"(show_debug_window:\s*).*": r"\g<1>$DEBUG_WIN",
}
for pat, rep in replacements.items():
    text = re.sub(pat, rep, text)
p.write_text(text, encoding="utf-8")
EOF

# Build lại package ROS 2
(
  cd "${REPO_DIR}/ros2_ws"
  set +u
  source /opt/ros/jazzy/setup.bash 2>/dev/null || source /opt/ros/humble/setup.bash
  set -u
  colcon build --packages-select drone_precision_landing --symlink-install
)

# Chuẩn bị world SDF nếu có vật che khuất
WORLD_SDF="${BASE_WORLD}"
if [[ "${SCENARIO}" != "Bình thường (4 bãi rõ)" ]]; then
  WORLD_SDF="/tmp/landing_arena_occlusion.sdf"
  if [[ "${SCENARIO}" == *"một phần"* ]]; then
    POSE="7.81 2.5 0.02 0 0 0.3"
    SIZE="0.25 0.25 0.005"
    COLOR="0.25 0.45 0.18 1"
  else
    POSE="7.5 2.5 0.02 0 0 0.1"
    SIZE="1.05 1.05 0.005"
    COLOR="0.75 0.72 0.65 1"
  fi
  python3 - <<EOF
from pathlib import Path
sdf = Path("${BASE_WORLD}").read_text(encoding="utf-8")
model = f"""
    <model name="occlusion_object">
      <static>true</static>
      <pose>${POSE}</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>${SIZE}</size></box></geometry>
          <material>
            <ambient>${COLOR}</ambient>
            <diffuse>${COLOR}</diffuse>
          </material>
        </visual>
      </link>
    </model>
  </world>"""
sdf = sdf.replace("  </world>", model)
Path("${WORLD_SDF}").write_text(sdf, encoding="utf-8")
EOF
fi

export WORLD_SDF
if command -v gnome-terminal >/dev/null 2>&1; then
  gnome-terminal -- bash -c "cd '${REPO_DIR}' && WORLD_SDF='${WORLD_SDF}' ./scripts/run_sim.sh; exec bash"
elif command -v x-terminal-emulator >/dev/null 2>&1; then
  x-terminal-emulator -e bash -c "cd '${REPO_DIR}' && WORLD_SDF='${WORLD_SDF}' ./scripts/run_sim.sh; exec bash"
else
  cd "${REPO_DIR}" && WORLD_SDF="${WORLD_SDF}" ./scripts/run_sim.sh
fi
