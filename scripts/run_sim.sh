#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# Helper script to launch PX4 SITL + Gazebo Harmonic + MicroXRCEAgent + ROS 2
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PX4_DIR="${PX4_DIR:-${HOME}/PX4-Autopilot}"

if [[ -d /opt/ros/jazzy ]]; then
    ROS_DISTRO="jazzy"
elif [[ -d /opt/ros/humble ]]; then
    ROS_DISTRO="humble"
else
    echo "[ERROR] ROS 2 not found in /opt/ros. Run scripts/setup_ubuntu_env.sh first."
    exit 1
fi

set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source "${REPO_DIR}/ros2_ws/install/setup.bash"
if [[ -f "${PX4_DIR}/build/px4_sitl_default/rootfs/gz_env.sh" ]]; then
    source "${PX4_DIR}/build/px4_sitl_default/rootfs/gz_env.sh"
fi
set -u

# Make custom Gazebo models & worlds discoverable by Gazebo Harmonic
export GZ_SIM_RESOURCE_PATH="${REPO_DIR}/gazebo/models:${REPO_DIR}/gazebo/worlds:${GZ_SIM_RESOURCE_PATH:-}"

cleanup() {
    echo "Stopping background simulation processes..."
    kill $(jobs -p) 2>/dev/null || true
}
trap cleanup EXIT INT TERM

pkill -9 -f "px4|gz sim|MicroXRCEAgent" 2>/dev/null || true
sleep 1

echo "[1/5] Starting MicroXRCEAgent (UDP port 8888)..."
MicroXRCEAgent udp4 -p 8888 &
sleep 1

echo "[2/5] Starting Gazebo Harmonic (landing_arena.sdf)..."
gz sim -r "${WORLD_SDF:-${REPO_DIR}/gazebo/worlds/landing_arena.sdf}" &
sleep 4

echo "[3/5] Starting PX4 SITL (x500_mono_cam_down in standalone Gazebo)..."
pushd "${PX4_DIR}/build/px4_sitl_default/rootfs" > /dev/null
PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4010 PX4_SIM_MODEL=gz_x500_mono_cam_down PX4_GZ_WORLD=landing_arena \
    "${PX4_DIR}/build/px4_sitl_default/bin/px4" &
popd > /dev/null

echo "Waiting 6s for PX4 SITL & EKF2 to initialize..."
sleep 6

echo "[4/5] Starting ros_gz_bridge (camera image + camera_info)..."
ros2 launch drone_precision_landing sim_bridge.launch.py &
sleep 2

echo "[5/5] Starting mission nodes (vision + landmark_map + mission_state_machine)..."
ros2 launch drone_precision_landing mission.launch.py
