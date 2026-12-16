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
if [[ -f "${PX4_DIR}/build/px4_sitl_default/rootfs/gz_env.sh" ]]; then
    source "${PX4_DIR}/build/px4_sitl_default/rootfs/gz_env.sh"
fi
set -u

# Isolate ROS 2 Python nodes from ~/.local packages (e.g. numpy 2.x breaking cv_bridge)
export PYTHONNOUSERSITE=1

# Make custom Gazebo models & worlds discoverable by Gazebo Harmonic
export GZ_SIM_RESOURCE_PATH="${REPO_DIR}/gazebo/models:${REPO_DIR}/gazebo/worlds:${GZ_SIM_RESOURCE_PATH:-}"
# Ensure PX4 v1.16 px4-rc.gzsim spawns the project's custom x500_mono_cam_down model
export PX4_GZ_MODELS="${REPO_DIR}/gazebo/models"

cd "${REPO_DIR}"

cleanup() {
    echo "Stopping background simulation processes..."
    kill $(jobs -p) 2>/dev/null || true
}
trap cleanup EXIT INT TERM

pkill -9 -f "px4|gz sim|MicroXRCEAgent" 2>/dev/null || true
sleep 1

if [[ "${SKIP_SPAWN:-0}" != "1" ]]; then
    echo "[0/5] Generating random 8-pad + obstacle arena (set ARENA_SEED=<n> to reproduce, SKIP_SPAWN=1 to keep)..."
    SPAWN_ARGS=(--num-pads "${NUM_PADS:-8}" --num-obstacles "${NUM_OBSTACLES:-6}" --arena-size "${ARENA_SIZE:-14.0}")
    if [[ -n "${ARENA_SEED:-}" ]]; then
        SPAWN_ARGS+=(--seed "${ARENA_SEED}")
    fi
    python3 "${REPO_DIR}/scripts/spawn_arena.py" "${SPAWN_ARGS[@]}"
fi

echo "[1/5] Starting MicroXRCEAgent (UDP port 8888)..."
MicroXRCEAgent udp4 -p 8888 &
sleep 1

echo "[2/5] Starting Gazebo Harmonic (landing_arena.sdf)..."
gz sim -r "${WORLD_SDF:-${REPO_DIR}/gazebo/worlds/landing_arena.sdf}" &
sleep 4

echo "[3/5] Starting PX4 SITL (x500_mono_cam_down in standalone Gazebo)..."
pushd "${PX4_DIR}/build/px4_sitl_default/rootfs" > /dev/null
PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4010 PX4_SIM_MODEL=gz_x500_mono_cam_down PX4_GZ_WORLD=landing_arena \
    "${PX4_DIR}/build/px4_sitl_default/bin/px4" -d &
popd > /dev/null

echo "Waiting 6s for PX4 SITL & EKF2 to initialize..."
sleep 6

# Allow SITL offboard arming without an attached QGroundControl & cap flight speeds for gentle flying
if [[ -x "${PX4_DIR}/build/px4_sitl_default/bin/px4-param" ]]; then
    (cd "${PX4_DIR}/build/px4_sitl_default/rootfs" && {
        "${PX4_DIR}/build/px4_sitl_default/bin/px4-param" set NAV_DLL_ACT 0
        "${PX4_DIR}/build/px4_sitl_default/bin/px4-param" set MPC_XY_VEL_MAX 1.2
        "${PX4_DIR}/build/px4_sitl_default/bin/px4-param" set MPC_XY_CRUISE 0.9
        "${PX4_DIR}/build/px4_sitl_default/bin/px4-param" set MPC_Z_VEL_MAX_UP 0.8
        "${PX4_DIR}/build/px4_sitl_default/bin/px4-param" set MPC_Z_VEL_MAX_DN 0.5
        "${PX4_DIR}/build/px4_sitl_default/bin/px4-param" set MPC_LAND_SPEED 0.35
        "${PX4_DIR}/build/px4_sitl_default/bin/px4-param" set MPC_ACC_HOR 1.5
        "${PX4_DIR}/build/px4_sitl_default/bin/px4-param" set MPC_ACC_HOR_MAX 2.0
    } >/dev/null 2>&1 || true)
fi

# Source ROS 2 only for ROS 2 nodes so its vendored gz libs do not shadow system gz-transport13 used by PX4/gz CLI
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source "${REPO_DIR}/ros2_ws/install/setup.bash"
set -u

echo "[4/5] Starting ros_gz_bridge (camera image + camera_info)..."
ros2 launch drone_precision_landing sim_bridge.launch.py &
sleep 2

echo "[5/5] Starting mission nodes (vision + landmark_map + mission_state_machine)..."
ros2 launch drone_precision_landing mission.launch.py
