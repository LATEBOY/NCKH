#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# Helper script to launch PX4 SITL + Gazebo Harmonic + MicroXRCEAgent + ROS 2
# Supports optional wind & camera noise SITL test scenarios via CLI or env vars.
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PX4_DIR="${PX4_DIR:-${HOME}/PX4-Autopilot}"

SIM_SCENARIO="${SIM_SCENARIO:-clean}"
SIM_WIND_XYZ="${SIM_WIND_XYZ:-}"
SIM_WIND_GUST="${SIM_WIND_GUST:-}"
SIM_CAMERA_NOISE="${SIM_CAMERA_NOISE:-}"
SIM_HEADLESS="${SIM_HEADLESS:-0}"
ARENA_SEED="${ARENA_SEED:-}"
SKIP_SPAWN="${SKIP_SPAWN:-0}"

usage() {
    cat <<'EOF'
Usage: scripts/run_sim.sh [OPTIONS]

Options (override SIM_* / ARENA_* env vars):
  --scenario <clean|windy|noisy|stress>  Preset scenario (default: clean)
  --wind "WX WY WZ"                      ENU wind velocity in m/s (e.g. "3.0 1.5 0.0")
  --wind-gust <STDDEV>                   Horizontal wind gust stddev in m/s (e.g. 0.8)
  --camera-noise <STDDEV>                Camera Gaussian noise stddev in [0,1] (e.g. 0.035)
  --seed <INT>                           RNG seed for reproducible 8-pad + obstacle layout
  --skip-spawn                           Keep existing landing_arena.sdf & config/arena_layout.json
  --headless                             Run Gazebo Harmonic server-only (-s)
  -h, --help                             Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --scenario)
            [[ $# -ge 2 ]] || { echo "[ERROR] --scenario requires a value"; exit 1; }
            SIM_SCENARIO="$2"; shift 2 ;;
        --wind)
            [[ $# -ge 2 ]] || { echo "[ERROR] --wind requires \"WX WY WZ\""; exit 1; }
            SIM_WIND_XYZ="$2"; shift 2 ;;
        --wind-gust)
            [[ $# -ge 2 ]] || { echo "[ERROR] --wind-gust requires a number"; exit 1; }
            SIM_WIND_GUST="$2"; shift 2 ;;
        --camera-noise)
            [[ $# -ge 2 ]] || { echo "[ERROR] --camera-noise requires a number"; exit 1; }
            SIM_CAMERA_NOISE="$2"; shift 2 ;;
        --seed)
            [[ $# -ge 2 ]] || { echo "[ERROR] --seed requires an integer"; exit 1; }
            ARENA_SEED="$2"; shift 2 ;;
        --skip-spawn)
            SKIP_SPAWN=1; shift ;;
        --headless)
            SIM_HEADLESS=1; shift ;;
        -h|--help)
            usage; exit 0 ;;
        *)
            echo "[ERROR] Unknown option: $1"; usage; exit 1 ;;
    esac
done

case "${SIM_SCENARIO}" in
    clean)  DEF_WIND="0 0 0";     DEF_GUST="0.0"; DEF_CAM_NOISE="0.0" ;;
    windy)  DEF_WIND="3.0 1.5 0.0"; DEF_GUST="0.8"; DEF_CAM_NOISE="0.0" ;;
    noisy)  DEF_WIND="0 0 0";     DEF_GUST="0.0"; DEF_CAM_NOISE="0.035" ;;
    stress) DEF_WIND="3.5 2.0 0.0"; DEF_GUST="1.0"; DEF_CAM_NOISE="0.035" ;;
    *)
        echo "[ERROR] Invalid SIM_SCENARIO='${SIM_SCENARIO}' (expected: clean|windy|noisy|stress)"
        exit 1 ;;
esac

WIND_XYZ="${SIM_WIND_XYZ:-${DEF_WIND}}"
WIND_GUST="${SIM_WIND_GUST:-${DEF_GUST}}"
CAMERA_NOISE="${SIM_CAMERA_NOISE:-${DEF_CAM_NOISE}}"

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
# If system `gz` (apt gz-harmonic) is absent, source ROS 2 early so vendored gz_tools_vendor
# provides `gz` and libgz-utils2 in non-interactive shells. When system `gz` IS installed, keep
# ROS 2 unsourced until step [4/5] so gz_transport_vendor never shadows system gz-transport13.
ROS_SOURCED=0
if ! command -v gz >/dev/null 2>&1; then
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
    ROS_SOURCED=1
fi
set -u

# Isolate ROS 2 Python nodes from ~/.local packages (e.g. numpy 2.x breaking cv_bridge)
export PYTHONNOUSERSITE=1

BASE_WORLD_SDF="${WORLD_SDF:-${REPO_DIR}/gazebo/worlds/landing_arena.sdf}"
ACTIVE_WORLD_SDF="${BASE_WORLD_SDF}"
ACTIVE_MODELS_DIR="${REPO_DIR}/gazebo/models"
SIM_TMP_DIR=""

# Validate numeric inputs before modifying any files or launching processes
OVERLAY_FLAGS="$(python3 - "${WIND_XYZ}" "${WIND_GUST}" "${CAMERA_NOISE}" <<'PY'
import sys
wind_parts = sys.argv[1].split()
if len(wind_parts) != 3:
    sys.exit("Invalid --wind (expected 3 numbers: 'WX WY WZ')")
wx, wy, wz = (float(v) for v in wind_parts)
gust = float(sys.argv[2])
cam_noise = float(sys.argv[3])
if gust < 0.0 or cam_noise < 0.0 or cam_noise > 1.0:
    sys.exit("Invalid --wind-gust (>=0) or --camera-noise (0..1)")
need_wind = 1 if (abs(wx) > 1e-9 or abs(wy) > 1e-9 or abs(wz) > 1e-9 or gust > 1e-9) else 0
need_cam = 1 if cam_noise > 1e-9 else 0
print(f"NEED_WIND_OVERLAY={need_wind}")
print(f"NEED_CAM_OVERLAY={need_cam}")
PY
)"
eval "${OVERLAY_FLAGS}"

cleanup() {
    echo "Stopping background simulation processes..."
    kill $(jobs -p) 2>/dev/null || true
    if [[ -n "${SIM_TMP_DIR}" && -d "${SIM_TMP_DIR}" ]]; then
        rm -rf "${SIM_TMP_DIR}"
    fi
}
trap cleanup EXIT INT TERM

cd "${REPO_DIR}"

pkill -9 -f "px4|gz sim|MicroXRCEAgent" 2>/dev/null || true
sleep 1

# Generate random 8-pad + obstacle arena BEFORE applying wind SDF overlay so both stay in sync
if [[ "${SKIP_SPAWN}" != "1" ]]; then
    echo "[0/5] Generating random 8-pad + obstacle arena (set --seed / ARENA_SEED=<n> to reproduce, --skip-spawn to keep)..."
    SPAWN_ARGS=(--num-pads "${NUM_PADS:-8}" --num-obstacles "${NUM_OBSTACLES:-6}" --arena-size "${ARENA_SIZE:-14.0}")
    if [[ -n "${ARENA_SEED}" ]]; then
        SPAWN_ARGS+=(--seed "${ARENA_SEED}")
    fi
    python3 "${REPO_DIR}/scripts/spawn_arena.py" "${SPAWN_ARGS[@]}"
fi

if [[ "${NEED_WIND_OVERLAY}" -eq 1 || "${NEED_CAM_OVERLAY}" -eq 1 ]]; then
    SIM_TMP_DIR="$(mktemp -d -t drone_nckh_sim.XXXXXX)"
fi

if [[ "${NEED_WIND_OVERLAY}" -eq 1 ]]; then
    ACTIVE_WORLD_SDF="${SIM_TMP_DIR}/landing_arena.sdf"
    python3 - "${BASE_WORLD_SDF}" "${ACTIVE_WORLD_SDF}" "${WIND_XYZ}" "${WIND_GUST}" <<'PY'
import sys, xml.etree.ElementTree as ET
src, dst, wind_xyz, gust_s = sys.argv[1:5]
gust = float(gust_s)
tree = ET.parse(src)
root = tree.getroot()
world = root.find("world")
if world is None:
    sys.exit("Missing <world> in SDF")
lv = world.find("./wind/linear_velocity")
if lv is None:
    w = ET.SubElement(world, "wind")
    lv = ET.SubElement(w, "linear_velocity")
lv.text = " ".join(wind_xyz.split())
for plugin in world.findall("plugin"):
    if plugin.attrib.get("name") == "gz::sim::systems::WindEffects":
        mag_std = plugin.find("./horizontal/magnitude/noise/stddev")
        dir_std = plugin.find("./horizontal/direction/noise/stddev")
        ver_std = plugin.find("./vertical/noise/stddev")
        if mag_std is not None:
            mag_std.text = f"{gust:.4f}"
        if dir_std is not None:
            dir_std.text = f"{(0.25 if gust > 0.0 else 0.0):.4f}"
        if ver_std is not None:
            ver_std.text = f"{(0.3 * gust):.4f}"
tree.write(dst, encoding="UTF-8", xml_declaration=True)
PY
fi

if [[ "${NEED_CAM_OVERLAY}" -eq 1 ]]; then
    mkdir -p "${SIM_TMP_DIR}/models"
    cp -r "${REPO_DIR}/gazebo/models/x500_mono_cam_down" "${SIM_TMP_DIR}/models/x500_mono_cam_down"
    python3 - "${SIM_TMP_DIR}/models/x500_mono_cam_down/model.sdf" "${CAMERA_NOISE}" <<'PY'
import sys, xml.etree.ElementTree as ET
path, noise_s = sys.argv[1:3]
tree = ET.parse(path)
cam = tree.getroot().find(".//sensor[@type='camera']/camera")
if cam is None:
    sys.exit("Missing <camera> in model.sdf")
stddev = cam.find("./noise/stddev")
if stddev is None:
    noise = ET.SubElement(cam, "noise")
    ET.SubElement(noise, "type").text = "gaussian"
    ET.SubElement(noise, "mean").text = "0.0"
    stddev = ET.SubElement(noise, "stddev")
stddev.text = f"{float(noise_s):.4f}"
tree.write(path, encoding="UTF-8", xml_declaration=True)
PY
    ACTIVE_MODELS_DIR="${SIM_TMP_DIR}/models"
fi

# Make custom Gazebo models & worlds discoverable by Gazebo Harmonic
export GZ_SIM_RESOURCE_PATH="${ACTIVE_MODELS_DIR}:${REPO_DIR}/gazebo/models:${REPO_DIR}/gazebo/worlds:${GZ_SIM_RESOURCE_PATH:-}"
# Ensure PX4 px4-rc.gzsim spawns the project's custom x500_mono_cam_down model
export PX4_GZ_MODELS="${ACTIVE_MODELS_DIR}"

echo "[SIM] scenario=${SIM_SCENARIO} wind=(${WIND_XYZ}) m/s gust=${WIND_GUST} m/s camera_noise=${CAMERA_NOISE} headless=${SIM_HEADLESS} seed=${ARENA_SEED:-random} skip_spawn=${SKIP_SPAWN}"

echo "[1/5] Starting MicroXRCEAgent (UDP port 8888)..."
MicroXRCEAgent udp4 -p 8888 &
sleep 1

GZ_FLAGS=(-r)
if [[ "${SIM_HEADLESS}" == "1" ]]; then
    GZ_FLAGS+=(-s)
fi

GZ_ENV=()
if [[ "${SIM_USE_NVIDIA:-1}" == "1" && -f "/usr/share/glvnd/egl_vendor.d/10_nvidia.json" ]]; then
    GZ_ENV=(
        __NV_PRIME_RENDER_OFFLOAD=1
        __GLX_VENDOR_LIBRARY_NAME=nvidia
        __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
    )
fi

echo "[2/5] Starting Gazebo Harmonic ($(basename "${ACTIVE_WORLD_SDF}"))..."
env "${GZ_ENV[@]}" gz sim "${GZ_FLAGS[@]}" "${ACTIVE_WORLD_SDF}" &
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
if [[ "${ROS_SOURCED}" -eq 0 ]]; then
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
fi
source "${REPO_DIR}/ros2_ws/install/setup.bash"
set -u

echo "[4/5] Starting ros_gz_bridge (camera image + camera_info)..."
ros2 launch drone_precision_landing sim_bridge.launch.py &
sleep 2

echo "[5/5] Starting mission nodes (vision + landmark_map + mission_state_machine)..."
ros2 launch drone_precision_landing mission.launch.py
