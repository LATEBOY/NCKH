#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# Setup script for Drone NCKH - Giai đoạn A
# Target: Ubuntu 24.04 (ROS 2 Jazzy + Gazebo Harmonic + PX4 v1.15 + uXRCE-DDS)
# Also supports Ubuntu 22.04 (ROS 2 Humble)
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
DEPS_DIR="${HOME}/drone_sim_deps"
PX4_DIR="${HOME}/PX4-Autopilot"

source /etc/os-release
if [[ "${VERSION_ID}" == "24.04" ]]; then
    ROS_DISTRO="jazzy"
    GZ_BRIDGE_PKGS="ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-image ros-jazzy-ros-gz-sim"
elif [[ "${VERSION_ID}" == "22.04" ]]; then
    ROS_DISTRO="humble"
    GZ_BRIDGE_PKGS="ros-humble-ros-gzharmonic-bridge ros-humble-ros-gzharmonic-image"
else
    echo "[ERROR] Unsupported Ubuntu version: ${VERSION_ID}. Please use Ubuntu 24.04 or 22.04."
    exit 1
fi

echo "=== [1/6] Installing base dependencies ==="
sudo apt-get update
sudo apt-get install -y \
    curl gnupg lsb-release git cmake build-essential \
    python3-pip python3-venv python3-opencv python3-numpy python3-yaml

echo "=== [2/6] Installing ROS 2 ${ROS_DISTRO} ==="
if [[ ! -f /etc/apt/sources.list.d/ros2.list ]]; then
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
        http://packages.ros.org/ros2/ubuntu ${UBUNTU_CODENAME} main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
fi
sudo apt-get update
sudo apt-get install -y \
    "ros-${ROS_DISTRO}-ros-base" \
    "ros-${ROS_DISTRO}-cv-bridge" \
    "ros-${ROS_DISTRO}-image-transport" \
    ${GZ_BRIDGE_PKGS} \
    python3-colcon-common-extensions \
    python3-rosdep

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init || true
fi
rosdep update

echo "=== [3/6] Building Micro-XRCE-DDS-Agent ==="
mkdir -p "${DEPS_DIR}"
if [[ ! -d "${DEPS_DIR}/Micro-XRCE-DDS-Agent" ]]; then
    git clone --depth 1 -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "${DEPS_DIR}/Micro-XRCE-DDS-Agent"
fi
mkdir -p "${DEPS_DIR}/Micro-XRCE-DDS-Agent/build"
cmake -S "${DEPS_DIR}/Micro-XRCE-DDS-Agent" -B "${DEPS_DIR}/Micro-XRCE-DDS-Agent/build"
cmake --build "${DEPS_DIR}/Micro-XRCE-DDS-Agent/build" -j"$(nproc)"
sudo cmake --install "${DEPS_DIR}/Micro-XRCE-DDS-Agent/build"
sudo ldconfig

echo "=== [4/6] Cloning & building PX4-Autopilot (release/1.15) ==="
if [[ ! -d "${PX4_DIR}" ]]; then
    git clone --recursive -b release/1.15 https://github.com/PX4/PX4-Autopilot.git "${PX4_DIR}"
fi
if [[ "${VERSION_ID}" == "24.04" ]]; then
    PIP_BREAK_SYSTEM_PACKAGES=1 bash "${PX4_DIR}/Tools/setup/ubuntu.sh" --no-nuttx --no-sim-tools
    sudo apt-get install -y \
        bc dmidecode gstreamer1.0-plugins-bad gstreamer1.0-plugins-base \
        gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly gstreamer1.0-libav \
        libeigen3-dev libgstreamer-plugins-base1.0-dev libimage-exiftool-perl \
        libopencv-dev libxml2-utils protobuf-compiler
else
    bash "${PX4_DIR}/Tools/setup/ubuntu.sh" --no-nuttx
fi

set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u
DONT_RUN=1 make -C "${PX4_DIR}" px4_sitl

echo "=== [5/6] Generating RArUco landing pad textures (ID 1-4) ==="
python3 "${REPO_DIR}/scripts/generate_raruco_pads.py"

echo "=== [6/6] Cloning px4_msgs & building ROS 2 workspace ==="
mkdir -p "${REPO_DIR}/ros2_ws/src"
if [[ ! -d "${REPO_DIR}/ros2_ws/src/px4_msgs" ]]; then
    git clone --depth 1 -b release/1.15 https://github.com/PX4/px4_msgs.git "${REPO_DIR}/ros2_ws/src/px4_msgs"
fi

set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u
cd "${REPO_DIR}/ros2_ws"
colcon build --symlink-install --packages-select px4_msgs drone_precision_landing

echo ""
echo "=================================================================="
echo "Setup complete! Next, run the simulation with:"
echo "  bash ${REPO_DIR}/scripts/run_sim.sh"
echo "=================================================================="
