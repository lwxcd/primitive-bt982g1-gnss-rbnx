#!/usr/bin/env bash
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
PY="${BT982G1_PYTHON:-/usr/bin/python3}"
rbnx validate "$PKG"
# --ros2 emits the canonical overlay with gnss/msg/GnssStatus from
# capabilities/lib; the runtime imports gnss.msg, so colcon must build it.
rbnx codegen -p "$PKG" --ros2 --python "$PY"
set +u
if [[ -n "${ROS_SETUP:-}" ]]; then
    source "$ROS_SETUP"
elif [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
elif [[ -f /opt/ros/jazzy/setup.bash ]]; then
    source /opt/ros/jazzy/setup.bash
elif [[ -f /opt/ros/humble/setup.bash ]]; then
    source /opt/ros/humble/setup.bash
else
    echo "Source ROS 2 or set ROS_SETUP to its setup.bash" >&2
    exit 1
fi
set -u
cd "$PKG/rbnx-build/codegen/ros2_idl"
CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build --packages-select gnss \
    --cmake-args "-DPython3_EXECUTABLE=$PY" "-DPYTHON_EXECUTABLE=$PY"
mkdir -p "$PKG/rbnx-build/data"
touch "$PKG/rbnx-build/.rbnx-built"
