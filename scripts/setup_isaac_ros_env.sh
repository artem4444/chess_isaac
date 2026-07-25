#!/usr/bin/env bash
# Source before launching Isaac via python.sh so isaacsim.ros2.bridge can load.
# python.sh does NOT call setup_ros_env.sh (only isaac-sim.sh does).
#
# Default ROS_DISTRO=humble to match multi_arm_ws / topic_based_ros2_control.
# Override with PIPER_ROS_DISTRO=jazzy if needed (Ubuntu 24.04 system ROS).
set -euo pipefail

ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-/isaac-sim}"
BRIDGE_EXT="${ISAAC_SIM_ROOT}/exts/isaacsim.ros2.bridge"

if [[ ! -d "$BRIDGE_EXT" ]]; then
  echo "ERROR: ROS2 bridge extension not found at $BRIDGE_EXT" >&2
  return 1 2>/dev/null || exit 1
fi

# Prefer explicit override; else keep existing ROS_DISTRO; else humble (workspace).
if [[ -n "${PIPER_ROS_DISTRO:-}" ]]; then
  export ROS_DISTRO="$PIPER_ROS_DISTRO"
elif [[ -z "${ROS_DISTRO:-}" ]]; then
  export ROS_DISTRO=humble
fi

LIB_DIR="${BRIDGE_EXT}/${ROS_DISTRO}/lib"
if [[ ! -d "$LIB_DIR" ]]; then
  echo "ERROR: Internal ROS libs missing: $LIB_DIR" >&2
  echo "  Set PIPER_ROS_DISTRO=jazzy or humble to match available bridge libs." >&2
  return 1 2>/dev/null || exit 1
fi

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
# Prepend so internal ament/rmw win over any incomplete host ROS install.
export LD_LIBRARY_PATH="${LIB_DIR}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

# Avoid mixing a host /opt/ros Python stack into Isaac's Python 3.11 process.
# DDS topic I/O still works from an external ROS terminal that sources its own setup.
if [[ -n "${AMENT_PREFIX_PATH:-}" ]]; then
  echo "WARNING: AMENT_PREFIX_PATH is set; Isaac should use internal bridge libs only." >&2
  echo "         Unset host ROS in this shell if the bridge fails to load." >&2
fi

echo "Isaac ROS2 env: ROS_DISTRO=$ROS_DISTRO RMW=$RMW_IMPLEMENTATION"
echo "  LD_LIBRARY_PATH includes $LIB_DIR"
