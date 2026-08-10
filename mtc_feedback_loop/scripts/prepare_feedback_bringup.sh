#!/usr/bin/env bash
# Prepare / verify the MTC ↔ Isaac feedback workflow stack (guidelines §1).
# Does not edit MTC code. Prints a checklist; starts nothing that is already healthy.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
WS="${MULTI_ARM_WS:-/workspace/project/ros2-workspaces/multi_arm_ws}"
LOGS="${MTC_FEEDBACK_LOGS:-${ROOT}/mtc_feedback_loop/isaac_feedback_logs}"
CTRL="${ROOT}/mtc_feedback_loop/scripts/iteration_control.py"
WORLD_LOG="${PIPER_CHESS_WORLD_LOG:-/tmp/piper_chess_world.log}"

ok() { printf '  [OK] %s\n' "$*"; }
bad() { printf '  [!!] %s\n' "$*"; }
info() { printf '  --  %s\n' "$*"; }

echo "=== MTC feedback bring-up check ==="
echo "ROOT=$ROOT"

mkdir -p "${LOGS}/_control"

# --- T0 Isaac ---
echo
echo "T0 Isaac (PhysX + OmniGraph + FeedbackRecorder)"
if pgrep -f '/tmp/piper_chess_runtime/piper_chess_world\.py' >/dev/null 2>&1 \
  || pgrep -f 'piper_chess_world\.py --ros' >/dev/null 2>&1; then
  ok "piper_chess_world process running"
else
  bad "Isaac not running — start with:"
  info "${ROOT}/scripts/launch_world.sh --ros --physics"
  info "(headless OK here if no VNC: add --headless; leave PIPER_CHESS_HEADLESS_EXIT unset)"
fi

if [[ -f "$WORLD_LOG" ]] && grep -q 'Ready for topic_based_ros2_control' "$WORLD_LOG"; then
  ok "log shows Ready for topic_based_ros2_control"
else
  bad "Missing Ready line in $WORLD_LOG — wait or relaunch T0"
fi

if [[ -f "$WORLD_LOG" ]] && grep -q 'Fixed-base ArticulationRootAPI at .*/Physics/root_joint' "$WORLD_LOG"; then
  ok "single fixed-base ArticulationRoot on Physics/root_joint"
elif [[ -f "$WORLD_LOG" ]] && grep -q 'WARNING: expected 1 ArticulationRootAPI' "$WORLD_LOG"; then
  bad "dual/missing ArticulationRoot — check ensure_physx_articulation()"
else
  info "ArticulationRoot line not found yet (still starting?)"
fi

if [[ -f "$WORLD_LOG" ]] && grep -q 'Chess PhysX: .*32 dynamic pieces' "$WORLD_LOG"; then
  ok "chess board/pieces have PhysX properties"
fi

if [[ -f "$WORLD_LOG" ]] && grep -q 'FeedbackRecorder watching' "$WORLD_LOG"; then
  ok "FeedbackRecorder watching ${LOGS}/_control/active_iteration.json"
else
  bad "FeedbackRecorder not watching control file"
fi

# --- ROS ---
echo
echo "ROS 2 (T1 isaac_control, T2 move_group_isaac)"
if [[ -f /opt/ros/humble/setup.bash ]]; then
  set +u
  # shellcheck source=/dev/null
  source /opt/ros/humble/setup.bash
  set -u
  ok "sourced /opt/ros/humble/setup.bash"
else
  bad "/opt/ros/humble/setup.bash missing — install ROS Humble before T1/T2/MTC"
fi

if [[ -f "${WS}/install/setup.bash" ]]; then
  set +u
  # shellcheck source=/dev/null
  source "${WS}/install/setup.bash"
  set -u
  ok "multi_arm_ws install present: $WS"
else
  bad "Build workspace: cd $WS && colcon build --symlink-install"
fi

if [[ -d "${WS}/install/piper_mtc" && -d "${WS}/install/multi_arm_bringup" ]]; then
  ok "piper_mtc + multi_arm_bringup installed"
else
  bad "piper_mtc / multi_arm_bringup not in install/"
fi

if command -v ros2 >/dev/null 2>&1; then
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  if ros2 topic list 2>/dev/null | grep -q isaac_joint_states; then
    ok "/isaac_joint_states visible (bridge up)"
  else
    info "/isaac_joint_states not listed yet — start T1 after T0 Ready"
  fi
  if ros2 control list_controllers 2>/dev/null | grep -q joint_trajectory_controller; then
    ok "joint_trajectory_controller active (T1)"
  else
    info "T1 not up — ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=isaac_control"
  fi
  if ros2 node list 2>/dev/null | grep -q move_group; then
    ok "move_group node up (T2)"
  else
    info "T2 not up — ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=move_group_isaac"
  fi
else
  info "ros2 CLI unavailable until Humble is installed"
fi

# --- Feedback control channel ---
echo
echo "Feedback control"
python3 "$CTRL" status || true

echo
echo "=== Next steps (guidelines §1 / §6) ==="
cat <<EOF
  # T0 (if needed)
  ${ROOT}/scripts/launch_world.sh --ros --physics [--headless]
  tail -f ${WORLD_LOG}

  # Shared env each shell
  source /opt/ros/humble/setup.bash
  source ${WS}/install/setup.bash
  export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp

  # T1 then T2
  ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=isaac_control
  ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=move_group_isaac

  # One agent iteration
  TASK=pick TARGET_SQUARE=d2 \\
    ${ROOT}/mtc_feedback_loop/scripts/run_mtc_iteration.sh
  cat ${LOGS}/latest/08_verdict.json
EOF
