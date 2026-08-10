#!/usr/bin/env bash
# One MTC execution iteration with Isaac feedback logging.
# Prerequisites: T0 Isaac ready, T1 isaac_control, T4 move_group_isaac already running.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
WS="${MULTI_ARM_WS:-/workspace/project/ros2-workspaces/multi_arm_ws}"
CTRL="${ROOT}/mtc_feedback_loop/scripts/iteration_control.py"
export MTC_FEEDBACK_LOGS="${MTC_FEEDBACK_LOGS:-${ROOT}/mtc_feedback_loop/isaac_feedback_logs}"
export PIPER_CHESS_ROOT="${PIPER_CHESS_ROOT:-$ROOT}"

TASK="${TASK:-pick}"            # pick | pick_place
TARGET="${TARGET_SQUARE:-d2}"
PLACE="${PLACE_SQUARE:-d3}"
EXECUTE="${EXECUTE:-true}"      # true = plan+execute in one launch

source /opt/ros/humble/setup.bash
source "${WS}/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

echo "=== start feedback iteration (task=${TASK} target=${TARGET}) ==="
ITER_OUT="$("$CTRL" start --task "$TASK" --target-square "$TARGET" --place-square "$PLACE")"
echo "$ITER_OUT"
ITER_ID="$(echo "$ITER_OUT" | head -n1)"
ITER_DIR="${ROOT}/mtc_feedback_loop/isaac_feedback_logs/${ITER_ID}"

# Give Isaac a moment to ack + write start snapshot.
sleep 2

MODE="mtc"
if [[ "$TASK" == "pick_place" ]]; then
  MODE="mtc_pick_place"
fi

MTC_LOG="$(mktemp /tmp/mtc_iter_XXXXXX.log)"
set +e
ros2 launch multi_arm_bringup robot.launch.py \
  robot:=piper_gripper \
  mode:="${MODE}" \
  use_isaac:=true \
  execute:="${EXECUTE}" \
  2>&1 | tee "$MTC_LOG"
MTC_RC=${PIPESTATUS[0]}
set -e

PLAN_OK=false
EXEC_OK=false
if grep -qE 'Planning succeeded|solutions found|Found solution|planning succeeded' "$MTC_LOG"; then
  PLAN_OK=true
fi
if grep -qiE 'Planning failed|InitStageException|No solution' "$MTC_LOG"; then
  PLAN_OK=false
fi
if grep -qE 'MTC solution executed successfully|Execution succeeded' "$MTC_LOG"; then
  EXEC_OK=true
  PLAN_OK=true
fi
if grep -qiE 'Execution failed|ExecuteTaskSolution.*abort|rejected' "$MTC_LOG"; then
  EXEC_OK=false
fi

EXCERPT="$(grep -E 'Planning failed|explainFailure|MTC solution|Execution |InitStage|ERROR|WARN' "$MTC_LOG" | tail -n 40 | sed 's/"/'"'"'/g')"

echo "=== stop feedback iteration plan_ok=${PLAN_OK} execute_ok=${EXEC_OK} ==="
"$CTRL" stop \
  --plan-ok "$PLAN_OK" \
  --execute-ok "$EXEC_OK" \
  --mtc-log-excerpt "$EXCERPT" \
  --notes "mtc_launch_rc=${MTC_RC} log=${MTC_LOG}"

echo "=== iteration artifacts ==="
echo "dir:     ${ITER_DIR}"
echo "verdict: ${ITER_DIR}/08_verdict.json"
echo "mtc_log: ${MTC_LOG}"
cat "${ITER_DIR}/08_verdict.json" 2>/dev/null || true
