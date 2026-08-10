#!/usr/bin/env bash
# Launch the PiPER chess world into the existing VNC display (:1).
# Isaac Sim 6.0.1 + VirtualGL EGL. PhysX + OmniGraph ROS bridge.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORLD_SCRIPT="${ROOT}/piper_chess_world.py"
LOCAL_ROOT="${PIPER_CHESS_LOCAL_ROOT:-/tmp/piper_chess_runtime}"
ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-/workspace/isaacsim}"

export DISPLAY="${DISPLAY:-:1}"
export ACCEPT_EULA="${ACCEPT_EULA:-Y}"
export PRIVACY_CONSENT="${PRIVACY_CONSENT:-Y}"
export OMNI_KIT_ALLOW_ROOT=1
export OMNI_KIT_ACCEPT_EULA=YES
export OMNI_SERVER="${OMNI_SERVER:-https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.0}"
export VGL_DISPLAY="${VGL_DISPLAY:-egl}"
export NVIDIA_DRIVER_CAPABILITIES="${NVIDIA_DRIVER_CAPABILITIES:-all,graphics,utility,compute,display,video}"
# Match MoveIt stack (Humble); Isaac ships bundled humble rclpy + libs.
export PIPER_ROS_DISTRO="${PIPER_ROS_DISTRO:-humble}"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH

# Root needs the VNC user's X cookie or GLFW cannot create the Isaac window.
if [[ -z "${XAUTHORITY:-}" ]]; then
  if [[ -f /home/ubuntu/.Xauthority ]]; then
    cp -f /home/ubuntu/.Xauthority /root/.Xauthority
    chmod 600 /root/.Xauthority
    export XAUTHORITY=/root/.Xauthority
  elif [[ -f "${HOME}/.Xauthority" ]]; then
    export XAUTHORITY="${HOME}/.Xauthority"
  fi
fi
# Allow local root clients on the VNC display (best-effort).
if command -v xhost >/dev/null 2>&1; then
  DISPLAY="$DISPLAY" XAUTHORITY="${XAUTHORITY:-}" xhost +local:root >/dev/null 2>&1 || true
  DISPLAY="$DISPLAY" XAUTHORITY="${XAUTHORITY:-}" xhost +SI:localuser:root >/dev/null 2>&1 || true
fi

# shellcheck source=/dev/null
source "${ROOT}/scripts/setup_isaac_ros_env.sh"

chmod a+rw /dev/dri/card* /dev/dri/renderD* 2>/dev/null || true
if [[ ! -e /dev/dri/renderD128 && -e /dev/dri/renderD130 ]]; then
  ln -sf /dev/dri/renderD130 /dev/dri/renderD128 || true
fi

echo "Stopping any previous Isaac Kit processes..."
mapfile -t KIT_PIDS < <(
  pgrep -f '/workspace/isaacsim/kit/kit ' || true
  pgrep -f '/workspace/isaacsim/kit/python/bin/python3 .*/piper_chess_world\\.py' || true
  pgrep -f '/tmp/piper_chess_runtime/piper_chess_world\\.py' || true
  pgrep -f '/workspace/isaacsim/isaac-sim\\.sh' || true
)
# Unique PIDs, never kill self/parent
declare -A SEEN=()
KILL_LIST=()
for pid in "${KIT_PIDS[@]}"; do
  [[ -z "$pid" ]] && continue
  [[ "$pid" == "$$" || "$pid" == "$PPID" ]] && continue
  [[ -n "${SEEN[$pid]:-}" ]] && continue
  SEEN[$pid]=1
  KILL_LIST+=("$pid")
done
if ((${#KILL_LIST[@]})); then
  echo "Killing: ${KILL_LIST[*]}"
  kill -9 "${KILL_LIST[@]}" 2>/dev/null || true
fi
sleep 2

echo "Syncing project to local cache: $LOCAL_ROOT"
mkdir -p "$LOCAL_ROOT"
if [[ -d "$LOCAL_ROOT/assets/piper" && -f "$LOCAL_ROOT/piper_chess_world.py" ]]; then
  mkdir -p "$LOCAL_ROOT"/{scripts,mtc_feedback_loop}
  cp -f "$ROOT/piper_chess_world.py" "$LOCAL_ROOT/piper_chess_world.py"
  cp -f "$ROOT"/scripts/*.sh "$LOCAL_ROOT/scripts/" 2>/dev/null || true
  # Keep runtime assets matched to this slim tree (URDF/STL + piece USDs).
  if command -v rsync >/dev/null 2>&1; then
    mkdir -p "$LOCAL_ROOT/assets"
    rsync -a --delete "$ROOT/assets/" "$LOCAL_ROOT/assets/"
  else
    rm -rf "$LOCAL_ROOT/assets"
    cp -a "$ROOT/assets" "$LOCAL_ROOT/assets"
  fi
  # Guidelines + scripts always; keep existing iter logs in the runtime cache.
  mkdir -p "$LOCAL_ROOT/mtc_feedback_loop"/{guidelines,scripts,isaac_feedback_logs/_control}
  cp -a "$ROOT/mtc_feedback_loop/guidelines/." "$LOCAL_ROOT/mtc_feedback_loop/guidelines/"
  cp -a "$ROOT/mtc_feedback_loop/scripts/." "$LOCAL_ROOT/mtc_feedback_loop/scripts/"
  cp -f "$ROOT/mtc_feedback_loop/isaac_feedback_logs/README.md" \
    "$LOCAL_ROOT/mtc_feedback_loop/isaac_feedback_logs/README.md" 2>/dev/null || true
else
  if command -v rsync >/dev/null 2>&1; then
    rsync -a --exclude '.git' --exclude '__pycache__' "$ROOT/" "$LOCAL_ROOT/"
  else
    rm -rf "$LOCAL_ROOT"
    mkdir -p "$LOCAL_ROOT"
    cp -a "$ROOT/." "$LOCAL_ROOT/"
    rm -rf "$LOCAL_ROOT/.git"
  fi
fi
WORLD_SCRIPT="${LOCAL_ROOT}/piper_chess_world.py"
export PIPER_CHESS_ROOT="$LOCAL_ROOT"
export PYTHONPATH="${LOCAL_ROOT}${PYTHONPATH:+:$PYTHONPATH}"
# Persist MTC feedback where the agent reads it (not only under /tmp runtime cache).
export MTC_FEEDBACK_LOGS="${MTC_FEEDBACK_LOGS:-${ROOT}/mtc_feedback_loop/isaac_feedback_logs}"
mkdir -p "${MTC_FEEDBACK_LOGS}/_control"

LOG="/tmp/piper_chess_world.log"
rm -f "$LOG"

echo "Launching PiPER chess world on DISPLAY=$DISPLAY"
echo "Isaac: $ISAAC_SIM_ROOT"
echo "Script: $WORLD_SCRIPT"
echo "Log: $LOG"
echo "Args: $*"

# VirtualGL is preferred on VNC; fall back to direct python.sh when vglrun is absent.
if command -v vglrun >/dev/null 2>&1; then
  LAUNCH_CMD=(vglrun -d egl "${ISAAC_SIM_ROOT}/python.sh" "$WORLD_SCRIPT" "$@")
  echo "Launcher: vglrun -d egl"
else
  LAUNCH_CMD=("${ISAAC_SIM_ROOT}/python.sh" "$WORLD_SCRIPT" "$@")
  echo "WARNING: vglrun not found — launching without VirtualGL"
fi

nohup "${LAUNCH_CMD[@]}" >"$LOG" 2>&1 &
PID=$!
echo "PID $PID"
sleep 8
if ! kill -0 "$PID" 2>/dev/null; then
  echo "Process exited early — last log lines:"
  tail -n 80 "$LOG" || true
  exit 1
fi
echo "---- log ----"
tail -n 40 "$LOG" || true
echo "----"
echo "Follow with: tail -f $LOG"
