#!/usr/bin/env bash
# Launch the PiPER chess world into the existing VNC display (:1).
# Ensures a single Kit instance and prefers local (/tmp) asset cache.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORLD_SCRIPT="${ROOT}/worlds/build_world.py"
LOCAL_ROOT="${PIPER_CHESS_LOCAL_ROOT:-/tmp/piper_chess_runtime}"

export DISPLAY="${DISPLAY:-:1}"
export ACCEPT_EULA="${ACCEPT_EULA:-Y}"
export PRIVACY_CONSENT="${PRIVACY_CONSENT:-Y}"
export OMNI_KIT_ALLOW_ROOT=1
export OMNI_KIT_ACCEPT_EULA=YES
export OMNI_SERVER="${OMNI_SERVER:-https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1}"
export VGL_DISPLAY="${VGL_DISPLAY:-egl}"
export NVIDIA_DRIVER_CAPABILITIES="${NVIDIA_DRIVER_CAPABILITIES:-all,graphics,utility,compute,display,video}"

# Required for isaacsim.ros2.bridge (python.sh does not source setup_ros_env.sh).
# shellcheck source=/dev/null
source "${ROOT}/scripts/setup_isaac_ros_env.sh"

chmod a+rw /dev/dri/card* /dev/dri/renderD* 2>/dev/null || true
if [[ ! -e /dev/dri/renderD128 && -e /dev/dri/renderD130 ]]; then
  ln -sf /dev/dri/renderD130 /dev/dri/renderD128 || true
fi

echo "Stopping any previous Isaac Kit python processes..."
mapfile -t KIT_PIDS < <(pgrep -f '/isaac-sim/kit/python/bin/python3' || true)
if ((${#KIT_PIDS[@]})); then
  echo "Killing: ${KIT_PIDS[*]}"
  kill -9 "${KIT_PIDS[@]}" 2>/dev/null || true
fi
sleep 2

# Cache assets + script on local disk (mooseFS /workspace is too slow for Kit mesh IO)
echo "Syncing project to local cache: $LOCAL_ROOT"
mkdir -p "$LOCAL_ROOT"
if [[ -d "$LOCAL_ROOT/assets/piper" && -f "$LOCAL_ROOT/worlds/build_world.py" ]]; then
  # Fast path: refresh code (keep cached assets)
  mkdir -p "$LOCAL_ROOT"/{common,control,worlds,scripts}
  cp -a "$ROOT/common/." "$LOCAL_ROOT/common/"
  cp -a "$ROOT/control/." "$LOCAL_ROOT/control/"
  cp -f "$ROOT/worlds/build_world.py" "$LOCAL_ROOT/worlds/build_world.py"
  cp -f "$ROOT"/scripts/*.sh "$LOCAL_ROOT/scripts/" 2>/dev/null || true
else
  if command -v rsync >/dev/null 2>&1; then
    rsync -a "$ROOT/" "$LOCAL_ROOT/"
  else
    rm -rf "$LOCAL_ROOT"
    cp -a "$ROOT" "$LOCAL_ROOT"
  fi
fi
WORLD_SCRIPT="${LOCAL_ROOT}/worlds/build_world.py"
export PIPER_CHESS_ROOT="$LOCAL_ROOT"
export PYTHONPATH="${LOCAL_ROOT}${PYTHONPATH:+:$PYTHONPATH}"

LOG="/tmp/piper_chess_world.log"
rm -f "$LOG"

echo "Launching PiPER chess world on DISPLAY=$DISPLAY"
echo "Script: $WORLD_SCRIPT"
echo "Log: $LOG"

nohup vglrun /isaac-sim/python.sh "$WORLD_SCRIPT" "$@" >"$LOG" 2>&1 &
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
