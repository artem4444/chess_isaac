#!/usr/bin/env bash
# Launch Isaac Sim GUI into the existing VNC display (:1).
set -euo pipefail

ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-/workspace/isaacsim}"

export DISPLAY="${DISPLAY:-:1}"
export ACCEPT_EULA="${ACCEPT_EULA:-Y}"
export PRIVACY_CONSENT="${PRIVACY_CONSENT:-Y}"
export OMNI_KIT_ALLOW_ROOT=1
export OMNI_KIT_ACCEPT_EULA=YES
export OMNI_SERVER="${OMNI_SERVER:-https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.0}"
export VGL_DISPLAY="${VGL_DISPLAY:-egl}"
export NVIDIA_DRIVER_CAPABILITIES="${NVIDIA_DRIVER_CAPABILITIES:-all,graphics,utility,compute,display,video}"

chmod a+rw /dev/dri/card* /dev/dri/renderD* 2>/dev/null || true
if [[ ! -e /dev/dri/renderD128 && -e /dev/dri/renderD130 ]]; then
  ln -sf /dev/dri/renderD130 /dev/dri/renderD128 || true
fi

pkill -f "${ISAAC_SIM_ROOT}/kit/kit" >/dev/null 2>&1 || true
sleep 1

LOG="/tmp/isaac_gui.log"
rm -f "$LOG"

echo "Launching Isaac Sim on DISPLAY=$DISPLAY (VGL_DISPLAY=$VGL_DISPLAY)"
echo "Log: $LOG"
echo "In VNC you should see the Isaac Sim window after ~30-90s."

nohup vglrun -d egl "${ISAAC_SIM_ROOT}/isaac-sim.sh" \
  --/app/window/width=1280 \
  --/app/window/height=720 \
  --/app/window/x=40 \
  --/app/window/y=40 \
  --/renderer/multiGpu/enabled=false \
  >"$LOG" 2>&1 &

echo "PID $!"
sleep 3
tail -n 40 "$LOG" || true
