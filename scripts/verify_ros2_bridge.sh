#!/usr/bin/env bash
# Smoke-test: load isaacsim.ros2.bridge with internal ROS libs (headless, no world).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=/dev/null
source "${ROOT}/scripts/setup_isaac_ros_env.sh"

export ACCEPT_EULA="${ACCEPT_EULA:-Y}"
export PRIVACY_CONSENT="${PRIVACY_CONSENT:-Y}"
export OMNI_KIT_ALLOW_ROOT=1
export OMNI_KIT_ACCEPT_EULA=YES
export PYTHONUNBUFFERED=1

LOG="/tmp/piper_chess_ros_bridge_smoke.log"
RESULT="/tmp/piper_chess_ros_bridge_smoke.result"
SMOKE_PY="/tmp/piper_chess_ros_bridge_smoke.py"
rm -f "$LOG" "$RESULT"

cat >"$SMOKE_PY" <<'PY'
import os
import sys
import traceback

def note(msg: str) -> None:
    print(msg, flush=True)

note(f"ROS_DISTRO={os.environ.get('ROS_DISTRO')}")
note(f"RMW={os.environ.get('RMW_IMPLEMENTATION')}")
note(f"LD has ros2_core={'isaacsim.ros2.core' in os.environ.get('LD_LIBRARY_PATH', '')}")

try:
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "width": 640, "height": 480})
    note("SimulationApp ready")

    from isaacsim.core.utils import extensions

    for ext in ("isaacsim.ros2.core", "isaacsim.ros2.bridge"):
        note(f"Enabling {ext}...")
        ok = extensions.enable_extension(ext)
        note(f"enable_extension({ext}) returned: {ok}")
    for _ in range(30):
        app.update()

    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    enabled = manager.is_extension_enabled("isaacsim.ros2.bridge")
    note(f"is_extension_enabled: {enabled}")
    if not enabled:
        raise RuntimeError("isaacsim.ros2.bridge is not enabled")

    import omni.graph.core as og

    note("Creating ROS2 OmniGraph nodes...")
    og.Controller.edit(
        {"graph_path": "/SmokeRosGraph", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            og.Controller.Keys.CONNECT: [
                ("Context.outputs:context", "PublishClock.inputs:context"),
            ],
        },
    )
    note("ROS2 OmniGraph nodes created OK")
    app.update()
    # Write before app.close() — Kit may hard-exit during shutdown.
    with open("/tmp/piper_chess_ros_bridge_smoke.result", "w", encoding="utf-8") as f:
        f.write("SMOKE_OK\n")
    note("SMOKE_OK")
    app.close()
    sys.exit(0)
except Exception:
    traceback.print_exc()
    with open("/tmp/piper_chess_ros_bridge_smoke.result", "w", encoding="utf-8") as f:
        f.write("SMOKE_FAIL\n")
    try:
        app.close()
    except Exception:
        pass
    sys.exit(1)
PY

# Avoid leftover Kit instances fighting for GPU
ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-/workspace/isaacsim}"
mapfile -t KIT_PIDS < <(pgrep -f "${ISAAC_SIM_ROOT}/kit/python/bin/python3" || true)
if ((${#KIT_PIDS[@]})); then
  echo "Killing Kit: ${KIT_PIDS[*]}"
  kill -9 "${KIT_PIDS[@]}" 2>/dev/null || true
  sleep 2
fi

echo "Running ROS2 bridge smoke test..."
set +e
"${ISAAC_SIM_ROOT}/python.sh" "$SMOKE_PY" >"$LOG" 2>&1
status=$?
set -e

echo "---- last log lines ----"
tail -n 60 "$LOG" || true
echo "---- result: $(cat "$RESULT" 2>/dev/null || echo missing) ----"

if [[ $status -ne 0 ]] || [[ "$(cat "$RESULT" 2>/dev/null || true)" != "SMOKE_OK" ]]; then
  echo "ROS2 bridge smoke test FAILED (see $LOG)"
  exit 1
fi
if grep -qi 'libament_index_cpp.so: cannot open shared object file' "$LOG"; then
  echo "ROS2 bridge smoke test FAILED: ament still missing"
  exit 1
fi
echo "ROS2 bridge smoke test PASSED"
