#!/usr/bin/env bash
# Send joint commands to a RUNNING Isaac world (does NOT kill Kit, no ROS).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SCRIPT="${ROOT}/control/publish_joint_commands.py"
PYTHON_BIN="${PYTHON_BIN:-/usr/bin/python3}"

echo "Writing joint commands via: $SCRIPT"
echo "(Isaac world must already be running — this will not restart it.)"
exec "$PYTHON_BIN" "$SCRIPT" "$@"
