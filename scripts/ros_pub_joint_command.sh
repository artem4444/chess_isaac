#!/usr/bin/env bash
# Publish a JointState to /isaac_joint_commands using Isaac's bundled rclpy
# (no SimulationApp). World must already be running with --ros.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-/workspace/isaacsim}"

# shellcheck source=/dev/null
source "${ROOT}/scripts/setup_isaac_ros_env.sh"
# setup_python_env.sh assumes PYTHONPATH may already be set; avoid nounset trip.
export PYTHONPATH="${PYTHONPATH:-}"
# shellcheck source=/dev/null
source "${ISAAC_SIM_ROOT}/setup_python_env.sh"

ROS_CORE="${ISAAC_SIM_ROOT}/exts/isaacsim.ros2.core"
export PYTHONPATH="${ROS_CORE}/${ROS_DISTRO}/rclpy${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONUNBUFFERED=1
# LD_LIBRARY_PATH similarly may be extended by setup_python_env
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}"

PY="${ISAAC_SIM_ROOT}/kit/python/bin/python3"

POSITIONS="${1:-0.2,0.5,-0.7,0.0,0.5,0.1}"

exec "$PY" - <<PY
import time
import rclpy
from sensor_msgs.msg import JointState

positions = [float(x) for x in "${POSITIONS}".split(",")]
names = [f"joint{i}" for i in range(1, len(positions) + 1)]

rclpy.init()
node = rclpy.create_node("piper_chess_cmd_pub")
pub = node.create_publisher(JointState, "isaac_joint_commands", 10)
sub_count = {"n": 0}

def on_state(msg):
    sub_count["n"] += 1
    if sub_count["n"] <= 2:
        print("got /isaac_joint_states:", list(zip(msg.name, msg.position))[:6], flush=True)

node.create_subscription(JointState, "isaac_joint_states", on_state, 10)

msg = JointState()
msg.name = names
msg.position = positions
print(f"publishing /isaac_joint_commands names={names} pos={positions}", flush=True)

# Discovery + a few publishes
for i in range(50):
    msg.header.stamp = node.get_clock().now().to_msg()
    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.05)
    time.sleep(0.05)

print(f"done; received_states={sub_count['n']}", flush=True)
node.destroy_node()
rclpy.shutdown()
if sub_count["n"] < 1:
    raise SystemExit("FAIL: no /isaac_joint_states received")
print("ROS_TOPIC_OK", flush=True)
PY
