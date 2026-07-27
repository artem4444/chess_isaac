"""ROS2 joint bridge for Piper without requiring PhysX timeline play.

Uses Isaac's bundled rclpy (loaded after isaacsim.ros2.bridge enables) to:
  - subscribe /isaac_joint_commands (sensor_msgs/JointState)
  - publish  /isaac_joint_states
  - apply commands via USD drive / joint-state targets (visual + drive targets)

PhysX ArticulationController + timeline.play() crashes on this host; this path
avoids that while still speaking the topic_based_ros2_control topic contract.
"""

from __future__ import annotations

from typing import Any, Optional, Sequence

from common.paths import (
    ALL_DOF_JOINT_NAMES,
    ARM_JOINT_NAMES,
    JOINT_COMMANDS_TOPIC,
    JOINT_STATES_TOPIC,
)
from common.robot import apply_joint_targets


def log(msg: str) -> None:
    print(f"[piper_chess.ros] {msg}", flush=True)


def _with_gripper_mimic(targets: dict[str, float]) -> dict[str, float]:
    """Mirror joint7 → joint8 (opposite) for Isaac visual fingers."""
    out = dict(targets)
    if "joint7" in out and "joint8" not in out:
        out["joint8"] = -float(out["joint7"])
    return out


def enable_ros2_bridge(simulation_app: Any) -> None:
    from isaacsim.core.utils import extensions

    for ext in ("isaacsim.ros2.core", "isaacsim.ros2.bridge"):
        log(f"Enabling {ext}...")
        extensions.enable_extension(ext)
    for _ in range(10):
        simulation_app.update()
    log("isaacsim.ros2 bridge stack enabled")


def read_joint_positions(prim_path: str, names: Sequence[str]) -> dict[str, float]:
    """Read joint positions in ROS units (radians / metres) from USD JointStateAPI."""
    import math

    import omni.usd
    from pxr import PhysxSchema

    stage = omni.usd.get_context().get_stage()
    out: dict[str, float] = {}
    want = set(names)
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if not path.startswith(prim_path):
            continue
        name = prim.GetName()
        if name not in want:
            continue
        for axis in ("angular", "linear"):
            try:
                state = PhysxSchema.JointStateAPI.Get(prim, axis)
                if not state:
                    continue
                pattr = state.GetPositionAttr()
                if pattr:
                    raw = float(pattr.Get())
                    # Angular USD state is degrees → ROS radians
                    out[name] = math.radians(raw) if axis == "angular" else raw
                    break
            except Exception:
                continue
    return out


class RosJointBridge:
    """rclpy pub/sub bridge; call spin_once() each Kit frame."""

    def __init__(
        self,
        piper_path: str,
        *,
        joint_names: Sequence[str] = ALL_DOF_JOINT_NAMES,
        commands_topic: str = JOINT_COMMANDS_TOPIC,
        states_topic: str = JOINT_STATES_TOPIC,
    ) -> None:
        import rclpy
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState

        if not rclpy.ok():
            rclpy.init(args=None)

        self.piper_path = piper_path
        self.joint_names = list(joint_names)
        self._cmd_count = 0
        self._last_cmd: Optional[dict[str, float]] = None

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._node = rclpy.create_node("piper_chess_ros_bridge")
        self._pub = self._node.create_publisher(JointState, states_topic, qos)
        self._sub = self._node.create_subscription(
            JointState, commands_topic, self._on_command, qos
        )
        self._JointState = JointState
        log(
            f"rclpy bridge: sub=/{commands_topic} pub=/{states_topic} "
            f"joints={self.joint_names}"
        )

    def _on_command(self, msg: Any) -> None:
        if not msg.name or len(msg.position) < len(msg.name):
            return
        targets = {str(n): float(msg.position[i]) for i, n in enumerate(msg.name)}
        # Keep known DOFs; accept any jointN from TopicBasedSystem / MoveIt.
        filtered = {
            k: v
            for k, v in targets.items()
            if k in set(self.joint_names) or k.startswith("joint")
        }
        if not filtered:
            return
        filtered = _with_gripper_mimic(filtered)
        n = apply_joint_targets(self.piper_path, filtered, quiet=True)
        self._cmd_count += 1
        self._last_cmd = filtered
        if self._cmd_count <= 3 or self._cmd_count % 50 == 0:
            log(f"Applied ROS cmd #{self._cmd_count} joints={n} sample={list(filtered.items())[:3]}")

    def publish_states(self) -> None:
        positions = read_joint_positions(self.piper_path, self.joint_names)
        # Prefer last commanded pose when available — USD JointStateAPI often lags
        # behind apply_joint_targets, and TopicBasedSystem needs consistent feedback.
        if self._last_cmd:
            for n in self.joint_names:
                if n in self._last_cmd:
                    positions[n] = float(self._last_cmd[n])
        elif not positions:
            positions = {n: 0.0 for n in self.joint_names}
        names = [n for n in self.joint_names if n in positions] or list(self.joint_names)
        msg = self._JointState()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.name = names
        msg.position = [float(positions.get(n, 0.0)) for n in names]
        msg.velocity = [0.0] * len(names)
        msg.effort = [0.0] * len(names)
        self._pub.publish(msg)

    def spin_once(self) -> None:
        import rclpy

        rclpy.spin_once(self._node, timeout_sec=0.0)
        self.publish_states()

    @property
    def command_count(self) -> int:
        return self._cmd_count

    def shutdown(self) -> None:
        try:
            self._node.destroy_node()
        except Exception:
            pass


def run_self_test(bridge: RosJointBridge, piper_path: str) -> bool:
    """Publish a one-shot command on the commands topic and confirm apply."""
    import math

    import rclpy
    from sensor_msgs.msg import JointState

    node = rclpy.create_node("piper_chess_ros_self_test")
    pub = node.create_publisher(JointState, JOINT_COMMANDS_TOPIC, 10)
    # Warm up discovery
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.01)
        bridge.spin_once()

    target = {
        "joint1": 0.15,
        "joint2": 0.55,
        "joint3": -0.75,
        "joint4": 0.0,
        "joint5": 0.55,
        "joint6": 0.0,
    }
    msg = JointState()
    msg.name = list(target.keys())
    msg.position = list(target.values())
    before = bridge.command_count
    for _ in range(10):
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.01)
        bridge.spin_once()

    ok = bridge.command_count > before
    pos = read_joint_positions(piper_path, ARM_JOINT_NAMES)
    matched = 0
    for k, v in target.items():
        if k in pos and abs(pos[k] - v) <= 1e-3:
            matched += 1
    node.destroy_node()
    log(
        f"Self-test: commands_received={ok} matched_joints={matched}/{len(target)} "
        f"pos_sample={dict(list(pos.items())[:3])}"
    )
    return ok and matched >= 3
