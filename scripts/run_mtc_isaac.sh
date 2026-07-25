#!/usr/bin/env bash
# Helper: print the MTC → Isaac terminal recipe (Humble). See piper_chess/Pipeline.md.
set -euo pipefail
WS="${MULTI_ARM_WS:-/workspace/projects/ros2-workspaces/multi_arm_ws}"
PIPER_CHESS="${PIPER_CHESS_ROOT:-/workspace/projects/piper_chess}"
cat <<MSG
=== MTC on Isaac Sim (Piper) — ROS 2 Humble ===
Doc: ${PIPER_CHESS}/Pipeline.md

multi_arm_ws was built for Humble (same as Isaac's ros2.bridge).
Do not source Jazzy for this workspace.

T0 — Isaac (wait for Ready for topic_based_ros2_control):
  ${PIPER_CHESS}/scripts/launch_world.sh --ros

T1 — TopicBasedSystem + MoveIt (Humble shell / container):
  source /opt/ros/humble/setup.bash && source ${WS}/install/setup.bash
  export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-0}
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=moveit use_isaac:=true

T2 — MTC:
  ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=mtc use_isaac:=true execute:=true

Control-only: mode:=isaac
Do NOT press Isaac Play / --physics.
MSG
