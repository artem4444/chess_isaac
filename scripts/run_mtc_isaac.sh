#!/usr/bin/env bash
# Helper: print the MTC → Isaac terminal recipe (Humble). See piper_chess/Pipeline.md.
set -euo pipefail
WS="${MULTI_ARM_WS:-/workspace/project/ros2-workspaces/multi_arm_ws}"
PIPER_CHESS="${PIPER_CHESS_ROOT:-/workspace/project/chess_isaac}"
cat <<MSG
=== MTC on Isaac Sim (Piper) — ROS 2 Humble ===
Doc: ${PIPER_CHESS}/Pipeline.md

T0 — Isaac (wait for "Ready for topic_based_ros2_control"):
  ${PIPER_CHESS}/scripts/launch_world.sh --ros

T1 — ros2_control (TopicBasedSystem):
  source /opt/ros/humble/setup.bash && source ${WS}/install/setup.bash
  export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-0} RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=isaac_control

T2 — move_group:
  ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=move_group_isaac

T3 — RViz (MTC task tree + robot model, DISPLAY=:1):
  ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=rviz_isaac

T4 — MTC pick OR pick-and-place:
  ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=mtc use_isaac:=true execute:=true
  # OR full pick→place (d2 → d3):
  ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=mtc_pick_place use_isaac:=true execute:=true

Requires: ros-humble-moveit-task-constructor-capabilities
Board layout must match Isaac (0.35 m center, 0.40 m board) — see pick*_task.yaml.
Do NOT press Isaac Play / --physics.
MSG
