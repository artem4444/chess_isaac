# Terminals — JointTrajectoryController ↔ TopicBasedSystem ↔ Isaac OmniGraph PhysX

Each block below is self-contained (common env first). Copy-paste into a fresh shell.

**Isaac entry point:** [`piper_chess_world.py`](piper_chess_world.py) (PhysX + OmniGraph ROS).

---

## T0 — Isaac Sim (PhysX + OmniGraph ROS bridge)

Wait until the log shows `Ready for topic_based_ros2_control`.
Window title: **Isaac Sim Python 6.0.1**. PhysX Play is started by `--physics` (keep timeline playing).

```bash
source /opt/ros/humble/setup.bash
source /workspace/project/ros2-workspaces/multi_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
/workspace/project/chess_isaac/scripts/launch_world.sh --ros --physics
# follow:
tail -f /tmp/piper_chess_world.log
```


## T1 — ros2_control (TopicBasedSystem + JointTrajectoryController)

Publishes `/isaac_joint_commands`, subscribes `/isaac_joint_states`.

```bash
source /opt/ros/humble/setup.bash
source /workspace/project/ros2-workspaces/multi_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=isaac_control
```

## T2 — Feedback / verify bridge

```bash
source /opt/ros/humble/setup.bash
source /workspace/project/ros2-workspaces/multi_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 topic list | grep -E 'isaac_joint|joint_states|controller'
ros2 topic hz /isaac_joint_states
ros2 topic echo /isaac_joint_states --once
ros2 control list_controllers
```

## T3 — Send a test trajectory (moves the arm in Isaac)

```bash
source /opt/ros/humble/setup.bash
source /workspace/project/ros2-workspaces/multi_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "{
    trajectory: {
      joint_names: [joint1, joint2, joint3, joint4, joint5, joint6],
      points: [
        { positions: [0.0, 0.52, -0.5653, 0.0, 1.22, 0.0], time_from_start: {sec: 0, nanosec: 0} },
        { positions: [0.5, 0.52, -0.5653, 0.0, 1.22, 0.0], time_from_start: {sec: 3, nanosec: 0} },
        { positions: [0.0, 0.52, -0.5653, 0.0, 1.22, 0.0], time_from_start: {sec: 6, nanosec: 0} }
      ]
    }
  }"
```

## T4 — move_group (needs MoveIt packages installed)

```bash
source /opt/ros/humble/setup.bash
source /workspace/project/ros2-workspaces/multi_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=move_group_isaac
```

## T5 — RViz (optional)

```bash
source /opt/ros/humble/setup.bash
source /workspace/project/ros2-workspaces/multi_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
DISPLAY=:1 ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=rviz_isaac
```

## T6 — MTC pick

```bash
source /opt/ros/humble/setup.bash
source /workspace/project/ros2-workspaces/multi_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=mtc use_isaac:=true execute:=true
```



# T0 restart — clean Isaac (no leftover Kit/PhysX)

Ctrl-C the current Isaac terminal first, then force-clear leftovers and relaunch. Only one Kit instance at a time. Do **not** press Play after restart — `--physics` starts the timeline.

```bash
pkill -9 -f '/workspace/isaacsim/kit/python/bin/python3 .*/piper_chess_world\.py' 2>/dev/null || true
pkill -9 -f '/tmp/piper_chess_runtime/piper_chess_world\.py' 2>/dev/null || true
pkill -9 -f '/workspace/isaacsim/kit/kit ' 2>/dev/null || true
pkill -9 -f '/workspace/isaacsim/isaac-sim\.sh' 2>/dev/null || true
sleep 3
pgrep -af 'isaacsim/kit|piper_chess_world\.py|isaac-sim\.sh' || echo 'Isaac clear'

source /opt/ros/humble/setup.bash
source /workspace/project/ros2-workspaces/multi_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
/workspace/project/chess_isaac/scripts/launch_world.sh --ros --physics
tail -f /tmp/piper_chess_world.log
```

Wait for `Ready for topic_based_ros2_control`, then **restart T1** (`isaac_control`) so TopicBasedSystem reconnects. Leave T4/T6 alone unless they errored while Isaac was down.

---

## MTC AI feedback loop

Structured Isaac feedback per task-tree execution → `mtc_feedback_loop/isaac_feedback_logs/iter_NNNN/`.

Agent instructions: [`mtc_feedback_loop/guidelines/AGENT_FEEDBACK_LOOP.md`](mtc_feedback_loop/guidelines/AGENT_FEEDBACK_LOOP.md)

```bash
# After T0+T1+T4 are up:
TASK=pick TARGET_SQUARE=d2 \
  /workspace/project/chess_isaac/mtc_feedback_loop/scripts/run_mtc_iteration.sh
cat /workspace/project/chess_isaac/mtc_feedback_loop/isaac_feedback_logs/latest/08_verdict.json
```
