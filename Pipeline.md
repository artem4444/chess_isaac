# MTC → MoveIt → ros2_control → Isaac Sim (Piper)

How to drive the Piper arm in Isaac Sim from a MoveIt Task Constructor (MTC) pick task.

Related repos:

- **chess_isaac** — Isaac world + visual joint bridge (`/isaac_joint_*` topics)
- **ros2-workspaces/multi_arm_ws** — MoveIt, `ros2_control`, `piper_mtc` task tree

---

## Data flow

```text
piper_mtc (MTC task tree: plan + execute)
    │  stages → solution
    ▼
/execute_task_solution  (ExecuteTaskSolution action, when used)
    ▼
move_group  (+ ExecuteTaskSolutionCapability)
    │  FollowJointTrajectory goals
    ▼
joint_trajectory_controller  +  gripper_controller
    ▼
controller_manager / ros2_control_node
    ▼
topic_based_ros2_control/TopicBasedSystem   ← hardware backend for Isaac
    │  sensor_msgs/JointState
    ├──────────────► /isaac_joint_commands
    │                      ▼
    │              chess_isaac RosJointBridge (rclpy)
    │                      ▼
    │              USD joint targets + FK link Xforms
    │                      ▼
    └◄──────────── /isaac_joint_states
```

**Isaac side (implemented in chess_isaac):**

| Topic | Type | Direction |
|-------|------|-----------|
| `isaac_joint_commands` | `sensor_msgs/JointState` | ros2_control → Isaac |
| `isaac_joint_states` | `sensor_msgs/JointState` | Isaac → ros2_control |

Joint names: `joint1`–`joint6` (arm), `joint7` (gripper). Isaac mirrors `joint7` → `joint8` for the mimic finger.

**Not used on this host:** PhysX Play / OmniGraph `ArticulationController`. Isaac stays in visual FK mode (`launch_world.sh` without `--physics`).

---

## MTC pick task tree (`piper_mtc`)

Configured in `ros2-workspaces/multi_arm_ws/src/piper_mtc/config/pick_task.yaml`.

Namespace: `piper_pick` — introspection topic: `/piper_pick/solution` (RViz **Motion Planning Tasks**).

Typical stage sequence built by `PickTask`:

1. **current state** — seed from current robot state
2. **allow workspace collisions** — table / chess board vs base
3. **mid** — move arm to SRDF named state `mid` (observation pose)
4. **q1 image** — spawn planning-scene collision objects (table, chess board, target pawn)
5. **pick sequence** (serial container):
   - approach pick hover
   - move above object (square from `target_square`, e.g. `d2`)
   - pre-shape gripper
   - descend to object (Cartesian)
   - close to grasp width
   - attach object
   - retreat with object

Controllers used per stage (`mtc_task_common.hpp`):

- Arm stages → `joint_trajectory_controller` (`joint1`–`joint6`)
- Gripper stages → `gripper_controller` (`joint7`)

---

## Prerequisites

### 1. Build `multi_arm_ws` (ROS 2 Humble)

`multi_arm_ws` targets **Humble** on Ubuntu 22.04. Use a Humble shell or container that shares the network / `ROS_DOMAIN_ID` with Isaac.

```bash
source /opt/ros/humble/setup.bash
cd /workspace/project/ros2-workspaces/multi_arm_ws
colcon build --symlink-install --packages-up-to piper_mtc
source install/setup.bash
```

### 2. Isaac bridge backend (ros2_control)

`piper.ros2_control.xacro` currently supports:

- `piper_cpp_ros/PiperHardware` (real CAN)
- `mock_components/GenericSystem`
- `gazebo_ros2_control/GazeboSystem`

**Isaac requires a fourth backend:** `topic_based_ros2_control/TopicBasedSystem` publishing/subscribing to `isaac_joint_commands` / `isaac_joint_states`.

Until that is wired into `multi_arm_ws` (xacro branch + launch arg, e.g. `use_isaac:=true`), MTC trajectories will not reach Isaac — only the mock/Gazebo backends work today.

Planned xacro params:

```xml
<plugin>topic_based_ros2_control/TopicBasedSystem</plugin>
<param name="joint_commands_topic">isaac_joint_commands</param>
<param name="joint_states_topic">isaac_joint_states</param>
```

### 3. ROS distro alignment

| Component | ROS distro |
|-----------|------------|
| `multi_arm_ws` (MoveIt, MTC, ros2_control) | **Humble** |
| Isaac Sim 6.0.1 internal bridge | Jazzy (default) or Humble libs under `isaacsim.ros2.core` |

DDS only needs matching `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` across processes. MoveIt/MTC must run in **Humble**; do not source Jazzy for `multi_arm_ws`.

Isaac's Python process uses bundled rclpy — do **not** mix host `AMENT_PREFIX_PATH` into the Isaac launch shell.

---

## Run on Isaac Sim (target procedure)

Use **three terminals** after `TopicBasedSystem` is integrated.

### Terminal 0 — Isaac world + ROS bridge

```bash
/workspace/project/chess_isaac/scripts/launch_world.sh --ros
tail -f /tmp/piper_chess_world.log
```

Wait for:

```text
Ready for topic_based_ros2_control
```

VNC: focus window **Isaac Sim Python 6.0.1**. Do **not** press Play in the toolbar.

### Terminal 1 — MoveIt + ros2_control (Humble)

```bash
source /opt/ros/humble/setup.bash
source /workspace/project/ros2-workspaces/multi_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ros2 launch multi_arm_bringup robot.launch.py \
  robot:=piper_gripper mode:=moveit use_isaac:=true
```

(`use_isaac:=true` is the planned launch flag — same role as `use_gazebo:=true` for Gazebo.)

### Terminal 2 — MTC pick task

Plan only (inspect in RViz first):

```bash
source /opt/ros/humble/setup.bash
source /workspace/project/ros2-workspaces/multi_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ros2 launch multi_arm_bringup robot.launch.py \
  robot:=piper_gripper mode:=mtc use_isaac:=true execute:=false
```

Execute after reviewing the solution:

```bash
ros2 service call /piper_pick/execute std_srvs/srv/Trigger
```

Or plan + execute in one launch:

```bash
ros2 launch multi_arm_bringup robot.launch.py \
  robot:=piper_gripper mode:=mtc use_isaac:=true execute:=true
```

Shortcut — print this recipe:

```bash
/workspace/project/chess_isaac/scripts/run_mtc_isaac.sh
```

---

## Reference: same flow on Gazebo (working today)

Use this to validate MTC + MoveIt before Isaac integration.

```bash
# T1 — Gazebo scene
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=gazebo_scene gazebo_gui:=true

# T2 — move_group
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=move_group_gazebo

# T3 — RViz (MTC introspection)
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=rviz_gazebo

# T4 — MTC plan
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=mtc use_gazebo:=true execute:=false

# T5 — execute
ros2 service call /piper_pick/execute std_srvs/srv/Trigger
```

Mock / RViz-only (no Gazebo, no Isaac):

```bash
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=moveit use_real_hardware:=false
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=mtc use_real_hardware:=false
```

---

## Scene alignment (Isaac vs MTC planning scene)

Aligned to Isaac (`chess_isaac/common/paths.py`):

| | Value |
|---|--------|
| Board / table center | `0.35, 0.0, 0.0` m |
| Board size | `0.40` m (8×50 mm) |
| Board thickness | `0.02` m |

MTC YAMLs (`pick_task.yaml`, `pick_and_place_task.yaml`) use the same layout so planned d2/d3 poses match the Isaac visual board.

---

## Verify the Isaac bridge (without MoveIt)

```bash
# Isaac running with --ros
/workspace/project/chess_isaac/scripts/ros_pub_joint_command.sh

# From another shell (Humble rclpy, same ROS_DOMAIN_ID)
ros2 topic echo /isaac_joint_states
ros2 topic pub /isaac_joint_commands sensor_msgs/msg/JointState \
  "{name: ['joint1','joint2','joint3','joint4','joint5','joint6'], position: [0.2,0.5,-0.7,0.0,0.5,0.1]}"
```

Smoke test (headless, no world):

```bash
/workspace/project/chess_isaac/scripts/verify_ros2_bridge.sh
```

---

## Troubleshooting

| Symptom | Check |
|---------|--------|
| Arm frozen in Isaac, topics active | FK log in `/tmp/piper_chess_world.log`; do not press Play |
| No `/isaac_joint_states` | Isaac launched with `--ros`? Same `ROS_DOMAIN_ID`? |
| `move_group is not running` | Start Terminal 1 (`mode:=moveit`) before `mode:=mtc` |
| MTC plans but Isaac does not move | `mode:=isaac_control` up? Check `/isaac_joint_commands` and Isaac log `Applied ROS cmd` |
| Empty Isaac viewport | Wrong window (old `isaac-sim.sh` GUI); use **Isaac Sim Python 6.0.1** |
| GLFW / X errors on launch | VNC on `:1`, `XAUTHORITY` set (`launch_world.sh` handles this) |

---

## Status

| Layer | State |
|-------|--------|
| Isaac world + `/isaac_joint_{commands,states}` | Working (`launch_world.sh --ros`) |
| FK visual posing (no PhysX play) | Working |
| `piper_mtc` pick / pick-and-place | Working with `use_isaac:=true` |
| `topic_based_ros2_control` + `use_isaac` in `multi_arm_ws` | Wired (`mode:=isaac_control`) |
| Scene alignment (board 0.35 m / 0.40 m) | Aligned in MTC YAMLs |
| End-to-end MTC execute on Isaac | Working (open-loop Isaac controllers) |
