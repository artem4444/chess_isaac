# MTC → MoveIt → ros2_control → Isaac Sim (Piper)

Living pipeline doc for executing MoveIt Task Constructor stages on the Isaac Sim
Piper model via ROS 2 controllers (`topic_based_ros2_control`).

Update this file whenever the stack or run procedure changes.

---

## Status (2026-07-25)

**ROS distro for `multi_arm_ws`:** **Humble** (as developed). Isaac’s
`isaacsim.ros2.bridge` also uses Humble — keep MoveIt/MTC/ros2_control on Humble
so DDS and package APIs match. Do **not** build this workspace against Jazzy.

This Isaac host is Ubuntu 24.04 (Noble); Humble apt packages target 22.04
(Jammy). Run `multi_arm_ws` either on a Humble machine/WSL (Jammy) or in a
Humble container that shares the host network / `ROS_DOMAIN_ID` with Isaac.

| Layer | State |
|-------|--------|
| Isaac world + `/isaac_joint_{commands,states}` | Working (`launch_world.sh --ros`, FK visual posing) |
| Flat-chain FK (arm stays assembled) | Working |
| `TopicBasedSystem` URDF branch (`use_isaac`) | Done (xacro + launches) |
| `mode:=isaac` / `use_isaac:=true` bringup | Done |
| Isaac bridge gripper `joint7` (+ mimic `joint8`) | Done |
| Vendored `topic_based_ros2_control` in `multi_arm_ws/src` | Done |
| Humble colcon build of `multi_arm_ws` | Pending (need Humble env — not Jazzy) |
| End-to-end MTC execute on Isaac | Pending verification |

---

## Target data flow

```text
piper_mtc (task tree)
    │  plan stages → solution
    ▼
/execute_task_solution  (ExecuteTaskSolution action)
    ▼
move_group  (+ ExecuteTaskSolutionCapability)
    │  FollowJointTrajectory goals
    ▼
joint_trajectory_controller  (+ gripper_controller)
    ▼
controller_manager / ros2_control_node
    ▼
topic_based_ros2_control/TopicBasedSystem
    │  sensor_msgs/JointState
    ├──────────────► /isaac_joint_commands
    │                      ▼
    │              Isaac RosJointBridge
    │                      ▼
    │              USD joint targets + FK link Xforms
    │                      ▼
    └◄──────────── /isaac_joint_states
```

**Not used on this host:** PhysX Play / OmniGraph `ArticulationController`
(PhysX aborts). Isaac stays in ROS visual mode.

---

## Live plan (checklist)

### Phase A — Contract alignment
- [x] Document Isaac topics: `/isaac_joint_commands`, `/isaac_joint_states`
- [x] Confirm MoveIt/JTC expect `/joint_states` + `FollowJointTrajectory`
- [x] Confirm adapter is `topic_based_ros2_control/TopicBasedSystem`
- [x] Extend Isaac bridge DOFs to `joint1`…`joint7` (and visual `joint8` mimic)

### Phase B — ros2_control Isaac backend
- [x] Add `use_isaac` to `piper.ros2_control.xacro` → `TopicBasedSystem` + topic params
- [x] Thread `use_isaac` through gripper/arm xacros and `piper_control.launch.py`
- [x] Thread `use_isaac` through MoveIt / MTC launch mappings
- [x] Register `mode:=isaac` (control) and `use_isaac` on moveit/mtc in `multi_arm_bringup`

### Phase C — Dependencies & build (Humble only)
- [x] Vendor `topic_based_ros2_control` under `multi_arm_ws/src/`
- [ ] Use **ROS 2 Humble** env (Jammy host, WSL, or Docker) — not Jazzy
- [ ] `source /opt/ros/humble/setup.bash && colcon build --packages-up-to piper_mtc`
- [ ] DDS: same `ROS_DOMAIN_ID` / `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` as Isaac

### Phase D — Run & verify
- [ ] T0: Isaac `--ros` → log `Ready for topic_based_ros2_control`
- [ ] T1: `mode:=isaac` → JTC + TopicBasedSystem talking to Isaac
- [ ] T2: `mode:=move_group` / moveit with matching URDF
- [ ] T3: `mode:=mtc use_isaac:=true` → plan + execute; Isaac arm moves
- [ ] Confirm gripper open/close on Isaac if task uses gripper stages

### Phase E — Scene parity (optional follow-up)
- [ ] Align MTC board pose with Isaac `BOARD_CENTER_X` (0.35 vs MTC ~0.20)
- [ ] Shared home / mid named states

---

## How to run (intended)

**Terminal 0 — Isaac Sim (VNC `:1`):**
```bash
/workspace/projects/piper_chess/scripts/launch_world.sh --ros
# wait for: Ready for topic_based_ros2_control
# Do NOT press Play / do not use --physics
```

**Terminal 1 — ros2_control on TopicBasedSystem + MoveIt:**
```bash
source /opt/ros/humble/setup.bash
cd /workspace/projects/ros2-workspaces/multi_arm_ws
source install/setup.bash
export ROS_DOMAIN_ID=0             # must match Isaac
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch multi_arm_bringup robot.launch.py \
  robot:=piper_gripper mode:=moveit use_isaac:=true
```

**Terminal 2 — MTC task tree:**
```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch multi_arm_bringup robot.launch.py \
  robot:=piper_gripper mode:=mtc use_isaac:=true execute:=true
```

**Control-only (no MoveIt) smoke test:**
```bash
ros2 launch multi_arm_bringup robot.launch.py \
  robot:=piper_gripper mode:=isaac
# then: ros2 topic echo /isaac_joint_commands
```

---

## Controllers & interfaces

| Name | Role |
|------|------|
| `joint_state_broadcaster` | Publishes `/joint_states` from HW state |
| `joint_trajectory_controller` | Arm `joint1`…`joint6` — MoveIt/MTC execute |
| `gripper_controller` | `joint7` (m) — MTC gripper stages |
| HW plugin (Isaac) | `topic_based_ros2_control/TopicBasedSystem` |

Actions:
- `/joint_trajectory_controller/follow_joint_trajectory`
- `/gripper_controller/follow_joint_trajectory`
- `/execute_task_solution` (MTC → move_group)

---

## File map

| Piece | Path |
|-------|------|
| Isaac bridge | `piper_chess/common/ros_control.py` |
| Isaac FK posing | `piper_chess/common/kinematics.py` |
| ros2_control xacro | `multi_arm_ws/.../piper_cpp_ros/urdf/piper.ros2_control.xacro` |
| Controllers YAML | `.../piper_cpp_ros/config/piper_controllers.yaml` |
| Bringup router | `.../multi_arm_bringup/launch/robot.launch.py` |
| MTC node / stages | `.../piper_mtc/src/` |
| This doc | `piper_chess/Pipeline.md` |

---

## Notes / constraints

1. **`multi_arm_ws` = Humble.** Isaac bridge = Humble. Same distro on both sides of DDS.
2. This GPU host is Ubuntu 24.04 — run MoveIt/MTC in a **Humble** environment (Jammy VM/WSL/Docker with `--network host`), not Jazzy.
3. **Do not mix** Isaac’s `AMENT_PREFIX_PATH` into the MoveIt shell (and vice versa).
4. Isaac import is **flat** link hierarchy; visual motion uses rest-relative chain FK, not PhysX.
5. MTC planning scene is MoveIt’s collision world (YAML primitives), not the Isaac USD chess mesh — execution still drives the Isaac arm joints.
6. Mock / CAN / Gazebo backends remain available; Isaac is selected only via `use_isaac:=true` or `mode:=isaac`.
