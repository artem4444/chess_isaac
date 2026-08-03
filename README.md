# Terminals

all
```
source /opt/ros/humble/setup.bash
source /workspace/project/ros2-workspaces/multi_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

```
T0
/workspace/project/chess_isaac/scripts/launch_world.sh --ros
T1
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=isaac_control
T2
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=move_group_isaac
T3
DISPLAY=:1 ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=rviz_isaac
T4 (pick) or pick-and-place:
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=mtc use_isaac:=true execute:=true
# OR:
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=mtc_pick_place use_isaac:=true execute:=true
Quick reference: /workspace/project/chess_isaac/scripts/run_mtc_isaac.sh
```

**Watch the window titled `Isaac Sim Python 6.0.1`** (not an empty Kit GUI). Do not press Play.

If logs show `Create Factory Failed` / `ROS2 Bridge startup failed`: that is Isaac’s native C++ plugin; our Python `rclpy` bridge can still work. Ensure `setup_isaac_ros_env.sh` adds `exts/isaacsim.ros2.core/bin` to `LD_LIBRARY_PATH` (already done in current scripts).



# PiPER chess (Isaac Sim 6.0.1)

Isaac Sim world with an AgileX **Piper** arm and a chess board. Intended for visual simulation and (optionally) ROS 2 joint control from MoveIt / `ros2-workspaces`.

## How it works

```
launch_world.sh
    └── worlds/build_world.py          # SimulationApp entry point
            └── common/scene.py          # ground, Piper URDF, chess scene
            └── common/robot.py          # USD joint drive targets
            └── common/kinematics.py     # FK link posing (no PhysX play)
            └── common/ros_control.py    # optional rclpy bridge (--ros)
```

1. **`launch_world.sh`** syncs the project to `/tmp/piper_chess_runtime`, sets up Isaac 6 ROS libs and VNC/X auth, then runs `build_world.py` via `vglrun -d egl` on `DISPLAY=:1`.
2. **`build_world.py`** starts `SimulationApp`, calls `setup_world()`, then either polls a JSON command file or runs the ROS bridge.
3. **`scene.py`** builds the stage:
   - ground plane + lights
   - Piper from URDF (`URDFImporter` / Isaac 6 API) → `/World/piper`
   - chess: OpenChessSet USD realistic pieces (`--chess open`, default) or procedural cubes (`--chess simple`)
4. **Arm motion** does not use PhysX Play on this host. Joint commands update USD drive/joint-state attributes; `kinematics.py` moves link meshes via FK so the arm stays visually assembled.
5. **ROS mode** (`--ros`): `RosJointBridge` subscribes `/isaac_joint_commands` and publishes `/isaac_joint_states` (`sensor_msgs/JointState`) for `topic_based_ros2_control` in `ros2-workspaces`. See [Pipeline.md](Pipeline.md).

## Quick start

```bash
# Assets (first time)
./scripts/download_assets.sh

# VNC: SSH tunnel, then connect TigerVNC to 127.0.0.1:5901

# Launch world (look for window title "Isaac Sim Python 6.0.1")
./scripts/launch_world.sh
tail -f /tmp/piper_chess_world.log

# Move arm (separate terminal; does not restart Isaac)
./scripts/launch_control.sh --wave

# ROS bridge
./scripts/launch_world.sh --ros
```

## Layout

| Path | Role |
|------|------|
| `worlds/build_world.py` | Main entry |
| `common/scene.py` | Stage setup |
| `common/paths.py` | Prim paths, board layout, topic names |
| `assets/piper/` | Piper URDF + meshes |
| `assets/chess/` | OpenChessSet USD (optional) |
| `scripts/launch_world.sh` | Launch into VNC |
| `scripts/launch_control.sh` | JSON joint commands |

Board center: `x=0.35 m` in front of the arm (`common/paths.py`). Piper reach: ~0.63 m.

## Requirements

- Isaac Sim **6.0.1** at `ISAAC_SIM_ROOT` (default `/workspace/isaacsim`)
- NVIDIA GPU + **VirtualGL** (`vglrun -d egl`)
- VNC on `:1` for the GUI
- ~50 GB disk for Isaac + assets

## Important

- **Do not press Play** in the Isaac toolbar — PhysX can crash on this host. Motion uses FK posing, not simulation play.
- Only one Isaac Kit instance at a time. Close any standalone `isaac-sim.sh` before launching the chess world.
- For MoveIt/MTC integration, use a **Humble** ROS 2 environment with the same `ROS_DOMAIN_ID` as Isaac. Details: [Pipeline.md](Pipeline.md).
