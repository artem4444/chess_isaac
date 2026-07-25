# PiPER chess (Isaac Sim 5.1)

## Layout

```text
piper_chess/
  common/           # paths, scene setup, joint apply helpers
  worlds/
    build_world.py  # starts Isaac + polls commands / ROS bridge
  control/
    publish_joint_commands.py   # JSON file control (no ROS)
  scripts/
    launch_world.sh
    launch_control.sh           # does NOT kill Isaac
    setup_isaac_ros_env.sh      # internal ROS2 libs for the bridge
    verify_ros2_bridge.sh       # headless bridge smoke test
```

## ROS2 bridge (topic_based_ros2_control)

Isaac does not ship a separate `isaac_ros2_control` plugin. The supported path is:

1. **Isaac** — `isaacsim.ros2.bridge` Action Graph publishes `/isaac_joint_states` and
   subscribes `/isaac_joint_commands` (`sensor_msgs/JointState`).
2. **ROS 2** — `topic_based_ros2_control/TopicBasedSystem` (ros2_control hardware
   interface) talks on those topics; MoveIt / JTC sit above it as usual.

`python.sh` does **not** source Isaac’s ROS env. `launch_world.sh` sources
`setup_isaac_ros_env.sh`, which puts the bundled Humble libs on `LD_LIBRARY_PATH`
so `libament_index_cpp.so` resolves (override with `PIPER_ROS_DISTRO=jazzy`).

Verify the bridge alone:

```bash
/workspace/projects/piper_chess/scripts/verify_ros2_bridge.sh
```

## VNC (Isaac GUI)

The container starts KasmVNC on display `:1` at boot. Connect before launching the world so you can see the Isaac window.

**Browser (preferred):** open `https://<host>:6901`  
**Native client (TigerVNC, etc.):** connect to `<host>:5901`

Default login (override with `VNC_USER` / `VNC_PASSWORD` at container start):

- user: `admin`
- password: `isaac`

On RunPod, use the pod’s public IP (or the HTTP service mapped to port `6901`). Accept the self-signed cert warning in the browser.

## Workflow

**Terminal 1 — start world once (JSON file control):**
```bash
/workspace/projects/piper_chess/scripts/launch_world.sh
```

**Terminal 1 — start world with ROS2 bridge (for topic_based_ros2_control):**
```bash
/workspace/projects/piper_chess/scripts/launch_world.sh --ros
```

Do **not** pass `--physics` on this host — PhysX `timeline.play()` aborts. ROS mode
applies joint targets via USD + rclpy on `/isaac_joint_commands` /
`/isaac_joint_states` (same topics `topic_based_ros2_control` expects).

**Do not press the Isaac Play toolbar button** — that also starts PhysX and crashes
(`ToolbarPlayButtonClicked`). Drive the arm with ROS/JSON only.

Rendered motion uses URDF forward kinematics on link Xforms (PhysX play is unsafe
on this host, so Drive/JointState alone would not move the mesh).

Verify from another shell (after world logs `Ready for topic_based_ros2_control`):
```bash
/workspace/projects/piper_chess/scripts/ros_pub_joint_command.sh
```

The world renders into the VNC display (`DISPLAY=:1`). After ~30–90s you should see the Isaac Sim window in VNC.

**Terminal 2 — move the arm via JSON (Isaac keeps running):**
```bash
/workspace/projects/piper_chess/scripts/launch_control.sh --wave
/workspace/projects/piper_chess/scripts/launch_control.sh --once
/workspace/projects/piper_chess/scripts/launch_control.sh --once --positions 0,0.5,-0.5,0,0.5,0
```

Command file: `/tmp/piper_joint_commands.json`

**Why not PhysX `--physics`?**

On this host `timeline.play()` aborts inside `libomni.physx.plugin.so`. ROS mode
therefore does **not** use OmniGraph `ArticulationController`; it uses Isaac’s
bundled `rclpy` + USD joint/drive targets on the same topics
`topic_based_ros2_control` expects.
