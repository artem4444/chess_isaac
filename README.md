# chess_isaac

Isaac Sim 6 world: AgileX Piper + chessboard, PhysX + OmniGraph ROS bridge
(`/isaac_joint_commands` ↔ `/isaac_joint_states`).

## Launch

See **[units_run.md](units_run.md)** (T0–T6 terminals + MTC feedback loop).

```bash
/workspace/project/chess_isaac/scripts/launch_world.sh --ros --physics
tail -f /tmp/piper_chess_world.log
```

Wait for `Ready for topic_based_ros2_control`.

## Layout

| Path | Role |
|---|---|
| `piper_chess_world.py` | World build + PhysX + OmniGraph + feedback recorder |
| `scripts/launch_world.sh` | VNC/EGL launch into `/tmp/piper_chess_runtime` |
| `scripts/setup_isaac_ros_env.sh` | Isaac ROS 2 library path |
| `assets/piper/` | Piper URDF + STL meshes |
| `assets/chess/OpenChessSet/` | Staunton piece USDs |
| `mtc_feedback_loop/` | Per-iteration Isaac feedback logs + agent scripts |
