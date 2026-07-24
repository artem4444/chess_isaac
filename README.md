# PiPER chess (Isaac Sim 5.1)

## Layout

```text
piper_chess/
  common/           # paths, scene setup, joint apply helpers
  worlds/
    build_world.py  # starts Isaac + polls command file (keep running)
  control/
    publish_joint_commands.py   # only control file — writes JSON commands
  scripts/
    launch_world.sh
    launch_control.sh           # does NOT kill Isaac, no ROS
```

## Why not ROS2 bridge?

On this host the Isaac ROS2 bridge fails to load (`libament_index_cpp.so` missing).
Control uses a JSON command file instead (same idea: external process → commands → world).

## Workflow

**Terminal 1 — start world once:**
```bash
/workspace/projects/piper_chess/scripts/launch_world.sh
```

**Terminal 2 — move the arm (Isaac keeps running):**
```bash
/workspace/projects/piper_chess/scripts/launch_control.sh --wave
/workspace/projects/piper_chess/scripts/launch_control.sh --once
/workspace/projects/piper_chess/scripts/launch_control.sh --once --positions 0,0.5,-0.5,0,0.5,0
```

Command file: `/tmp/piper_joint_commands.json`
