# Isaac feedback logs (per MTC iteration)

One directory per task-tree execution iteration:

```text
iter_NNNN/
  00_meta.json
  01_goal.json
  02_scene_snapshot_start.json
  03_isaac_joint_commands.jsonl
  04_isaac_joint_states.jsonl
  05_scene_snapshot_end.json
  06_trajectory_summary.json
  07_mtc_result.json
  08_verdict.json
  09_agent_notes.md
```

- Created by `../scripts/iteration_control.py start`
- Filled by Isaac (`piper_chess_world.py` FeedbackRecorder) while `status=recording`
- Finalized on `stop` (`06_*`, then agent fills `07`/`08`/`09`)
- Symlink `latest` → most recent `iter_NNNN`

Control file: `_control/active_iteration.json` (Isaac polls this each frame).

See [`../guidelines/AGENT_FEEDBACK_LOOP.md`](../guidelines/AGENT_FEEDBACK_LOOP.md) and [`../guidelines/LOG_SCHEMA.md`](../guidelines/LOG_SCHEMA.md).
