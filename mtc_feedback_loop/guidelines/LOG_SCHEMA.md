# LOG_SCHEMA — Isaac / MTC feedback per iteration

Root: `mtc_feedback_loop/isaac_feedback_logs/iter_NNNN/`

All paths below are relative to that directory. Prefer **`latest/`** symlink when reading the newest run.

---

## File order (read in this order)

| File | Writer | Purpose |
|------|--------|---------|
| `00_meta.json` | `iteration_control.py start` | Iteration id, timestamps, MTC C++/YAML touch points |
| `01_goal.json` | start | Task type, squares, success criteria checklist |
| `02_scene_snapshot_start.json` | Isaac FeedbackRecorder | Arm joints + every chess piece world pose at t0 |
| `03_isaac_joint_commands.jsonl` | Isaac | One JSON object per sample: commanded joints |
| `04_isaac_joint_states.jsonl` | Isaac | One JSON object per sample: feedback joints |
| `05_scene_snapshot_end.json` | Isaac (on finalize) | Same schema as start, at t_end |
| `06_trajectory_summary.json` | Isaac (on finalize) | Compact stats + **scene_delta** (did the piece move?) |
| `07_mtc_result.json` | `iteration_control.py stop` | plan_ok / execute_ok / log excerpt |
| `08_verdict.json` | stop (draft) or agent | **solved?** + next_actions for code edits |
| `09_agent_notes.md` | agent | Free-form hypothesis and patch plan |

Control channel (not an iter file): `_control/active_iteration.json`.

---

## `02` / `05` scene snapshot schema

```json
{
  "t": "2026-08-10T09:00:00+00:00",
  "joints": {"joint1": 0.0, "joint2": 0.6, "joint7": 0.035},
  "pieces": {
    "Wp_pawn_3": {"x": 0.275, "y": -0.025, "z": 0.02, "square_guess": "d2"}
  },
  "board": {"center_x": 0.35, "center_y": 0.0, "square": 0.05, "thickness": 0.02}
}
```

- Piece keys match USD prim names under `/World/ChessSet` (`Wp_pawn_*`, `W_*`, `B_*`, `Bp_*`).
- `square_guess` is the nearest file-rank label from board layout (a1–h8); use for semantic checks, not physics truth.

---

## `03` / `04` jsonl line schema

```json
{"t": 12.345, "seq": 42, "joints": {"joint1": 0.1, "joint2": 0.5, "joint7": 0.0}}
```

- `t` — seconds since iteration start (Isaac wall/sim-ish monotonic).
- Sparse OK: recorder may downsample to `sample_hz` (default 20).
- Empty files ⇒ bridge not receiving / not publishing — fix T0/T1 before editing MTC.

---

## `06_trajectory_summary.json` (agent-critical)

```json
{
  "duration_s": 18.2,
  "command_samples": 360,
  "state_samples": 360,
  "joint_command_span": {"joint1": {"min": -0.1, "max": 0.5}, "...": {}},
  "gripper": {"min_joint7": 0.0, "max_joint7": 0.035, "closed_seen": true},
  "scene_delta": {
    "target_square": "d2",
    "target_piece": "Wp_pawn_3",
    "start_xyz": [0.27, -0.02, 0.02],
    "end_xyz": [0.27, -0.02, 0.05],
    "displacement_m": 0.03,
    "target_piece_moved": true,
    "moved_threshold_m": 0.015
  }
}
```

**Semantic success signal:** `scene_delta.target_piece_moved`.  
MoveIt `execute_ok` alone is **not** sufficient (open-loop JTC).

---

## `08_verdict.json`

```json
{
  "solved": false,
  "plan_ok": true,
  "execute_ok": true,
  "semantic_piece_moved": false,
  "reasons": ["Execute OK but piece did not leave d2"],
  "next_actions": ["Tune descend_distance / grasp_width in pick_task.yaml", "..."],
  "primary_files": [".../pick_task.cpp", ".../pick_task.yaml"]
}
```

Agent loop exits only when `solved: true` (or human override).
