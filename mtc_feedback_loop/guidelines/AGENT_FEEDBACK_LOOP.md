# Agent feedback loop — redact MTC until Isaac task succeeds

Instructional contract for an AI agent that **edits the Piper MTC task tree** (C++/YAML), **runs one execution iteration** against Isaac Sim, **reads structured Isaac feedback**, and repeats until the task is solved.

Related code:

| Area | Path |
|------|------|
| Isaac world + joint bridge + **FeedbackRecorder** | `chess_isaac/piper_chess_world.py` |
| This loop | `chess_isaac/mtc_feedback_loop/` |
| Log schema | [`LOG_SCHEMA.md`](LOG_SCHEMA.md) |
| MTC pick tree | `ros2-workspaces/multi_arm_ws/src/piper_mtc/src/pick_task.cpp` |
| MTC pick+place tree | `.../pick_and_place_task.cpp` |
| Shared execute helper | `.../mtc_task_common.cpp` |
| Board / squares | `.../chess_scene.cpp` |
| Tunables | `.../config/pick_task.yaml`, `pick_and_place_task.yaml` |

Default task: **pick white pawn on `d2`**. Optional: **pick_place** `d2` → `d3`.

---

## 0. Definition of done

An iteration is **solved** only when `isaac_feedback_logs/latest/08_verdict.json` has:

```json
"solved": true
```

That requires **all** of:

1. `plan_ok: true` — MTC found a solution  
2. `execute_ok: true` — `ExecuteTaskSolution` finished with MoveIt SUCCESS  
3. `semantic_piece_moved: true` — Isaac scene delta shows the target piece left its start square (see `06_trajectory_summary.json`)

Do **not** stop because MoveIt said execute succeeded alone. Controllers are open-loop; the arm can “succeed” without grasping.

---

## 1. Steady-state terminals (bring up once)

Use a shared ROS env in every shell:

```bash
source /opt/ros/humble/setup.bash
source /workspace/project/ros2-workspaces/multi_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

### T0 — Isaac (leave running)

```bash
/workspace/project/chess_isaac/scripts/launch_world.sh --ros --physics
tail -f /tmp/piper_chess_world.log
```

Wait for: `Ready for topic_based_ros2_control`.  
Window: **Isaac Sim Python 6.0.1**. Keep timeline playing (`--physics` starts it).

Confirm FeedbackRecorder is alive (log line after ready):  
`FeedbackRecorder watching .../isaac_feedback_logs/_control/active_iteration.json`

### T1 — ros2_control → Isaac

```bash
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=isaac_control
```

### T2 — move_group (Isaac)

```bash
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=move_group_isaac
```

### T3 — RViz (optional)

```bash
DISPLAY=:1 ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=rviz_isaac
```

Task solution topic: `/piper_pick/solution` (or `/piper_pick_place/solution`).

Do **not** restart T0–T2 every iteration unless they crashed. After an Isaac restart, **restart T1**.

---

## 2. One improvement iteration (agent cycle)

```text
┌─────────────────────────────────────────────────────────────┐
│  A. READ latest/08_verdict.json (+ 06, 07, 02↔05)         │
│  B. EDIT pick_task.cpp / YAML / chess_scene.cpp             │
│  C. BUILD piper_mtc                                         │
│  D. RUN one logged execution (start → MTC → stop)           │
│  E. READ new verdict → if not solved, goto A                │
└─────────────────────────────────────────────────────────────┘
```

### A — Read feedback (always start here)

```bash
L=/workspace/project/chess_isaac/mtc_feedback_loop/isaac_feedback_logs/latest
cat "$L/08_verdict.json"
cat "$L/06_trajectory_summary.json"
cat "$L/07_mtc_result.json"
# optional deep dive:
# head/tail jsonl, diff scene snapshots
python3 - <<'PY'
import json
from pathlib import Path
L=Path("/workspace/project/chess_isaac/mtc_feedback_loop/isaac_feedback_logs/latest")
a=json.loads((L/"02_scene_snapshot_start.json").read_text())
b=json.loads((L/"05_scene_snapshot_end.json").read_text())
print("start joints", a.get("joints"))
print("end joints", b.get("joints"))
print("pieces start", {k:v for k,v in (a.get("pieces") or {}).items() if "pawn" in k})
print("pieces end", {k:v for k,v in (b.get("pieces") or {}).items() if "pawn" in k})
PY
```

Use `next_actions` in `08_verdict.json` as the first hypothesis list. Confirm against raw evidence in `06`/`07` before editing.

### B — Edit the tree (what to change)

| Failure mode | Prefer editing |
|--------------|----------------|
| Plan fails early (`current` / `mid`) | `pick_task.yaml` collision spawn flags; `mid` named state; scene dims |
| Plan fails at hover / above object | `hover_z_offset`, `hover_orientation_mode`, square pose in `chess_scene.cpp` |
| Plan fails at descend (Cartesian) | `descend_distance` (must fit under hover + piece height) |
| Plan fails at close / attach | `grasp_width`, `pre_grasp_extra`, gripper stages in `pick_task.cpp` |
| Execute fails | Controllers / Isaac bridge (T0/T1) — not MTC geometry first |
| Execute OK, piece unmoved | Grasp depth/width/orientation; retreat; wrong `target_square` |
| Piece nudged but not lifted | Close timing vs descend; attach link; gripper mimic |

**Primary files** (also listed in every `00_meta.json`):

- `src/piper_mtc/src/pick_task.cpp` — stage graph  
- `src/piper_mtc/config/pick_task.yaml` — numeric tunables (fastest iteration)  
- `src/piper_mtc/src/mtc_task_common.cpp` — controllers / execute wiring  
- `src/piper_mtc/src/chess_scene.cpp` — square → pose  

Write intent into `09_agent_notes.md` before/after the patch.

### C — Build

```bash
source /opt/ros/humble/setup.bash
cd /workspace/project/ros2-workspaces/multi_arm_ws
colcon build --symlink-install --packages-select piper_mtc
source install/setup.bash
```

### D — Launch one logged MTC execution

**Preferred (wraps start/stop + log scrape):**

```bash
# T0, T1, T2 already up
TASK=pick TARGET_SQUARE=d2 EXECUTE=true \
  /workspace/project/chess_isaac/mtc_feedback_loop/scripts/run_mtc_iteration.sh
```

Pick-and-place:

```bash
TASK=pick_place TARGET_SQUARE=d2 PLACE_SQUARE=d3 EXECUTE=true \
  /workspace/project/chess_isaac/mtc_feedback_loop/scripts/run_mtc_iteration.sh
```

**Manual equivalent:**

```bash
CTRL=/workspace/project/chess_isaac/mtc_feedback_loop/scripts/iteration_control.py
$CTRL start --task pick --target-square d2
# wait ~1s for 02_scene_snapshot_start.json
ros2 launch multi_arm_bringup robot.launch.py \
  robot:=piper_gripper mode:=mtc use_isaac:=true execute:=true
# after node exits:
$CTRL stop --plan-ok true --execute-ok false --mtc-log-excerpt "..."
```

Plan only, then execute via service:

```bash
$CTRL start --task pick --target-square d2
ros2 launch multi_arm_bringup robot.launch.py \
  robot:=piper_gripper mode:=mtc use_isaac:=true execute:=false
ros2 service call /piper_pick/plan std_srvs/srv/Trigger
ros2 service call /piper_pick/execute std_srvs/srv/Trigger
$CTRL stop --plan-ok ... --execute-ok ...
```

### E — Decide

```bash
python3 /workspace/project/chess_isaac/mtc_feedback_loop/scripts/iteration_control.py status
cat /workspace/project/chess_isaac/mtc_feedback_loop/isaac_feedback_logs/latest/08_verdict.json
```

- If `solved: true` → stop. Optionally set human-confirmed notes in `09_agent_notes.md`.  
- Else → return to **A** with a **new** hypothesis (do not repeat the same YAML tweak blindly).  
- Override draft verdict only with evidence:

```bash
python3 .../iteration_control.py verdict --solved false --reason "piece slid but grasp failed" --notes "..."
```

---

## 3. How Isaac feedback is produced

```text
iteration_control.py start
    → writes _control/active_iteration.json  status=recording
    → creates iter_NNNN/{00_meta,01_goal,09_agent_notes}

piper_chess_world.py FeedbackRecorder (each Kit frame)
    → on rising edge: 02_scene_snapshot_start.json
    → while recording: append 03_commands.jsonl + 04_states.jsonl
    → samples piece world poses + USD/ROS joints

iteration_control.py stop
    → writes 07_mtc_result.json
    → sets status=finalize

FeedbackRecorder
    → writes 05_scene_snapshot_end.json
    → writes 06_trajectory_summary.json (includes scene_delta)
    → acks idle

stop drafts 08_verdict.json from plan/execute + scene_delta
```

**All Isaac→disk feedback for this loop is owned by `piper_chess_world.py`.**  
Topic feedback to ros2_control remains `/isaac_joint_states`; the loop **mirrors** that (and commands + scene) into `isaac_feedback_logs/`.

---

## 4. Interpreting signals (quick triage)

| Evidence | Likely cause | Agent action |
|----------|--------------|--------------|
| `03`/`04` empty | Isaac/T1 bridge down | Fix T0/T1; do not edit MTC |
| `plan_ok: false` | Stage constraints / IK | Edit tree or YAML; read excerpt |
| `execute_ok: false`, commands flowing | Controller / action | Check `list_controllers`, move_group |
| `execute_ok: true`, `target_piece_moved: false` | Grasp/geometry | Tune descend/grasp; edit pick sequence |
| `target_piece_moved: true`, place wrong | Place stages / square | `pick_and_place_task.*` |
| Gripper `closed_seen: false` | Gripper never commanded closed | Gripper stages / `grasp_width` |

Displacement threshold defaults to **1.5 cm** (`moved_threshold_m` in summary).

---

## 5. Safety / hygiene

- One Kit instance only. Isaac restart recipe: `units_run.md` § T0 restart, then restart T1.  
- One feedback recording at a time (`iteration_control.py status`).  
- Rebuild `piper_mtc` after every C++/YAML change before the next `run_mtc_iteration.sh`.  
- Do not commit huge `iter_*/03_*.jsonl` dumps unless asked; `latest` is enough for the agent.  
- Prefer YAML numeric edits first; change C++ stage graph when the structure is wrong, not for 5 mm tweaks.

---

## 6. Minimal cheat-sheet

```bash
# Bring-up (once)
./scripts/launch_world.sh --ros --physics          # T0
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=isaac_control
ros2 launch multi_arm_bringup robot.launch.py robot:=piper_gripper mode:=move_group_isaac

# Each agent attempt
colcon build --symlink-install --packages-select piper_mtc && source install/setup.bash
TASK=pick TARGET_SQUARE=d2 \
  /workspace/project/chess_isaac/mtc_feedback_loop/scripts/run_mtc_iteration.sh
cat /workspace/project/chess_isaac/mtc_feedback_loop/isaac_feedback_logs/latest/08_verdict.json
```

Repeat until `solved: true`.
