#!/usr/bin/env python3
"""Start / stop / status for one MTC ↔ Isaac feedback iteration.

Isaac (piper_chess_world.py) polls:
  mtc_feedback_loop/isaac_feedback_logs/_control/active_iteration.json

Usage:
  python3 iteration_control.py start --task pick --target-square d2
  python3 iteration_control.py stop --plan-ok true --execute-ok false \\
      --mtc-log-excerpt "Planning failed: ..."
  python3 iteration_control.py status
  python3 iteration_control.py verdict --solved false --reason "..."
"""

from __future__ import annotations

import argparse
import json
import os
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Optional

ROOT = Path(os.environ.get("PIPER_CHESS_ROOT", Path(__file__).resolve().parents[2]))
LOGS = Path(
    os.environ.get(
        "MTC_FEEDBACK_LOGS",
        str(ROOT / "mtc_feedback_loop" / "isaac_feedback_logs"),
    )
)
CONTROL_DIR = LOGS / "_control"
ACTIVE = CONTROL_DIR / "active_iteration.json"
LATEST = LOGS / "latest"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _read_json(path: Path) -> Optional[dict[str, Any]]:
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None


def _write_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    tmp.replace(path)


def _next_iter_id() -> str:
    LOGS.mkdir(parents=True, exist_ok=True)
    existing = sorted(LOGS.glob("iter_*"))
    n = 0
    for p in existing:
        try:
            n = max(n, int(p.name.split("_", 1)[1]))
        except (IndexError, ValueError):
            continue
    return f"iter_{n + 1:04d}"


def _parse_bool(s: str) -> bool:
    return s.strip().lower() in ("1", "true", "yes", "y", "ok", "success")


def cmd_start(args: argparse.Namespace) -> int:
    CONTROL_DIR.mkdir(parents=True, exist_ok=True)
    cur = _read_json(ACTIVE)
    if cur and cur.get("status") in ("recording", "finalize"):
        print(f"ERROR: iteration already active: {cur.get('iter_id')} status={cur.get('status')}")
        print("Run: iteration_control.py stop ...")
        return 1

    iter_id = args.iter_id or _next_iter_id()
    iter_dir = LOGS / iter_id
    if iter_dir.exists():
        print(f"ERROR: {iter_dir} already exists")
        return 1
    iter_dir.mkdir(parents=True)

    goal = {
        "task": args.task,
        "target_square": args.target_square,
        "place_square": args.place_square,
        "task_namespace": "piper_pick_place" if args.task == "pick_place" else "piper_pick",
        "success_criteria": {
            "pick": [
                "MTC plan succeeds",
                "MTC execute succeeds (MoveIt ExecuteTaskSolution)",
                f"Target piece that started on {args.target_square} leaves that square (scene delta)",
                "Gripper closed near piece during grasp window (joint7 → near closed)",
            ],
            "pick_place": [
                "All pick criteria",
                f"Piece ends near center of {args.place_square}",
                "Gripper opens at place",
            ],
        }[args.task if args.task in ("pick", "pick_place") else "pick"],
    }

    meta = {
        "iter_id": iter_id,
        "created_at": _utc_now(),
        "host": os.uname().nodename if hasattr(os, "uname") else "",
        "piper_chess_root": str(ROOT),
        "code_touch_points": [
            "ros2-workspaces/multi_arm_ws/src/piper_mtc/src/pick_task.cpp",
            "ros2-workspaces/multi_arm_ws/src/piper_mtc/src/pick_and_place_task.cpp",
            "ros2-workspaces/multi_arm_ws/src/piper_mtc/src/mtc_task_common.cpp",
            "ros2-workspaces/multi_arm_ws/src/piper_mtc/src/chess_scene.cpp",
            "ros2-workspaces/multi_arm_ws/src/piper_mtc/config/pick_task.yaml",
            "ros2-workspaces/multi_arm_ws/src/piper_mtc/config/pick_and_place_task.yaml",
        ],
    }
    _write_json(iter_dir / "00_meta.json", meta)
    _write_json(iter_dir / "01_goal.json", goal)
    (iter_dir / "09_agent_notes.md").write_text(
        "# Agent notes\n\n_Fill after reading 08_verdict.json: hypothesis, files edited, next experiment._\n",
        encoding="utf-8",
    )

    active = {
        "status": "recording",
        "iter_id": iter_id,
        "iter_dir": str(iter_dir.resolve()),
        "goal": goal,
        "started_at": _utc_now(),
        "sample_hz": float(args.sample_hz),
        "isaac_ack": None,
    }
    _write_json(ACTIVE, active)

    if LATEST.is_symlink() or LATEST.exists():
        LATEST.unlink()
    LATEST.symlink_to(iter_id)

    print(iter_id)
    print(f"dir={iter_dir}")
    print(f"control={ACTIVE}")
    print("Isaac will start recording on next frame (piper_chess_world FeedbackRecorder).")
    return 0


def cmd_stop(args: argparse.Namespace) -> int:
    cur = _read_json(ACTIVE)
    if not cur or cur.get("status") not in ("recording", "finalize"):
        print("ERROR: no active recording")
        return 1

    iter_dir = Path(cur["iter_dir"])
    mtc_result = {
        "recorded_at": _utc_now(),
        "plan_ok": _parse_bool(args.plan_ok) if args.plan_ok is not None else None,
        "execute_ok": _parse_bool(args.execute_ok) if args.execute_ok is not None else None,
        "mtc_log_excerpt": args.mtc_log_excerpt or "",
        "solution_topic": (
            "/piper_pick_place/solution"
            if (cur.get("goal") or {}).get("task") == "pick_place"
            else "/piper_pick/solution"
        ),
        "services": {
            "plan": "/piper_pick/plan",
            "execute": "/piper_pick/execute",
        },
        "notes": args.notes or "",
    }
    _write_json(iter_dir / "07_mtc_result.json", mtc_result)

    cur["status"] = "finalize"
    cur["finalize_requested_at"] = _utc_now()
    cur["mtc_result"] = mtc_result
    _write_json(ACTIVE, cur)

    # Wait for Isaac to write 06_trajectory_summary.json (or timeout).
    deadline = time.time() + float(args.wait_s)
    summary = iter_dir / "06_trajectory_summary.json"
    while time.time() < deadline:
        if summary.is_file():
            break
        time.sleep(0.25)

    # Auto-draft verdict if not present (agent may overwrite).
    verdict_path = iter_dir / "08_verdict.json"
    if not verdict_path.is_file():
        traj = _read_json(summary) or {}
        scene_delta = traj.get("scene_delta") or {}
        piece_moved = bool(scene_delta.get("target_piece_moved"))
        plan_ok = mtc_result.get("plan_ok")
        exec_ok = mtc_result.get("execute_ok")
        solved = bool(plan_ok and exec_ok and piece_moved)
        reasons = []
        if plan_ok is False:
            reasons.append("MTC planning failed")
        if exec_ok is False:
            reasons.append("MTC execute failed (trajectory / ExecuteTaskSolution)")
        if plan_ok and exec_ok and not piece_moved:
            reasons.append(
                "Execute reported OK but target piece did not leave start square "
                "(open-loop / grasp / geometry mismatch — edit MTC tree or YAML)"
            )
        if solved:
            reasons.append("Plan+execute OK and target piece moved off start square")
        _write_json(
            verdict_path,
            {
                "solved": solved,
                "plan_ok": plan_ok,
                "execute_ok": exec_ok,
                "semantic_piece_moved": piece_moved,
                "reasons": reasons,
                "next_actions": _suggest_next(plan_ok, exec_ok, piece_moved, scene_delta),
                "primary_files": meta_code_touch_points(iter_dir),
                "drafted_at": _utc_now(),
            },
        )

    cur = _read_json(ACTIVE) or cur
    cur["status"] = "idle"
    cur["stopped_at"] = _utc_now()
    _write_json(ACTIVE, cur)
    print(f"stopped {cur.get('iter_id')}")
    print(f"read: {iter_dir}/08_verdict.json")
    return 0


def meta_code_touch_points(iter_dir: Path) -> list:
    meta = _read_json(iter_dir / "00_meta.json") or {}
    return list(meta.get("code_touch_points") or [])


def _suggest_next(
    plan_ok: Optional[bool],
    exec_ok: Optional[bool],
    piece_moved: bool,
    scene_delta: dict,
) -> list[str]:
    tips: list[str] = []
    if plan_ok is False:
        tips += [
            "Read MTC explainFailure / log excerpt in 07_mtc_result.json",
            "Fix stage that fails first (often hover IK, descend Cartesian, or mid collisions)",
            "Tune pick_task.yaml: hover_z_offset, descend_distance, grasp_width, pre_grasp_extra",
            "Rebuild: colcon build --packages-select piper_mtc --symlink-install",
        ]
    elif exec_ok is False:
        tips += [
            "Check controllers: ros2 control list_controllers",
            "Confirm /isaac_joint_commands moving during execute",
            "Inspect 03/04 jsonl for stalled or empty streams",
            "Ensure T1 isaac_control + T4 move_group_isaac are up",
        ]
    elif not piece_moved:
        tips += [
            "Grasp geometry wrong: adjust descend_distance / grasp_width / hover_orientation_mode",
            "Compare 02 vs 05 scene snapshots — which piece, how far did it move?",
            "Verify target_square matches Isaac piece (d2 white pawn)",
            "Edit pick sequence stages in pick_task.cpp (approach → descend → close → attach → retreat)",
        ]
        if scene_delta.get("nearest_piece_to_target"):
            tips.append(f"Nearest piece detail: {scene_delta.get('nearest_piece_to_target')}")
    else:
        tips.append("Task appears solved — confirm visually in Isaac, then stop iterating.")
    return tips


def cmd_verdict(args: argparse.Namespace) -> int:
    cur = _read_json(ACTIVE)
    iter_dir = Path(args.iter_dir) if args.iter_dir else None
    if iter_dir is None:
        if LATEST.exists():
            iter_dir = LATEST.resolve()
        elif cur and cur.get("iter_dir"):
            iter_dir = Path(cur["iter_dir"])
        else:
            print("ERROR: no latest iteration")
            return 1
    data = {
        "solved": _parse_bool(args.solved),
        "reasons": [args.reason] if args.reason else [],
        "author": "agent",
        "updated_at": _utc_now(),
    }
    existing = _read_json(iter_dir / "08_verdict.json") or {}
    existing.update(data)
    _write_json(iter_dir / "08_verdict.json", existing)
    if args.notes:
        notes = iter_dir / "09_agent_notes.md"
        notes.write_text(notes.read_text(encoding="utf-8") + "\n" + args.notes + "\n", encoding="utf-8")
    print(f"wrote {iter_dir}/08_verdict.json")
    return 0


def cmd_status(_: argparse.Namespace) -> int:
    cur = _read_json(ACTIVE)
    print(json.dumps(cur or {"status": "idle"}, indent=2))
    if LATEST.exists():
        print(f"latest -> {LATEST.resolve()}")
    return 0


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("start", help="Create iter_NNNN and begin Isaac recording")
    s.add_argument("--task", choices=("pick", "pick_place"), default="pick")
    s.add_argument("--target-square", default="d2")
    s.add_argument("--place-square", default="d3")
    s.add_argument("--sample-hz", type=float, default=20.0)
    s.add_argument("--iter-id", default="")
    s.set_defaults(func=cmd_start)

    s = sub.add_parser("stop", help="Finalize Isaac logs + draft verdict")
    s.add_argument("--plan-ok", default=None)
    s.add_argument("--execute-ok", default=None)
    s.add_argument("--mtc-log-excerpt", default="")
    s.add_argument("--notes", default="")
    s.add_argument("--wait-s", type=float, default=15.0)
    s.set_defaults(func=cmd_stop)

    s = sub.add_parser("verdict", help="Overwrite/merge 08_verdict.json")
    s.add_argument("--solved", required=True)
    s.add_argument("--reason", default="")
    s.add_argument("--notes", default="")
    s.add_argument("--iter-dir", default="")
    s.set_defaults(func=cmd_verdict)

    s = sub.add_parser("status", help="Show active_iteration.json")
    s.set_defaults(func=cmd_status)

    args = p.parse_args()
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
