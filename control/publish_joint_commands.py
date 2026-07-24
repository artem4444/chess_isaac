#!/usr/bin/env python3
"""
Send joint commands to a RUNNING Isaac world (no ROS, no Kit restart).

Writes /tmp/piper_joint_commands.json which build_world.py polls each frame.

Examples:
  python3 control/publish_joint_commands.py --once
  python3 control/publish_joint_commands.py --wave --rate 10
  python3 control/publish_joint_commands.py --once --positions 0,0.5,-0.5,0,0.5,0
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Sequence

ARM_JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
HOME_ARM_POSITIONS = (0.0, 0.6, -0.8, 0.0, 0.6, 0.0)
DEFAULT_CMD_FILE = Path(os.environ.get("PIPER_JOINT_CMD_FILE", "/tmp/piper_joint_commands.json"))


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Publish Piper joint commands via JSON file")
    p.add_argument("--file", type=Path, default=DEFAULT_CMD_FILE)
    p.add_argument("--positions", type=str, default="", help="6 comma-separated radians")
    p.add_argument("--once", action="store_true")
    p.add_argument("--wave", action="store_true")
    p.add_argument("--rate", type=float, default=10.0)
    p.add_argument("--duration", type=float, default=0.0, help="0 = forever")
    return p.parse_args()


def parse_positions(text: str) -> list[float]:
    if not text.strip():
        return list(HOME_ARM_POSITIONS)
    vals = [float(x) for x in text.split(",")]
    if len(vals) != len(ARM_JOINT_NAMES):
        raise SystemExit(f"--positions needs {len(ARM_JOINT_NAMES)} values, got {len(vals)}")
    return vals


def wave_positions(t: float) -> list[float]:
    return [
        0.4 * math.sin(t * 0.7),
        HOME_ARM_POSITIONS[1] + 0.25 * math.sin(t * 0.5),
        HOME_ARM_POSITIONS[2] + 0.2 * math.sin(t * 0.6 + 1.0),
        0.3 * math.sin(t * 0.9),
        HOME_ARM_POSITIONS[4] + 0.25 * math.sin(t * 0.8 + 0.5),
        0.5 * math.sin(t * 1.1),
    ]


def write_command(path: Path, positions: Sequence[float], seq: int) -> None:
    payload = {
        "seq": seq,
        "names": list(ARM_JOINT_NAMES),
        "positions": [float(x) for x in positions],
        "stamp": time.time(),
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload), encoding="utf-8")
    os.replace(tmp, path)
    print(
        f"→ {path} seq={seq} pos={[round(p, 3) for p in payload['positions']]}",
        flush=True,
    )


def main() -> int:
    args = parse_args()
    base = parse_positions(args.positions)
    seq = 0

    if args.once and not args.wave:
        write_command(args.file, base, seq)
        return 0

    rate = max(args.rate, 0.1)
    period = 1.0 / rate
    t0 = time.time()
    print(f"Writing {args.file} at {rate} Hz (wave={args.wave}). Ctrl+C to stop.", flush=True)
    try:
        while True:
            now = time.time() - t0
            if args.duration > 0 and now >= args.duration:
                break
            positions = wave_positions(now) if args.wave else base
            write_command(args.file, positions, seq)
            seq += 1
            time.sleep(period)
    except KeyboardInterrupt:
        print("\nStopped.", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
