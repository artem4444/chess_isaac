#!/usr/bin/env python3
"""
Build the PiPER chess world and poll joint commands from a JSON file.

No ROS2 bridge required. External control (does not restart this process):

  python3 control/publish_joint_commands.py --wave
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

_ROOT = Path(os.environ.get("PIPER_CHESS_ROOT", Path(__file__).resolve().parents[1]))
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

from common.paths import DEFAULT_WORLD_USD, JOINT_CMD_FILE, PROJECT_ROOT  # noqa: E402
from common.scene import log, poll_joint_command_file, setup_world  # noqa: E402


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Build PiPER chess Isaac Sim world")
    p.add_argument("--headless", action="store_true")
    p.add_argument("--chess", choices=("simple", "open"), default="simple")
    p.add_argument(
        "--save",
        type=str,
        default=str(DEFAULT_WORLD_USD),
        help="USD output path (empty string to skip)",
    )
    p.add_argument("--no-play", action="store_true", help="Build/save then exit")
    p.add_argument(
        "--physics",
        action="store_true",
        help="Enable PhysX timeline play (may crash on this host)",
    )
    return p.parse_args()


def main() -> int:
    args = parse_args()
    os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")
    log(f"PROJECT_ROOT={PROJECT_ROOT}")

    from isaacsim import SimulationApp

    log("Starting SimulationApp...")
    simulation_app = SimulationApp(
        {
            "renderer": "RaytracedLighting",
            "headless": args.headless,
            "width": 1280,
            "height": 720,
        }
    )
    log("SimulationApp ready")

    import omni.timeline

    save_path = Path(args.save) if args.save else None
    if save_path and not save_path.is_absolute():
        save_path = PROJECT_ROOT / save_path

    try:
        info = setup_world(simulation_app, chess=args.chess, save_path=save_path)
        piper_path = info["piper_path"]
        log(f"World ready piper={piper_path}")
    except Exception as e:
        log(f"ERROR: {e}")
        simulation_app.close()
        return 1

    if args.no_play:
        log("Done (--no-play)")
        simulation_app.close()
        return 0

    timeline = omni.timeline.get_timeline_interface()
    if args.physics:
        log("Starting timeline (PhysX)...")
        timeline.play()
    else:
        log("Visual mode: posing via joint state/drive targets (no ROS).")

    # Clear stale commands
    try:
        if JOINT_CMD_FILE.exists():
            JOINT_CMD_FILE.unlink()
    except OSError:
        pass

    log(f"Polling joint commands from {JOINT_CMD_FILE}")
    log("Control (other terminal — does not kill this process):")
    log("  python3 /workspace/projects/piper_chess/control/publish_joint_commands.py --wave")

    last_seq = -1
    while simulation_app.is_running():
        try:
            last_seq = poll_joint_command_file(piper_path, last_seq)
        except Exception as e:
            log(f"Command poll warning: {e}")
        simulation_app.update()
        if args.headless and timeline.get_current_time() > 3.0:
            break

    timeline.stop()
    simulation_app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
