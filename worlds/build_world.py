#!/usr/bin/env python3
"""
Build the PiPER chess world.

Default: poll joint commands from a JSON file (no ROS).

ROS + PhysX + OmniGraph (preferred for ArticulationRoot / TopicBasedSystem):

  ./scripts/launch_world.sh --ros --physics

  OmniGraph: ROS2SubscribeJointState → ArticulationController
             ROS2PublishJointState ← PhysX articulation
  Topics: /isaac_joint_commands, /isaac_joint_states

ROS visual-only (no PhysX Play; Python rclpy FK bridge):

  ./scripts/launch_world.sh --ros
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
from common.scene import (  # noqa: E402
    log,
    poll_joint_command_file,
    setup_ros_bridge,
    setup_world,
    tick_ros_bridge,
)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Build PiPER chess Isaac Sim world")
    p.add_argument("--headless", action="store_true")
    p.add_argument(
        "--chess",
        choices=("simple", "open"),
        default="open",
        help="Chess visuals: open=ASWF OpenChessSet (realistic), simple=cube placeholders",
    )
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
        help="Enable PhysX timeline play (required for OmniGraph ArticulationController)",
    )
    p.add_argument(
        "--ros",
        action="store_true",
        help="Enable ROS2 joint bridge (isaac_joint_states / isaac_joint_commands)",
    )
    p.add_argument(
        "--ros-self-test",
        action="store_true",
        help="After ROS bridge starts, run an in-process command/state self-test (rclpy path only)",
    )
    return p.parse_args()


def _check_ros_env() -> None:
    lib = os.environ.get("LD_LIBRARY_PATH", "")
    if "isaacsim.ros2.core" not in lib and "isaacsim.ros2.bridge" not in lib and not os.environ.get("ROS_DISTRO"):
        log(
            "WARNING: Isaac ROS env may be unset. Source scripts/setup_isaac_ros_env.sh "
            "before launch (launch_world.sh does this)."
        )


def main() -> int:
    args = parse_args()
    os.environ.setdefault("OMNI_KIT_ALLOW_ROOT", "1")
    log(f"PROJECT_ROOT={PROJECT_ROOT}")

    use_omnigraph = bool(args.ros and args.physics)
    use_rclpy = bool(args.ros and not args.physics)

    if args.ros:
        _check_ros_env()
        if use_omnigraph:
            log("ROS+PhysX: OmniGraph Subscribe/Publish JointState + ArticulationController")
        else:
            log("ROS visual mode: Python rclpy bridge (no PhysX Play)")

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

    save_path = Path(args.save) if args.save else None
    if save_path and not save_path.is_absolute():
        save_path = PROJECT_ROOT / save_path

    try:
        info = setup_world(
            simulation_app,
            chess=args.chess,
            save_path=save_path,
            use_physics=bool(args.physics),
        )
        piper_path = info["piper_path"]
        articulation_path = info.get("articulation_path", piper_path)
        log(f"World ready piper={piper_path} articulation={articulation_path}")
    except Exception as e:
        log(f"ERROR: {e}")
        simulation_app.close()
        return 1

    ros_bridge = None
    og_graph_path = None
    if use_omnigraph:
        try:
            og_graph_path = setup_ros_bridge(
                simulation_app, articulation_path, use_playback_tick=True
            )
            simulation_app.update()
        except Exception as e:
            log(f"ERROR: OmniGraph ROS2 bridge setup failed: {e}")
            import traceback

            traceback.print_exc()
            simulation_app.close()
            return 1
    elif use_rclpy:
        try:
            from common.ros_control import RosJointBridge, enable_ros2_bridge, run_self_test

            enable_ros2_bridge(simulation_app)
            ros_bridge = RosJointBridge(piper_path)
            simulation_app.update()
            if args.ros_self_test:
                ok = run_self_test(ros_bridge, piper_path)
                log(f"ROS self-test {'PASSED' if ok else 'FAILED'}")
                if not ok:
                    simulation_app.close()
                    return 1
        except Exception as e:
            log(f"ERROR: ROS2 bridge setup failed: {e}")
            import traceback

            traceback.print_exc()
            simulation_app.close()
            return 1

    if args.no_play:
        log("Done (--no-play)")
        if ros_bridge:
            ros_bridge.shutdown()
        simulation_app.close()
        return 0

    import carb
    import omni.timeline

    timeline = omni.timeline.get_timeline_interface()
    settings = carb.settings.get_settings()

    if not args.physics:
        settings.set("/app/player/playSimulations", False)
        try:
            from isaacsim.core.simulation_manager import SimulationManager

            SimulationManager.enable_warm_start_callback(False)
        except Exception as e:
            log(f"Could not disable physics warm-start: {e}")
        log("Visual mode: posing via joint state/drive targets (no PhysX play).")
        log("DO NOT press Play unless you intended --physics.")
    else:
        settings.set("/app/player/playSimulations", True)
        log("Starting timeline (PhysX)...")
        timeline.play()
        # Warm articulations a few frames before ROS commands arrive.
        for _ in range(10):
            simulation_app.update()

    if not args.ros:
        try:
            if JOINT_CMD_FILE.exists():
                JOINT_CMD_FILE.unlink()
        except OSError:
            pass
        log(f"Polling joint commands from {JOINT_CMD_FILE}")
        log("Control (other terminal — does not kill this process):")
        log("  python3 /workspace/project/chess_isaac/control/publish_joint_commands.py --wave")
    elif use_omnigraph:
        log("ROS2 OmniGraph+PhysX: /isaac_joint_commands → ArticulationController → /isaac_joint_states")
        log("Ready for topic_based_ros2_control")
    else:
        log("ROS2 mode: /isaac_joint_commands → USD targets → /isaac_joint_states")
        log("Ready for topic_based_ros2_control")

    last_seq = -1
    play_warn_count = 0
    while simulation_app.is_running():
        if not args.physics and timeline.is_playing():
            timeline.stop()
            play_warn_count += 1
            if play_warn_count <= 3:
                log("Blocked Play button — relaunch with --physics for PhysX/OmniGraph.")
        if use_omnigraph:
            # OnPlaybackTick drives the graph; keep play alive.
            if not timeline.is_playing():
                timeline.play()
        elif ros_bridge is not None:
            try:
                ros_bridge.spin_once()
            except Exception as e:
                log(f"ROS spin warning: {e}")
        else:
            try:
                last_seq = poll_joint_command_file(piper_path, last_seq)
            except Exception as e:
                log(f"Command poll warning: {e}")
        simulation_app.update()
        if args.headless and timeline.get_current_time() > 5.0:
            break

    timeline.stop()
    if ros_bridge:
        ros_bridge.shutdown()
    simulation_app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
