#!/usr/bin/env python3
"""
Build the PiPER chess world.

Default: poll joint commands from a JSON file (no ROS).

ROS2 path (requires setup_isaac_ros_env.sh via launch_world.sh):

  ./scripts/launch_world.sh --ros

Publishes /isaac_joint_states and subscribes /isaac_joint_commands
(sensor_msgs/JointState) for topic_based_ros2_control/TopicBasedSystem.

Note: --physics is optional and currently crashes PhysX on this host;
ROS mode uses USD joint targets + rclpy instead of ArticulationController.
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
        help="Enable PhysX timeline play (unstable on this host; not required for --ros)",
    )
    p.add_argument(
        "--ros",
        action="store_true",
        help="Enable ROS2 joint bridge (isaac_joint_states / isaac_joint_commands)",
    )
    p.add_argument(
        "--ros-self-test",
        action="store_true",
        help="After ROS bridge starts, run an in-process command/state self-test",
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

    if args.ros:
        _check_ros_env()
        if args.physics:
            log("WARNING: --physics crashes PhysX on this host; continuing anyway")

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
        info = setup_world(simulation_app, chess=args.chess, save_path=save_path)
        piper_path = info["piper_path"]
        log(f"World ready piper={piper_path}")
    except Exception as e:
        log(f"ERROR: {e}")
        simulation_app.close()
        return 1

    ros_bridge = None
    if args.ros:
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

    # PhysX Play aborts on this host (ToolbarPlayButtonClicked → libomni.physx crash).
    # Keep simulations off unless explicitly requested with --physics.
    if not args.physics:
        settings.set("/app/player/playSimulations", False)
        try:
            from isaacsim.core.simulation_manager import SimulationManager

            SimulationManager.enable_warm_start_callback(False)
        except Exception as e:
            log(f"Could not disable physics warm-start: {e}")
        log("Visual mode: posing via joint state/drive targets (no PhysX play).")
        log("DO NOT press Play in the Isaac toolbar — it crashes PhysX on this host.")
    else:
        settings.set("/app/player/playSimulations", True)
        log("Starting timeline (PhysX)...")
        timeline.play()

    if not args.ros:
        try:
            if JOINT_CMD_FILE.exists():
                JOINT_CMD_FILE.unlink()
        except OSError:
            pass
        log(f"Polling joint commands from {JOINT_CMD_FILE}")
        log("Control (other terminal — does not kill this process):")
        log("  python3 /workspace/project/chess_isaac/control/publish_joint_commands.py --wave")
    else:
        log("ROS2 mode: /isaac_joint_commands → USD targets → /isaac_joint_states")
        log("Ready for topic_based_ros2_control")

    last_seq = -1
    play_warn_count = 0
    while simulation_app.is_running():
        # If the user hits Play in VNC, stop immediately before PhysX aborts.
        if not args.physics and timeline.is_playing():
            timeline.stop()
            play_warn_count += 1
            if play_warn_count <= 3:
                log("Blocked Play button — PhysX play crashes on this host. Use ROS/JSON commands.")
        if ros_bridge is not None:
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
