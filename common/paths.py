"""Shared constants and filesystem paths for piper_chess."""

from __future__ import annotations

import os
from pathlib import Path

PROJECT_ROOT = Path(os.environ.get("PIPER_CHESS_ROOT", Path(__file__).resolve().parents[1]))

PIPER_DESC = PROJECT_ROOT / "assets" / "piper" / "piper_description"
PIPER_URDF = PIPER_DESC / "urdf" / "piper_description.urdf"
PIPER_URDF_REL = PIPER_DESC / "urdf" / "piper_description_relmeshes.urdf"
CHESS_USD = PROJECT_ROOT / "assets" / "chess" / "OpenChessSet" / "chess_set.usda"
CHESS_PIECE_DIR = PROJECT_ROOT / "assets" / "chess" / "OpenChessSet" / "assets"
# Per-piece USD (Y-up Staunton meshes with White/Black shadingVariant).
CHESS_PIECE_USDS = {
    "pawn": CHESS_PIECE_DIR / "Pawn" / "Pawn.usd",
    "rook": CHESS_PIECE_DIR / "Rook" / "Rook.usd",
    "knight": CHESS_PIECE_DIR / "Knight" / "Knight.usd",
    "bishop": CHESS_PIECE_DIR / "Bishop" / "Bishop.usd",
    "queen": CHESS_PIECE_DIR / "Queen" / "Queen.usd",
    "king": CHESS_PIECE_DIR / "King" / "King.usd",
}
# OpenChessSet is authored for ~62.5 mm squares; scale to our 50 mm board.
CHESS_PIECE_NATIVE_SQUARE_M = 0.0625
DEFAULT_WORLD_USD = PROJECT_ROOT / "worlds" / "piper_chess_world.usd"

# Stage prims (URDF importer names the robot after <robot name="piper">)
PIPER_PRIM_PATH = "/World/piper"
CHESS_PRIM_PATH = "/World/ChessSet"
GROUND_PATH = "/World/GroundPlane"

# Layout — board in front of arm on the ground
PIPER_REACH_M = 0.626
BOARD_HALF_M = 0.20
BOARD_CENTER_X = 0.35
BOARD_CENTER_Y = 0.0
BOARD_THICKNESS = 0.02
SQUARE = 0.05  # 50 mm → 400 mm playing area

JOINT_STIFFNESS = 400.0
JOINT_DAMPING = 80.0

# AgileX Piper URDF joint names
ARM_JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
GRIPPER_JOINT_NAMES = ("joint7", "joint8")
ALL_DOF_JOINT_NAMES = ARM_JOINT_NAMES + GRIPPER_JOINT_NAMES

# Command file polled by the Isaac world (no ROS required)
JOINT_CMD_FILE = Path(os.environ.get("PIPER_JOINT_CMD_FILE", "/tmp/piper_joint_commands.json"))

# ROS 2 topics for isaacsim.ros2.bridge ↔ topic_based_ros2_control
JOINT_COMMANDS_TOPIC = "isaac_joint_commands"
JOINT_STATES_TOPIC = "isaac_joint_states"

# Neutral / folded-ish home (radians) — safe starting pose over the board
HOME_ARM_POSITIONS = (0.0, 0.6, -0.8, 0.0, 0.6, 0.0)
GRIPPER_OPEN = (0.035, -0.035)
GRIPPER_CLOSED = (0.0, 0.0)
