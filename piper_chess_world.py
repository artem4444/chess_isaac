#!/usr/bin/env python3
"""
PiPER + chess Isaac Sim world — PhysX + OmniGraph ROS bridge.

Builds ground, Piper arm (URDF), chess board, and OpenChessSet pieces (with
PhysX mass/collision), then runs PhysX with OmniGraph:
/isaac_joint_commands → ArticulationController → /isaac_joint_states.

Launch:
  ./scripts/launch_world.sh --ros --physics
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import tempfile
from pathlib import Path
from typing import Any, Optional, Sequence

# ---------------------------------------------------------------------------
# Logging
# ---------------------------------------------------------------------------

def log(msg: str) -> None:
    print(f"[piper_chess] {msg}", flush=True)


# ---------------------------------------------------------------------------
# Paths & constants
# ---------------------------------------------------------------------------

PROJECT_ROOT = Path(os.environ.get("PIPER_CHESS_ROOT", Path(__file__).resolve().parent))

PIPER_DESC = PROJECT_ROOT / "assets" / "piper" / "piper_description"
PIPER_URDF = PIPER_DESC / "urdf" / "piper_description.urdf"
PIPER_URDF_REL = PIPER_DESC / "urdf" / "piper_description_relmeshes.urdf"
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

# Realistic PhysX — weighted tournament Staunton (kg) + wood/felt contact.
CHESS_PIECE_MASS_KG = {
    "king": 0.016,
    "queen": 0.014,
    "rook": 0.010,
    "bishop": 0.008,
    "knight": 0.008,
    "pawn": 0.0055,
}
# Wood board ≈ 0.4×0.4×0.02 m at ~650 kg/m³ (static collider; mass unused).
BOARD_DENSITY_KG_M3 = 650.0
# Board wood vs piece (felt/plastic foot): moderate friction, low bounce.
BOARD_STATIC_FRICTION = 0.45
BOARD_DYNAMIC_FRICTION = 0.35
BOARD_RESTITUTION = 0.04
PIECE_STATIC_FRICTION = 0.40
PIECE_DYNAMIC_FRICTION = 0.30
PIECE_RESTITUTION = 0.06

JOINT_STIFFNESS = 400.0
JOINT_DAMPING = 80.0

# AgileX Piper URDF joint names
ARM_JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
GRIPPER_JOINT_NAMES = ("joint7", "joint8")
ALL_DOF_JOINT_NAMES = ARM_JOINT_NAMES + GRIPPER_JOINT_NAMES

# ROS 2 topics for isaacsim.ros2.bridge ↔ topic_based_ros2_control
JOINT_COMMANDS_TOPIC = "isaac_joint_commands"
JOINT_STATES_TOPIC = "isaac_joint_states"

# MTC ↔ Isaac agent feedback loop (one folder per task-tree execution)
FEEDBACK_ROOT = PROJECT_ROOT / "mtc_feedback_loop"
FEEDBACK_LOGS = Path(
    os.environ.get("MTC_FEEDBACK_LOGS", str(FEEDBACK_ROOT / "isaac_feedback_logs"))
)
FEEDBACK_CONTROL = FEEDBACK_LOGS / "_control" / "active_iteration.json"
FEEDBACK_MOVED_THRESHOLD_M = 0.015


# ---------------------------------------------------------------------------
# Joint state read (feedback logs; OmniGraph drives the arm)
# ---------------------------------------------------------------------------

def read_joint_positions(prim_path: str, names: Sequence[str]) -> dict[str, float]:
    """Read joint positions in ROS units (radians / metres) from USD JointStateAPI."""
    import math as _math

    import omni.usd
    from pxr import PhysxSchema

    stage = omni.usd.get_context().get_stage()
    out: dict[str, float] = {}
    want = set(names)
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if not path.startswith(prim_path):
            continue
        name = prim.GetName()
        if name not in want:
            continue
        for axis in ("angular", "linear"):
            try:
                state = PhysxSchema.JointStateAPI.Get(prim, axis)
                if not state:
                    continue
                pattr = state.GetPositionAttr()
                if pattr:
                    raw = float(pattr.Get())
                    # Angular USD state is degrees → ROS radians
                    out[name] = _math.radians(raw) if axis == "angular" else raw
                    break
            except Exception:
                continue
    return out


# ---------------------------------------------------------------------------
# Scene: ground, Piper URDF, chess board + pieces, OmniGraph ROS
# ---------------------------------------------------------------------------

def ensure_relative_urdf() -> Path:
    if not PIPER_URDF.is_file():
        raise FileNotFoundError(f"Missing Piper URDF: {PIPER_URDF}")
    text = PIPER_URDF.read_text(encoding="utf-8")
    fixed = text.replace("package://piper_description/meshes/", "../meshes/")
    PIPER_URDF_REL.write_text(fixed, encoding="utf-8")
    return PIPER_URDF_REL


def add_simple_chess(stage, parent_path: str = CHESS_PRIM_PATH) -> None:
    """Procedural board squares + OpenChessSet Staunton piece meshes.

    Board layout is unchanged (50 mm squares, white on −X / near the arm, black on +X).
    Files run a→h along +Y (col 0…7), matching MTC square poses (e.g. d2).
    """
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

    root = stage.DefinePrim(parent_path, "Xform")
    xf = UsdGeom.Xformable(root)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(BOARD_CENTER_X, BOARD_CENTER_Y, 0.0))

    light = (0.92, 0.85, 0.70)
    dark = (0.25, 0.18, 0.12)
    origin = -4 * SQUARE

    def make_cube(path, translate, scale, color):
        cube = UsdGeom.Cube.Define(stage, Sdf.Path(path))
        cube.CreateSizeAttr(1.0)
        cx = UsdGeom.Xformable(cube.GetPrim())
        cx.ClearXformOpOrder()
        cx.AddTranslateOp().Set(Gf.Vec3d(*translate))
        cx.AddScaleOp().Set(Gf.Vec3f(*scale))
        cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])

    # --- board only (unchanged) ---
    for row in range(8):
        for col in range(8):
            is_dark = (row + col) % 2 == 1
            x = origin + (col + 0.5) * SQUARE
            y = origin + (row + 0.5) * SQUARE
            make_cube(
                f"{parent_path}/sq_{row}_{col}",
                (x, y, BOARD_THICKNESS * 0.5),
                (SQUARE * 0.98, SQUARE * 0.98, BOARD_THICKNESS),
                dark if is_dark else light,
            )

    # --- realistic pieces (OpenChessSet) ---
    piece_scale = SQUARE / CHESS_PIECE_NATIVE_SQUARE_M
    for kind, usd_path in CHESS_PIECE_USDS.items():
        if not usd_path.is_file():
            raise FileNotFoundError(f"Missing chess piece USD ({kind}): {usd_path}")

    # King/Queen MaterialX uses subsurface scattering that Isaac often shades as the
    # opposite / muddy color. Rebind those two to UsdPreviewSurface + base-color maps.
    stage.DefinePrim(f"{parent_path}/Looks", "Scope")
    preview_mats: dict[tuple[str, bool], UsdShade.Material] = {}
    piece_albedo = {
        "king": (
            CHESS_PIECE_USDS["king"].parent / "tex" / "king_white_base_color.jpg",
            CHESS_PIECE_USDS["king"].parent / "tex" / "king_black_base_color.jpg",
        ),
        "queen": (
            CHESS_PIECE_USDS["queen"].parent / "tex" / "queen_white_base_color.jpg",
            CHESS_PIECE_USDS["queen"].parent / "tex" / "queen_black_base_color.jpg",
        ),
    }

    def preview_material(kind: str, white: bool) -> UsdShade.Material:
        key = (kind, white)
        if key in preview_mats:
            return preview_mats[key]
        side = "W" if white else "B"
        mat_path = f"{parent_path}/Looks/M_{kind}_{side}"
        material = UsdShade.Material.Define(stage, mat_path)
        shader = UsdShade.Shader.Define(stage, f"{mat_path}/PreviewSurface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.45)
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)

        tex_path = piece_albedo[kind][0 if white else 1]
        if tex_path.is_file():
            tex = UsdShade.Shader.Define(stage, f"{mat_path}/AlbedoTex")
            tex.CreateIdAttr("UsdUVTexture")
            tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(str(tex_path))
            tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
            tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
                tex.ConnectableAPI(), "rgb"
            )
        else:
            rgb = Gf.Vec3f(0.93, 0.90, 0.82) if white else Gf.Vec3f(0.06, 0.06, 0.06)
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(rgb)

        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        preview_mats[key] = material
        return material

    def bind_preview_color(piece_prim, kind: str, *, white: bool) -> None:
        material = preview_material(kind, white)
        for child in Usd.PrimRange(piece_prim):
            if child.GetName() != "Render" and not child.IsA(UsdGeom.Mesh):
                continue
            api = UsdShade.MaterialBindingAPI.Apply(child)
            api.Bind(material, UsdShade.Tokens.strongerThanDescendants)

    white_back = -3.5 * SQUARE
    white_pawn = -2.5 * SQUARE
    black_pawn = 2.5 * SQUARE
    black_back = 3.5 * SQUARE
    back_order = ["rook", "knight", "bishop", "queen", "king", "bishop", "knight", "rook"]

    def place_piece(kind: str, prim_path: str, x_row: float, y: float, *, white: bool) -> None:
        """Instance a Y-up piece mesh onto the Z-up board square center."""
        usd_path = CHESS_PIECE_USDS[kind]
        prim = stage.DefinePrim(prim_path, "Xform")
        prim.GetReferences().AddReference(str(usd_path))
        vset = prim.GetVariantSet("shadingVariant")
        selection = "White" if white else "Black"
        if vset:
            vset.SetVariantSelection(selection)
        # Also author on the root layer (same form as OpenChessSet chess_set.usda).
        prim_spec = stage.GetRootLayer().GetPrimAtPath(prim.GetPath())
        if prim_spec is not None:
            prim_spec.variantSelections["shadingVariant"] = selection

        # Knight mesh faces +X in asset space; after RotateX(90) that is board +X.
        # White (near arm, −X ranks) faces black (+X); black faces white (−X).
        yaw_deg = 0.0 if white else 180.0
        px = UsdGeom.Xformable(prim)
        px.ClearXformOpOrder()
        # Local→parent: scale, stand up (Y→Z), yaw, then translate onto square.
        # Translate Z starts at 0 so the local bbox min-Z is mesh-only; then snap to board top.
        t_op = px.AddTranslateOp()
        t_op.Set(Gf.Vec3d(x_row, y, 0.0))
        px.AddRotateZOp().Set(yaw_deg)
        px.AddRotateXOp().Set(90.0)
        px.AddScaleOp().Set(Gf.Vec3f(piece_scale, piece_scale, piece_scale))

        bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        bound = bbox_cache.ComputeLocalBound(prim)
        if bound.GetRange().IsEmpty():
            # Payload not resolved yet — use authored Y-up extents min (becomes Z after Rx90).
            extents = {
                "pawn": 0.014926995,
                "rook": 0.0008221504,
                "knight": 0.01870833,
                "bishop": 0.018705152,
                "queen": 0.018983757,
                "king": 0.006083087,
            }
            z_min = piece_scale * extents[kind]
        else:
            z_min = bound.GetRange().GetMin()[2]
        t_op.Set(Gf.Vec3d(x_row, y, BOARD_THICKNESS - z_min))

        if kind in ("king", "queen"):
            bind_preview_color(prim, kind, white=white)

    def place_row(kind_row, x_row, *, white: bool, prefix: str) -> None:
        for col, kind in enumerate(kind_row):
            y = origin + (col + 0.5) * SQUARE
            place_piece(
                kind,
                f"{parent_path}/{prefix}_{kind}_{col}",
                x_row,
                y,
                white=white,
            )

    place_row(back_order, white_back, white=True, prefix="W")
    place_row(["pawn"] * 8, white_pawn, white=True, prefix="Wp")
    place_row(["pawn"] * 8, black_pawn, white=False, prefix="Bp")
    place_row(back_order, black_back, white=False, prefix="B")
    log(
        f"OpenChessSet pieces on procedural board "
        f"(scale={piece_scale:.3f}, white@−X near arm, black@+X; "
        f"king/queen use opaque preview materials)"
    )


def _piece_kind_from_prim_name(name: str) -> Optional[str]:
    """Map ChessSet child name (e.g. Wp_pawn_3, B_king_4) → piece kind key."""
    lower = name.lower()
    for kind in sorted(CHESS_PIECE_MASS_KG, key=len, reverse=True):
        if kind in lower:
            return kind
    return None


def apply_chess_physics(stage, parent_path: str = CHESS_PRIM_PATH) -> None:
    """Add PhysX collision/mass to board squares (static) and pieces (dynamic).

    Visual meshes stay as authored; this only layers USD Physics APIs + materials.
    """
    from pxr import PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade

    root = stage.GetPrimAtPath(parent_path)
    if not root.IsValid():
        raise RuntimeError(f"Chess root missing for physics: {parent_path}")

    stage.DefinePrim(f"{parent_path}/Looks", "Scope")

    def make_physics_material(
        name: str,
        *,
        static_friction: float,
        dynamic_friction: float,
        restitution: float,
    ) -> UsdShade.Material:
        mat_path = f"{parent_path}/Looks/{name}"
        material = UsdShade.Material.Define(stage, mat_path)
        # PhysicsMaterialAPI on the Material prim (Isaac / UsdPhysics convention).
        api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        api.CreateStaticFrictionAttr(static_friction)
        api.CreateDynamicFrictionAttr(dynamic_friction)
        api.CreateRestitutionAttr(restitution)
        try:
            physx_mat = PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim())
            physx_mat.CreateFrictionCombineModeAttr("average")
            physx_mat.CreateRestitutionCombineModeAttr("min")
        except Exception as e:
            log(f"PhysxMaterialAPI note ({name}): {e}")
        return material

    board_mat = make_physics_material(
        "PhysicsBoardWood",
        static_friction=BOARD_STATIC_FRICTION,
        dynamic_friction=BOARD_DYNAMIC_FRICTION,
        restitution=BOARD_RESTITUTION,
    )
    piece_mat = make_physics_material(
        "PhysicsPiece",
        static_friction=PIECE_STATIC_FRICTION,
        dynamic_friction=PIECE_DYNAMIC_FRICTION,
        restitution=PIECE_RESTITUTION,
    )

    def bind_physics_material(prim, material: UsdShade.Material) -> None:
        binding = UsdShade.MaterialBindingAPI.Apply(prim)
        binding.Bind(
            material,
            UsdShade.Tokens.weakerThanDescendants,
            "physics",
        )

    n_squares = 0
    n_pieces = 0
    for child in root.GetChildren():
        name = child.GetName()
        if name == "Looks":
            continue

        # Procedural board squares → static colliders (Cube geometry).
        if name.startswith("sq_"):
            if not child.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI.Apply(child)
            try:
                if not child.HasAPI(PhysxSchema.PhysxCollisionAPI):
                    PhysxSchema.PhysxCollisionAPI.Apply(child)
                pcol = PhysxSchema.PhysxCollisionAPI(child)
                pcol.CreateContactOffsetAttr(0.002)
                pcol.CreateRestOffsetAttr(0.0)
            except Exception as e:
                log(f"PhysxCollisionAPI on {child.GetPath()} note: {e}")
            bind_physics_material(child, board_mat)
            n_squares += 1
            continue

        kind = _piece_kind_from_prim_name(name)
        if kind is None:
            continue

        mass_kg = CHESS_PIECE_MASS_KG[kind]
        if not child.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI.Apply(child)
        mass_api = UsdPhysics.MassAPI.Apply(child)
        mass_api.CreateMassAttr(mass_kg)
        # Dense wood/resin; density used if mass is recomputed from collision volume.
        mass_api.CreateDensityAttr(800.0)

        try:
            if not child.HasAPI(PhysxSchema.PhysxRigidBodyAPI):
                PhysxSchema.PhysxRigidBodyAPI.Apply(child)
            prb = PhysxSchema.PhysxRigidBodyAPI(child)
            prb.CreateLinearDampingAttr(0.8)
            prb.CreateAngularDampingAttr(1.5)
            prb.CreateEnableCCDAttr(True)
            prb.CreateSolverPositionIterationCountAttr(16)
            prb.CreateSolverVelocityIterationCountAttr(4)
        except Exception as e:
            log(f"PhysxRigidBodyAPI on {child.GetPath()} note: {e}")

        bind_physics_material(child, piece_mat)

        mesh_n = 0
        for prim in Usd.PrimRange(child):
            if not prim.IsA(UsdGeom.Mesh):
                continue
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI.Apply(prim)
            mesh_col = UsdPhysics.MeshCollisionAPI.Apply(prim)
            # Convex hull is stable for grasping; pieces are genus-0 Staunton meshes.
            mesh_col.CreateApproximationAttr("convexHull")
            try:
                if not prim.HasAPI(PhysxSchema.PhysxCollisionAPI):
                    PhysxSchema.PhysxCollisionAPI.Apply(prim)
                pcol = PhysxSchema.PhysxCollisionAPI(prim)
                pcol.CreateContactOffsetAttr(0.0015)
                pcol.CreateRestOffsetAttr(0.0)
            except Exception as e:
                log(f"PhysxCollisionAPI on mesh {prim.GetPath()} note: {e}")
            bind_physics_material(prim, piece_mat)
            mesh_n += 1

        if mesh_n == 0:
            # Fallback if meshes not yet composed: collider on the piece Xform root.
            if not child.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI.Apply(child)
            log(f"No Mesh under {child.GetPath()} yet; CollisionAPI on piece root only")

        n_pieces += 1

    board_mass_est = (2 * BOARD_HALF_M) ** 2 * BOARD_THICKNESS * BOARD_DENSITY_KG_M3
    log(
        f"Chess PhysX: {n_squares} static board squares, {n_pieces} dynamic pieces "
        f"(masses {min(CHESS_PIECE_MASS_KG.values())*1e3:.1f}–"
        f"{max(CHESS_PIECE_MASS_KG.values())*1e3:.1f} g; "
        f"board wood dens≈{BOARD_DENSITY_KG_M3:.0f} kg/m³ → ~{board_mass_est:.2f} kg if solid)"
    )


def _strip_articulation_root_schemas(prim) -> None:
    """Remove ArticulationRoot (+ PhysX/Newton variants) from *prim*."""
    from pxr import UsdPhysics

    try:
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    except Exception:
        pass
    for schema in (
        "PhysxArticulationAPI",
        "PhysicsArticulationRootAPI",
        "NewtonArticulationRootAPI",
    ):
        try:
            prim.RemoveAppliedSchema(schema)
        except Exception:
            pass


def ensure_physx_articulation(simulation_app: Any, robot_root: str) -> str:
    """
    Ensure a **single** fixed-base ``ArticulationRootAPI`` for PhysX + OmniGraph.

    Isaac 6: with ``fix_base``, the root must sit on the world FixedJoint
    (``Physics/root_joint``) or the parent of the root rigid body — not on the
    base link / ``Geometry`` (that yields floating-base + external constraint).
    Dual roots confuse ArticulationController discovery.

    Returns the single ArticulationRoot prim path for OmniGraph ``robotPath`` /
    PublishJointState ``targetPrim`` (typically ``…/Physics/root_joint``).
    """
    import omni.usd
    from pxr import PhysxSchema, Usd, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    root = stage.GetPrimAtPath(robot_root)
    if not root.IsValid():
        raise RuntimeError(f"Robot root missing: {robot_root}")

    # Relocate any root that still sits on a RigidBody (importer / transformer).
    try:
        from isaacsim.asset.importer.utils.impl import asset_utils

        relocated = asset_utils.fix_articulation_root_for_fixed_base(stage)
        if relocated:
            log(f"fix_articulation_root_for_fixed_base relocated {relocated} root(s)")
    except Exception as e:
        log(f"fix_articulation_root_for_fixed_base note: {e}")

    root_joint = stage.GetPrimAtPath(f"{robot_root}/Physics/root_joint")
    if not root_joint.IsValid():
        # Older importer names / alternate fix_base joint.
        for cand in (
            f"{robot_root}/Physics/root_to_base",
            f"{robot_root}/fix_base_joint",
        ):
            p = stage.GetPrimAtPath(cand)
            if p.IsValid():
                root_joint = p
                break

    # Choose the single keep-target: world FixedJoint if present, else existing
    # non-rigid-body root, else robot_root.
    keep = None
    if root_joint.IsValid():
        keep = root_joint
    else:
        for p in Usd.PrimRange(root):
            if p.HasAPI(UsdPhysics.ArticulationRootAPI) and not p.HasAPI(UsdPhysics.RigidBodyAPI):
                keep = p
                break
    if keep is None:
        keep = root

    # Strip every ArticulationRoot under the robot, then re-apply on *keep* only.
    stripped: list[str] = []
    for p in list(Usd.PrimRange(root)):
        if not p.HasAPI(UsdPhysics.ArticulationRootAPI):
            continue
        if p == keep:
            continue
        stripped.append(str(p.GetPath()))
        _strip_articulation_root_schemas(p)

    if not keep.HasAPI(UsdPhysics.ArticulationRootAPI):
        UsdPhysics.ArticulationRootAPI.Apply(keep)
        log(f"Applied ArticulationRootAPI on {keep.GetPath()}")
    try:
        # PhysX self-collision / solver attrs (Isaac 6 also uses NewtonArticulationRootAPI).
        if not keep.HasAPI(PhysxSchema.PhysxArticulationAPI):
            PhysxSchema.PhysxArticulationAPI.Apply(keep)
        try:
            keep.ApplyAPI("NewtonArticulationRootAPI")
        except Exception:
            pass
    except Exception as e:
        log(f"PhysxArticulationAPI note: {e}")

    if stripped:
        log(f"Removed duplicate ArticulationRootAPI from: {stripped}")

    roots = [
        str(p.GetPath())
        for p in Usd.PrimRange(root)
        if p.HasAPI(UsdPhysics.ArticulationRootAPI)
    ]
    # OmniGraph PublishJointState requires the ArticulationRoot prim itself
    # (ancestor /World/piper alone → "Prim … is not an articulation").
    art_path = str(keep.GetPath())
    if len(roots) != 1:
        log(f"WARNING: expected 1 ArticulationRootAPI under {robot_root}, found {len(roots)}: {roots}")
    else:
        log(f"Fixed-base ArticulationRootAPI at {roots[0]}; OmniGraph robotPath={art_path}")
    for _ in range(3):
        simulation_app.update()
    return art_path


def setup_world(
    simulation_app: Any,
    *,
    save_path: Optional[Path] = None,
) -> dict:
    """
    Build ground + Piper + chess into the open stage for PhysX + OmniGraph.

    Keeps the URDF ArticulationRoot valid for PhysX ArticulationController.

    Returns:
        dict with keys: stage, piper_path, articulation_path, chess_path
    """
    import numpy as np
    import omni.usd
    from isaacsim.core.utils import extensions, viewports
    from isaacsim.core.utils.stage import add_reference_to_stage
    from pxr import Gf, PhysicsSchemaTools, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

    log("Enabling URDF importer...")
    extensions.enable_extension("isaacsim.asset.importer.urdf")
    simulation_app.update()

    urdf_path = ensure_relative_urdf()
    log(f"Using URDF: {urdf_path}")

    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    if not stage.GetPrimAtPath("/World"):
        stage.DefinePrim("/World", "Xform")
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))

    dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/DomeLight"))
    dome.CreateIntensityAttr(2500.0)
    distant = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/DistantLight"))
    distant.CreateIntensityAttr(3000.0)
    distant.CreateAngleAttr(1.0)
    dx = UsdGeom.Xformable(distant.GetPrim())
    dx.ClearXformOpOrder()
    dx.AddRotateXYZOp().Set(Gf.Vec3f(-45.0, 30.0, 0.0))

    if not stage.GetPrimAtPath("/physicsScene"):
        scene = UsdPhysics.Scene.Define(stage, Sdf.Path("/physicsScene"))
        scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
        scene.CreateGravityMagnitudeAttr().Set(9.81)

    if not stage.GetPrimAtPath(GROUND_PATH):
        PhysicsSchemaTools.addGroundPlane(
            stage,
            GROUND_PATH,
            "Z",
            5.0,
            Gf.Vec3f(0.0, 0.0, 0.0),
            Gf.Vec3f(0.4, 0.4, 0.4),
        )
    simulation_app.update()

    log("Importing Piper URDF...")
    usd_cache = Path(tempfile.mkdtemp(prefix="piper_urdf_"))
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    import_config = URDFImporterConfig(
        urdf_path=str(urdf_path),
        usd_path=str(usd_cache),
        fix_base=True,
        merge_fixed_joints=False,
        collision_from_visuals=False,
        collision_type="Convex Hull",
        allow_self_collision=False,
        joint_target_type="position",
        override_joint_stiffness=JOINT_STIFFNESS,
        override_joint_damping=JOINT_DAMPING,
        run_asset_transformer=False,
    )
    output_usd = URDFImporter(import_config).import_urdf()
    log(f"Piper USD generated: {output_usd}")
    add_reference_to_stage(str(output_usd), PIPER_PRIM_PATH)
    simulation_app.update()
    piper_path = PIPER_PRIM_PATH
    if not stage.GetPrimAtPath(piper_path).IsValid():
        raise RuntimeError(f"Piper prim missing after URDF import: {piper_path}")

    # Keep URDF reference. Single fixed-base ArticulationRoot on Physics/root_joint.
    log(f"Physics mode: leaving {PIPER_PRIM_PATH} as URDF reference (no FlattenPrims)")
    articulation_path = ensure_physx_articulation(simulation_app, PIPER_PRIM_PATH)

    # Transforms / visibility on the reference root (not Geometry scope).
    piper_path = PIPER_PRIM_PATH
    piper_prim = stage.GetPrimAtPath(piper_path)
    piper_xf = UsdGeom.Xformable(piper_prim)
    try:
        piper_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.0))
    except Exception:
        piper_xf.ClearXformOpOrder()
        piper_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.0))
        piper_xf.AddRotateZOp().Set(0.0)

    # Make sure imageables under Piper are visible.
    piper_prim = stage.GetPrimAtPath(piper_path)
    for prim in Usd.PrimRange(piper_prim):
        if prim.IsA(UsdGeom.Imageable):
            img = UsdGeom.Imageable(prim)
            try:
                img.MakeVisible()
            except Exception:
                pass
    simulation_app.update()
    # Log mesh count so visibility issues are obvious in the world log.
    mesh_n = sum(1 for p in Usd.PrimRange(piper_prim) if p.IsA(UsdGeom.Mesh))
    log(f"Piper meshes under {piper_path}: {mesh_n}")

    log("Building procedural chessboard + OpenChessSet piece meshes...")
    add_simple_chess(stage, CHESS_PRIM_PATH)
    simulation_app.update()
    log("Applying PhysX properties to chess board + pieces...")
    apply_chess_physics(stage, CHESS_PRIM_PATH)
    simulation_app.update()

    far_corner = math.hypot(BOARD_CENTER_X + BOARD_HALF_M, BOARD_HALF_M)
    log(
        f"Layout reach={PIPER_REACH_M:.3f}m center_x={BOARD_CENTER_X:.3f}m "
        f"far_corner={far_corner:.3f}m"
    )

    viewports.set_camera_view(
        eye=np.array([1.2, -1.0, 0.9]),
        target=np.array([0.25, 0.0, 0.15]),
    )
    simulation_app.update()
    # Re-apply camera a few frames later — Kit sometimes resets viewport on first draw.
    for _ in range(5):
        simulation_app.update()
    viewports.set_camera_view(
        eye=np.array([1.2, -1.0, 0.9]),
        target=np.array([0.25, 0.0, 0.15]),
    )
    simulation_app.update()
    log("Camera framed on Piper + chessboard")

    if save_path:
        save_path = Path(save_path)
        save_path.parent.mkdir(parents=True, exist_ok=True)
        log(f"Saving USD: {save_path}")
        stage.Export(str(save_path))

    # Prefer canonical robot root for transforms; keep articulation_path for OmniGraph.
    if stage.GetPrimAtPath(PIPER_PRIM_PATH).IsValid():
        piper_path = PIPER_PRIM_PATH

    return {
        "stage": stage,
        "piper_path": piper_path,
        "articulation_path": articulation_path,
        "chess_path": CHESS_PRIM_PATH,
    }


def setup_ros_bridge(simulation_app: Any, piper_path: str) -> str:
    """
    Create Action Graph: OnPlaybackTick → SubscribeJointState → ArticulationController,
    PublishJointState + PublishClock. Returns graph path.
    """
    import omni.graph.core as og
    import usdrt.Sdf
    from isaacsim.core.utils import extensions

    log("Enabling isaacsim.ros2 bridge stack...")
    for ext in ("isaacsim.ros2.core", "isaacsim.ros2.bridge"):
        extensions.enable_extension(ext)
    for _ in range(10):
        simulation_app.update()

    graph_path = "/ActionGraph"
    tick_node = "OnPlaybackTick"
    tick_type = "omni.graph.action.OnPlaybackTick"
    tick_out = f"{tick_node}.outputs:tick"

    try:
        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    (tick_node, tick_type),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                    ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                    ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                    ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ],
                og.Controller.Keys.CONNECT: [
                    (tick_out, "PublishJointState.inputs:execIn"),
                    (tick_out, "SubscribeJointState.inputs:execIn"),
                    (tick_out, "PublishClock.inputs:execIn"),
                    (tick_out, "ArticulationController.inputs:execIn"),
                    ("Context.outputs:context", "PublishJointState.inputs:context"),
                    ("Context.outputs:context", "SubscribeJointState.inputs:context"),
                    ("Context.outputs:context", "PublishClock.inputs:context"),
                    ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
                    ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
                    ("SubscribeJointState.outputs:jointNames", "ArticulationController.inputs:jointNames"),
                    (
                        "SubscribeJointState.outputs:positionCommand",
                        "ArticulationController.inputs:positionCommand",
                    ),
                    (
                        "SubscribeJointState.outputs:velocityCommand",
                        "ArticulationController.inputs:velocityCommand",
                    ),
                    (
                        "SubscribeJointState.outputs:effortCommand",
                        "ArticulationController.inputs:effortCommand",
                    ),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("ArticulationController.inputs:robotPath", piper_path),
                    ("PublishJointState.inputs:topicName", JOINT_STATES_TOPIC),
                    ("SubscribeJointState.inputs:topicName", JOINT_COMMANDS_TOPIC),
                    ("PublishJointState.inputs:targetPrim", [usdrt.Sdf.Path(piper_path)]),
                ],
            },
        )
    except Exception as e:
        # Graph may already exist from a previous run in-process
        log(f"ActionGraph create note: {e}")

    simulation_app.update()
    log(
        f"OmniGraph ROS2 bridge ready: tick={tick_node} "
        f"sub=/{JOINT_COMMANDS_TOPIC} pub=/{JOINT_STATES_TOPIC} robot={piper_path}"
    )
    return graph_path


# ---------------------------------------------------------------------------
# MTC feedback loop — Isaac → isaac_feedback_logs/iter_NNNN
# ---------------------------------------------------------------------------

def _utc_iso() -> str:
    from datetime import datetime, timezone

    return datetime.now(timezone.utc).isoformat()


def _square_guess(x: float, y: float) -> str:
    """Map world XY (board parent at BOARD_CENTER_*) to nearest a1–h8 label."""
    # Board local: files a→h along +Y, ranks 1→8 along +X (white near arm = −X).
    local_x = float(x) - BOARD_CENTER_X
    local_y = float(y) - BOARD_CENTER_Y
    origin = -4.0 * SQUARE
    col = int((local_y - origin) / SQUARE)  # file
    row = int((local_x - origin) / SQUARE)  # rank
    col = max(0, min(7, col))
    row = max(0, min(7, row))
    return f"{chr(ord('a') + col)}{row + 1}"


def snapshot_isaac_scene(piper_path: str, chess_path: str = CHESS_PRIM_PATH) -> dict:
    """Joints (ROS units) + chess piece world translations for feedback logs."""
    from pxr import Usd, UsdGeom
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    joints = read_joint_positions(piper_path, ALL_DOF_JOINT_NAMES)
    pieces: dict[str, dict] = {}
    root = stage.GetPrimAtPath(chess_path)
    if root.IsValid():
        for prim in Usd.PrimRange(root):
            name = prim.GetName()
            if not (
                name.startswith("W_")
                or name.startswith("B_")
                or name.startswith("Wp_")
                or name.startswith("Bp_")
            ):
                continue
            if not prim.IsA(UsdGeom.Xformable):
                continue
            # Only top-level piece roots (direct children of ChessSet).
            if str(prim.GetParent().GetPath()) != chess_path:
                continue
            xf = UsdGeom.Xformable(prim)
            world = xf.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            # Gf.Matrix4d row-vector: translation in row 3.
            x, y, z = float(world[3][0]), float(world[3][1]), float(world[3][2])
            pieces[name] = {
                "x": x,
                "y": y,
                "z": z,
                "square_guess": _square_guess(x, y),
            }
    return {
        "t": _utc_iso(),
        "joints": {k: float(v) for k, v in joints.items()},
        "pieces": pieces,
        "board": {
            "center_x": BOARD_CENTER_X,
            "center_y": BOARD_CENTER_Y,
            "square": SQUARE,
            "thickness": BOARD_THICKNESS,
        },
    }


def _piece_at_square(pieces: dict, square: str) -> Optional[str]:
    square = square.lower()
    pawns = [n for n, p in pieces.items() if p.get("square_guess") == square and "pawn" in n]
    if pawns:
        white = [n for n in pawns if n.startswith("Wp_")]
        return sorted(white or pawns)[0]
    hits = [n for n, p in pieces.items() if p.get("square_guess") == square]
    return sorted(hits)[0] if hits else None


def _write_json(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    tmp.replace(path)


class IsaacFeedbackRecorder:
    """
    Polls FEEDBACK_CONTROL. While status==recording, samples Isaac joints + pieces
    into iter_NNNN under mtc_feedback_loop/isaac_feedback_logs/.
    """

    def __init__(self, piper_path: str, chess_path: str = CHESS_PRIM_PATH) -> None:
        self.piper_path = piper_path
        self.chess_path = chess_path
        self._active_id: Optional[str] = None
        self._iter_dir: Optional[Path] = None
        self._t0: Optional[float] = None
        self._seq = 0
        self._sample_period = 1.0 / 20.0
        self._last_sample_t = 0.0
        self._cmd_path: Optional[Path] = None
        self._state_path: Optional[Path] = None
        self._last_cmd: dict[str, float] = {}
        self._cmd_count = 0
        self._state_count = 0
        self._j7_min = 1e9
        self._j7_max = -1e9
        self._cmd_span: dict[str, dict[str, float]] = {}
        self._start_snap: Optional[dict] = None
        self._goal: dict = {}
        self._ros_node = None
        FEEDBACK_CONTROL.parent.mkdir(parents=True, exist_ok=True)
        log(f"FeedbackRecorder watching {FEEDBACK_CONTROL}")

    def enable_ros_subscribers(self) -> None:
        """Subscribe to /isaac_joint_commands for logging (does not drive the arm)."""
        try:
            import rclpy
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import JointState

            if not rclpy.ok():
                rclpy.init(args=None)
            qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=20,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._ros_node = rclpy.create_node("piper_chess_feedback_recorder")
            self._ros_node.create_subscription(
                JointState, JOINT_COMMANDS_TOPIC, self._on_cmd_msg, qos
            )
            log(f"FeedbackRecorder sub=/{JOINT_COMMANDS_TOPIC}")
        except Exception as e:
            log(f"FeedbackRecorder ROS sub skipped: {e}")

    def note_command(self, targets: dict[str, float]) -> None:
        """Optional hook when commands are applied in-process."""
        if targets:
            self._last_cmd = dict(targets)

    def _on_cmd_msg(self, msg: Any) -> None:
        if not msg.name or len(msg.position) < len(msg.name):
            return
        self._last_cmd = {str(n): float(msg.position[i]) for i, n in enumerate(msg.name)}

    def _read_control(self) -> Optional[dict]:
        if not FEEDBACK_CONTROL.is_file():
            return None
        try:
            return json.loads(FEEDBACK_CONTROL.read_text(encoding="utf-8"))
        except Exception:
            return None

    def _begin(self, ctrl: dict) -> None:
        import time

        self._active_id = str(ctrl.get("iter_id"))
        self._iter_dir = Path(ctrl["iter_dir"])
        self._iter_dir.mkdir(parents=True, exist_ok=True)
        self._goal = dict(ctrl.get("goal") or {})
        hz = float(ctrl.get("sample_hz") or 20.0)
        self._sample_period = 1.0 / max(1.0, hz)
        self._t0 = time.monotonic()
        self._seq = 0
        self._cmd_count = 0
        self._state_count = 0
        self._j7_min, self._j7_max = 1e9, -1e9
        self._cmd_span = {}
        self._last_sample_t = 0.0
        self._cmd_path = self._iter_dir / "03_isaac_joint_commands.jsonl"
        self._state_path = self._iter_dir / "04_isaac_joint_states.jsonl"
        for p in (self._cmd_path, self._state_path):
            p.write_text("", encoding="utf-8")
        self._start_snap = snapshot_isaac_scene(self.piper_path, self.chess_path)
        _write_json(self._iter_dir / "02_scene_snapshot_start.json", self._start_snap)
        ctrl = dict(ctrl)
        ctrl["isaac_ack"] = {"recording": True, "at": _utc_iso()}
        _write_json(FEEDBACK_CONTROL, ctrl)
        log(f"FeedbackRecorder START {self._active_id} → {self._iter_dir}")

    def _append_jsonl(self, path: Path, obj: dict) -> None:
        with path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(obj, separators=(",", ":")) + "\n")

    def _sample(self) -> None:
        import time

        assert self._iter_dir and self._t0 is not None
        now = time.monotonic()
        if now - self._last_sample_t < self._sample_period:
            return
        self._last_sample_t = now
        t = now - self._t0
        self._seq += 1

        if self._last_cmd and self._cmd_path:
            self._append_jsonl(
                self._cmd_path,
                {"t": round(t, 4), "seq": self._seq, "joints": self._last_cmd},
            )
            self._cmd_count += 1
            for k, v in self._last_cmd.items():
                span = self._cmd_span.setdefault(k, {"min": float(v), "max": float(v)})
                span["min"] = min(span["min"], float(v))
                span["max"] = max(span["max"], float(v))
            if "joint7" in self._last_cmd:
                j7 = float(self._last_cmd["joint7"])
                self._j7_min = min(self._j7_min, j7)
                self._j7_max = max(self._j7_max, j7)

        states = read_joint_positions(self.piper_path, ALL_DOF_JOINT_NAMES)
        if not states and self._last_cmd:
            states = dict(self._last_cmd)
        if states and self._state_path:
            self._append_jsonl(
                self._state_path,
                {"t": round(t, 4), "seq": self._seq, "joints": states},
            )
            self._state_count += 1
            if "joint7" in states:
                j7 = float(states["joint7"])
                self._j7_min = min(self._j7_min, j7)
                self._j7_max = max(self._j7_max, j7)

    def _finalize(self, ctrl: dict) -> None:
        import time

        if self._iter_dir is None or self._t0 is None:
            return
        self._last_sample_t = 0.0
        self._sample()
        end_snap = snapshot_isaac_scene(self.piper_path, self.chess_path)
        _write_json(self._iter_dir / "05_scene_snapshot_end.json", end_snap)

        target_sq = str((self._goal.get("target_square") or "d2")).lower()
        start_pieces = (self._start_snap or {}).get("pieces") or {}
        end_pieces = end_snap.get("pieces") or {}
        target_piece = _piece_at_square(start_pieces, target_sq)
        start_xyz = end_xyz = None
        disp = 0.0
        moved = False
        if target_piece and target_piece in start_pieces:
            s = start_pieces[target_piece]
            start_xyz = [s["x"], s["y"], s["z"]]
            e = end_pieces.get(target_piece) or s
            end_xyz = [e["x"], e["y"], e["z"]]
            disp = float(
                math.sqrt(
                    (end_xyz[0] - start_xyz[0]) ** 2
                    + (end_xyz[1] - start_xyz[1]) ** 2
                    + (end_xyz[2] - start_xyz[2]) ** 2
                )
            )
            moved = disp >= FEEDBACK_MOVED_THRESHOLD_M

        duration = time.monotonic() - self._t0
        summary = {
            "duration_s": round(duration, 3),
            "command_samples": self._cmd_count,
            "state_samples": self._state_count,
            "joint_command_span": self._cmd_span,
            "gripper": {
                "min_joint7": None if self._j7_min > 1e8 else self._j7_min,
                "max_joint7": None if self._j7_max < -1e8 else self._j7_max,
                "closed_seen": bool(self._j7_min < 0.01) if self._j7_min <= 1e8 else False,
            },
            "scene_delta": {
                "target_square": target_sq,
                "target_piece": target_piece,
                "start_xyz": start_xyz,
                "end_xyz": end_xyz,
                "displacement_m": round(disp, 4),
                "target_piece_moved": moved,
                "moved_threshold_m": FEEDBACK_MOVED_THRESHOLD_M,
                "end_square_guess": (end_pieces.get(target_piece) or {}).get("square_guess"),
            },
            "finalized_at": _utc_iso(),
        }
        _write_json(self._iter_dir / "06_trajectory_summary.json", summary)
        ctrl = dict(ctrl)
        ctrl["isaac_ack"] = {"recording": False, "finalized": True, "at": _utc_iso()}
        ctrl["status"] = "idle"
        _write_json(FEEDBACK_CONTROL, ctrl)
        log(
            f"FeedbackRecorder STOP {self._active_id} "
            f"cmds={self._cmd_count} states={self._state_count} "
            f"piece_moved={moved} disp={disp:.3f}m"
        )
        self._active_id = None
        self._iter_dir = None
        self._t0 = None

    def tick(self) -> None:
        if self._ros_node is not None:
            try:
                import rclpy

                rclpy.spin_once(self._ros_node, timeout_sec=0.0)
            except Exception:
                pass

        ctrl = self._read_control()
        if not ctrl:
            return
        status = ctrl.get("status")
        iter_id = ctrl.get("iter_id")

        if status == "recording":
            if self._active_id != iter_id:
                try:
                    self._begin(ctrl)
                except Exception as e:
                    log(f"FeedbackRecorder begin failed: {e}")
                    return
            try:
                self._sample()
            except Exception as e:
                if self._seq < 3:
                    log(f"FeedbackRecorder sample warning: {e}")
        elif status == "finalize" and self._active_id:
            try:
                self._finalize(ctrl)
            except Exception as e:
                log(f"FeedbackRecorder finalize failed: {e}")
        elif status in ("idle", None) and self._active_id:
            try:
                ctrl = dict(ctrl or {})
                ctrl["iter_dir"] = str(self._iter_dir)
                ctrl["goal"] = self._goal
                self._finalize(ctrl)
            except Exception as e:
                log(f"FeedbackRecorder idle-finalize failed: {e}")


# ---------------------------------------------------------------------------
# Main entry
# ---------------------------------------------------------------------------

def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Build PiPER chess Isaac Sim world (PhysX + OmniGraph ROS)"
    )
    p.add_argument("--headless", action="store_true")
    p.add_argument(
        "--save",
        type=str,
        default="",
        help="Optional USD output path (default: do not save)",
    )
    p.add_argument("--no-play", action="store_true", help="Build then exit")
    # Accepted for launch_world.sh / units_run.md compatibility; always enabled.
    p.add_argument(
        "--ros",
        action="store_true",
        default=True,
        help=argparse.SUPPRESS,
    )
    p.add_argument(
        "--physics",
        action="store_true",
        default=True,
        help=argparse.SUPPRESS,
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
    _check_ros_env()
    log("ROS+PhysX: OmniGraph Subscribe/Publish JointState + ArticulationController")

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
            save_path=save_path,
        )
        piper_path = info["piper_path"]
        articulation_path = info.get("articulation_path", piper_path)
        log(f"World ready piper={piper_path} articulation={articulation_path}")
    except Exception as e:
        log(f"ERROR: {e}")
        simulation_app.close()
        return 1

    try:
        setup_ros_bridge(simulation_app, articulation_path)
        simulation_app.update()
    except Exception as e:
        log(f"ERROR: OmniGraph ROS2 bridge setup failed: {e}")
        import traceback

        traceback.print_exc()
        simulation_app.close()
        return 1

    if args.no_play:
        log("Done (--no-play)")
        simulation_app.close()
        return 0

    import carb
    import omni.timeline

    timeline = omni.timeline.get_timeline_interface()
    settings = carb.settings.get_settings()
    settings.set("/app/player/playSimulations", True)
    log("Starting timeline (PhysX)...")
    timeline.play()
    # Warm articulations a few frames before ROS commands arrive.
    for _ in range(10):
        simulation_app.update()

    log("ROS2 OmniGraph+PhysX: /isaac_joint_commands → ArticulationController → /isaac_joint_states")
    log("Ready for topic_based_ros2_control")

    feedback_rec = IsaacFeedbackRecorder(piper_path, CHESS_PRIM_PATH)
    feedback_rec.enable_ros_subscribers()

    while simulation_app.is_running():
        # OnPlaybackTick drives the graph; keep play alive.
        if not timeline.is_playing():
            timeline.play()
        try:
            feedback_rec.tick()
        except Exception as e:
            log(f"FeedbackRecorder tick warning: {e}")
        simulation_app.update()
        # Headless smoke: set PIPER_CHESS_HEADLESS_EXIT=1 to stop after ~5s.
        # Default keeps PhysX+ROS (+ FeedbackRecorder) alive for MTC workflows.
        if (
            args.headless
            and timeline.get_current_time() > 5.0
            and os.environ.get("PIPER_CHESS_HEADLESS_EXIT", "").strip().lower()
            in ("1", "true", "yes")
        ):
            break

    timeline.stop()
    simulation_app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
