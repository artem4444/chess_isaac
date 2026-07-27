"""Stage construction: ground, Piper URDF, chessboard. Call after SimulationApp starts."""

from __future__ import annotations

import math
import tempfile
from pathlib import Path
from typing import Any, Optional

from common.paths import (
    BOARD_CENTER_X,
    BOARD_CENTER_Y,
    BOARD_HALF_M,
    BOARD_THICKNESS,
    CHESS_PRIM_PATH,
    CHESS_USD,
    GROUND_PATH,
    JOINT_COMMANDS_TOPIC,
    JOINT_DAMPING,
    JOINT_STATES_TOPIC,
    JOINT_STIFFNESS,
    PIPER_PRIM_PATH,
    PIPER_REACH_M,
    PIPER_URDF,
    PIPER_URDF_REL,
    SQUARE,
)


def log(msg: str) -> None:
    print(f"[piper_chess.scene] {msg}", flush=True)


def ensure_relative_urdf() -> Path:
    if not PIPER_URDF.is_file():
        raise FileNotFoundError(f"Missing Piper URDF: {PIPER_URDF}")
    text = PIPER_URDF.read_text(encoding="utf-8")
    fixed = text.replace("package://piper_description/meshes/", "../meshes/")
    PIPER_URDF_REL.write_text(fixed, encoding="utf-8")
    return PIPER_URDF_REL


def add_simple_chess(stage, parent_path: str = CHESS_PRIM_PATH) -> None:
    from pxr import Gf, Sdf, UsdGeom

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

    white_back = -3.5 * SQUARE
    white_pawn = -2.5 * SQUARE
    black_pawn = 2.5 * SQUARE
    black_back = 3.5 * SQUARE
    back_order = ["rook", "knight", "bishop", "queen", "king", "bishop", "knight", "rook"]
    heights = {
        "pawn": 0.035,
        "rook": 0.045,
        "knight": 0.045,
        "bishop": 0.05,
        "queen": 0.055,
        "king": 0.06,
    }
    white_c = (0.95, 0.95, 0.92)
    black_c = (0.12, 0.12, 0.12)

    def place_row(kind_row, x_row, color, prefix):
        for col, kind in enumerate(kind_row):
            y = origin + (col + 0.5) * SQUARE
            h = heights[kind]
            make_cube(
                f"{parent_path}/{prefix}_{kind}_{col}",
                (x_row, y, BOARD_THICKNESS + h * 0.5),
                (SQUARE * 0.45, SQUARE * 0.45, h),
                color,
            )

    place_row(back_order, white_back, white_c, "W")
    place_row(["pawn"] * 8, white_pawn, white_c, "Wp")
    place_row(["pawn"] * 8, black_pawn, black_c, "Bp")
    place_row(back_order, black_back, black_c, "B")


def setup_world(
    simulation_app: Any,
    *,
    chess: str = "simple",
    save_path: Optional[Path] = None,
) -> dict:
    """
    Build ground + Piper + chess into the open stage.

    Returns:
        dict with keys: stage, piper_path, chess_path
    """
    import numpy as np
    import omni.usd
    from isaacsim.core.utils import extensions, viewports
    from isaacsim.core.utils.stage import add_reference_to_stage
    from pxr import Gf, PhysicsSchemaTools, Sdf, UsdGeom, UsdLux, UsdPhysics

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

    from pxr import Sdf, Usd

    # Flatten the URDF reference into the stage so FK xform overrides reliably
    # update the viewport (pure references can keep fighting our matrix ops).
    try:
        import omni.kit.commands

        omni.kit.commands.execute("FlattenPrims", paths=[PIPER_PRIM_PATH])
        simulation_app.update()
        log(f"Flattened {PIPER_PRIM_PATH} for editable FK posing")
    except Exception as e:
        # Fallback: copy specs from the generated USD into the live stage.
        try:
            src = Usd.Stage.Open(str(output_usd))
            src_root = src.GetDefaultPrim()
            if src_root is None:
                for p in src.Traverse():
                    if p.GetPath().pathString.count("/") == 1:
                        src_root = p
                        break
            if src_root is not None:
                stage.RemovePrim(PIPER_PRIM_PATH)
                Sdf.CopySpec(
                    src.GetRootLayer(),
                    src_root.GetPath(),
                    stage.GetRootLayer(),
                    Sdf.Path(PIPER_PRIM_PATH),
                )
                simulation_app.update()
                log(f"Copied Piper USD into stage (flatten failed: {e})")
            else:
                log(f"WARNING: could not flatten/copy Piper ({e}); FK may not show in viewport")
        except Exception as e2:
            log(f"WARNING: Piper flatten/copy failed ({e} / {e2}); FK may not show in viewport")

    # Keep importer path. Prefer additive translate so referenced asset xforms stay intact.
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

    if chess == "open":
        if not CHESS_USD.is_file():
            raise FileNotFoundError(f"Missing chess USD: {CHESS_USD}")
        log(f"Loading OpenChessSet: {CHESS_USD}")
        add_reference_to_stage(str(CHESS_USD), CHESS_PRIM_PATH)
        simulation_app.update()
        chess_prim = stage.GetPrimAtPath(CHESS_PRIM_PATH)
        cx = UsdGeom.Xformable(chess_prim)
        cx.ClearXformOpOrder()
        cx.AddTranslateOp().Set(Gf.Vec3d(BOARD_CENTER_X, BOARD_CENTER_Y, 0.0))
        cx.AddRotateXOp().Set(90.0)
    else:
        log("Building simple chessboard + pieces...")
        add_simple_chess(stage, CHESS_PRIM_PATH)
    simulation_app.update()

    far_corner = math.hypot(BOARD_CENTER_X + BOARD_HALF_M, BOARD_HALF_M)
    log(
        f"Layout reach={PIPER_REACH_M:.3f}m center_x={BOARD_CENTER_X:.3f}m "
        f"far_corner={far_corner:.3f}m chess={chess}"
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

    # Prefer canonical path if present
    if stage.GetPrimAtPath(PIPER_PRIM_PATH).IsValid():
        piper_path = PIPER_PRIM_PATH

    return {
        "stage": stage,
        "piper_path": piper_path,
        "chess_path": CHESS_PRIM_PATH,
    }


def setup_ros_bridge(simulation_app: Any, piper_path: str) -> str:
    """
    Create Action Graph: subscribe joint commands → ArticulationController,
    publish joint states. Returns graph path.
    """
    import omni.graph.core as og
    import usdrt.Sdf
    from isaacsim.core.utils import extensions

    log("Enabling isaacsim.ros2 bridge stack...")
    for ext in ("isaacsim.ros2.core", "isaacsim.ros2.bridge"):
        extensions.enable_extension(ext)
    simulation_app.update()

    graph_path = "/ActionGraph"
    try:
        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnImpulseEvent", "omni.graph.action.OnImpulseEvent"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                    ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                    ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                    ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnImpulseEvent.outputs:execOut", "PublishJointState.inputs:execIn"),
                    ("OnImpulseEvent.outputs:execOut", "SubscribeJointState.inputs:execIn"),
                    ("OnImpulseEvent.outputs:execOut", "PublishClock.inputs:execIn"),
                    ("OnImpulseEvent.outputs:execOut", "ArticulationController.inputs:execIn"),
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
        f"ROS2 bridge ready: sub=/{JOINT_COMMANDS_TOPIC} pub=/{JOINT_STATES_TOPIC} "
        f"robot={piper_path}"
    )
    return graph_path


def tick_ros_bridge(graph_path: str = "/ActionGraph") -> None:
    """Fire OnImpulseEvent so Publish/Subscribe JointState run this frame."""
    import omni.graph.core as og

    attr = f"{graph_path}/OnImpulseEvent.state:enableImpulse"
    og.Controller.set(og.Controller.attribute(attr), True)


def tick_ros_bridge_and_apply_commands(piper_path: str) -> None:
    """Backward-compatible alias: tick the ROS Action Graph only."""
    del piper_path  # unused; ArticulationController applies commands in-graph
    tick_ros_bridge()


def poll_joint_command_file(piper_path: str, last_seq: int = -1) -> int:
    """
    Read JOINT_CMD_FILE and apply joint targets when seq changes.
    Returns the latest seq (or last_seq if unchanged / missing).
    """
    import json

    from common.paths import JOINT_CMD_FILE
    from common.robot import apply_joint_targets

    path = JOINT_CMD_FILE
    if not path.is_file():
        return last_seq
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return last_seq

    seq = int(data.get("seq", -1))
    if seq == last_seq:
        return last_seq

    names = data.get("names") or []
    positions = data.get("positions") or []
    if not names or len(positions) < len(names):
        return last_seq

    targets = {str(n): float(positions[i]) for i, n in enumerate(names)}
    n = apply_joint_targets(piper_path, targets, quiet=True)
    if n:
        log(f"Applied cmd seq={seq} joints={n}")
    return seq
