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
    CHESS_PIECE_NATIVE_SQUARE_M,
    CHESS_PIECE_USDS,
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


def ensure_physx_articulation(simulation_app: Any, robot_root: str) -> str:
    """
    Make the imported Piper reference a PhysX articulation OmniGraph can drive.

    Isaac 6 URDF import puts ``PhysicsArticulationRootAPI`` on ``{root}/Geometry``.
    OmniGraph ArticulationController / physx.tensors need a matching path (or the
    fixed-base convention: API on ``Physics/root_joint``). Returns the prim path
    to pass as ``robotPath`` / publish target.
    """
    import omni.usd
    from pxr import PhysxSchema, Usd, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    root = stage.GetPrimAtPath(robot_root)
    if not root.IsValid():
        raise RuntimeError(f"Robot root missing: {robot_root}")

    geometry = stage.GetPrimAtPath(f"{robot_root}/Geometry")
    root_joint = stage.GetPrimAtPath(f"{robot_root}/Physics/root_joint")

    # Fixed-base PhysX convention: ArticulationRootAPI on the fixing joint.
    if root_joint.IsValid():
        if not root_joint.HasAPI(UsdPhysics.ArticulationRootAPI):
            UsdPhysics.ArticulationRootAPI.Apply(root_joint)
            log(f"Applied PhysicsArticulationRootAPI on {root_joint.GetPath()}")
        try:
            if not root_joint.HasAPI(PhysxSchema.PhysxArticulationAPI):
                PhysxSchema.PhysxArticulationAPI.Apply(root_joint)
                log(f"Applied PhysxArticulationAPI on {root_joint.GetPath()}")
        except Exception as e:
            log(f"PhysxArticulationAPI note: {e}")

    # Also ensure Geometry keeps ArticulationRoot (importer default) + Physx API.
    if geometry.IsValid():
        if not geometry.HasAPI(UsdPhysics.ArticulationRootAPI):
            UsdPhysics.ArticulationRootAPI.Apply(geometry)
        try:
            if not geometry.HasAPI(PhysxSchema.PhysxArticulationAPI):
                PhysxSchema.PhysxArticulationAPI.Apply(geometry)
        except Exception as e:
            log(f"PhysxArticulationAPI on Geometry note: {e}")

    # Prefer Geometry for OmniGraph robotPath — that is where links/joints hang.
    art_path = str(geometry.GetPath()) if geometry.IsValid() else robot_root
    # Discover any ArticulationRoot under the robot for logging.
    roots = [
        str(p.GetPath())
        for p in Usd.PrimRange(root)
        if p.HasAPI(UsdPhysics.ArticulationRootAPI)
    ]
    log(f"ArticulationRootAPI prims: {roots}; OmniGraph robotPath={art_path}")
    for _ in range(3):
        simulation_app.update()
    return art_path


def setup_world(
    simulation_app: Any,
    *,
    chess: str = "simple",
    save_path: Optional[Path] = None,
    use_physics: bool = False,
) -> dict:
    """
    Build ground + Piper + chess into the open stage.

    When ``use_physics`` is True, skip FlattenPrims / FK-oriented edits so the
    URDF ArticulationRoot stays valid for PhysX + OmniGraph ArticulationController.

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

    articulation_path = PIPER_PRIM_PATH
    if use_physics:
        # Keep URDF reference. ArticulationRootAPI lives on .../Geometry (and for
        # fixed-base PhysX we also apply it on Physics/root_joint).
        log(f"Physics mode: leaving {PIPER_PRIM_PATH} as URDF reference (no FlattenPrims)")
        articulation_path = ensure_physx_articulation(simulation_app, PIPER_PRIM_PATH)
    else:
        # Flatten so FK xform overrides reliably update the viewport.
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
        log("Building procedural chessboard + OpenChessSet piece meshes...")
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

    # Prefer canonical robot root for transforms; keep articulation_path for OmniGraph.
    if stage.GetPrimAtPath(PIPER_PRIM_PATH).IsValid():
        piper_path = PIPER_PRIM_PATH

    return {
        "stage": stage,
        "piper_path": piper_path,
        "articulation_path": articulation_path,
        "chess_path": CHESS_PRIM_PATH,
    }


def setup_ros_bridge(
    simulation_app: Any,
    piper_path: str,
    *,
    use_playback_tick: bool = False,
) -> str:
    """
    Create Action Graph: subscribe joint commands → ArticulationController,
    publish joint states. Returns graph path.

    When ``use_playback_tick`` is True (PhysX Play), drive the graph from
    OnPlaybackTick each sim frame. Otherwise use OnImpulseEvent and call
    ``tick_ros_bridge()`` from the app loop.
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
    tick_node = "OnPlaybackTick" if use_playback_tick else "OnImpulseEvent"
    tick_type = (
        "omni.graph.action.OnPlaybackTick"
        if use_playback_tick
        else "omni.graph.action.OnImpulseEvent"
    )
    tick_out = f"{tick_node}.outputs:tick" if use_playback_tick else f"{tick_node}.outputs:execOut"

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


def tick_ros_bridge(graph_path: str = "/ActionGraph") -> None:
    """Fire OnImpulseEvent so Publish/Subscribe JointState run this frame."""
    import omni.graph.core as og

    attr = f"{graph_path}/OnImpulseEvent.state:enableImpulse"
    try:
        og.Controller.set(og.Controller.attribute(attr), True)
    except Exception:
        # Playback-tick graphs need no manual impulse.
        pass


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
