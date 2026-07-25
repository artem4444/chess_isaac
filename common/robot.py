"""Piper articulation helpers (import only after SimulationApp is running)."""

from __future__ import annotations

from typing import Iterable, Optional, Sequence

import numpy as np

from common.paths import (
    ARM_JOINT_NAMES,
    GRIPPER_CLOSED,
    GRIPPER_JOINT_NAMES,
    GRIPPER_OPEN,
    HOME_ARM_POSITIONS,
    PIPER_PRIM_PATH,
)


def log(msg: str) -> None:
    print(f"[piper_chess.robot] {msg}", flush=True)


class PiperRobot:
    """Thin wrapper around SingleArticulation for arm + gripper control."""

    def __init__(self, prim_path: str = PIPER_PRIM_PATH):
        from isaacsim.core.prims import SingleArticulation

        self.prim_path = prim_path
        self._art = SingleArticulation(prim_path=prim_path, name="piper")
        self._initialized = False

    def initialize(self) -> None:
        self._art.initialize()
        self._initialized = True
        names = list(self._art.dof_names)
        log(f"Initialized {self.prim_path} dofs={names}")

    @property
    def articulation(self):
        return self._art

    def _ensure(self) -> None:
        if not self._initialized:
            self.initialize()

    def get_joint_positions(self) -> np.ndarray:
        self._ensure()
        return np.array(self._art.get_joint_positions(), dtype=float)

    def set_joint_positions(
        self,
        positions: Sequence[float],
        joint_indices: Optional[Sequence[int]] = None,
    ) -> None:
        self._ensure()
        pos = np.asarray(positions, dtype=float)
        if joint_indices is not None:
            self._art.set_joint_positions(pos, joint_indices=list(joint_indices))
        else:
            self._art.set_joint_positions(pos)
        # Keep targets in sync for position drives
        try:
            self._art.set_joint_position_targets(pos, joint_indices=list(joint_indices) if joint_indices else None)
        except Exception:
            pass

    def set_named_positions(self, names: Iterable[str], positions: Sequence[float]) -> None:
        self._ensure()
        name_list = list(self._art.dof_names)
        idx = []
        for n in names:
            if n not in name_list:
                raise KeyError(f"Joint '{n}' not in articulation dofs: {name_list}")
            idx.append(name_list.index(n))
        self.set_joint_positions(positions, joint_indices=idx)

    def set_arm_positions(self, positions: Sequence[float]) -> None:
        if len(positions) != len(ARM_JOINT_NAMES):
            raise ValueError(f"Expected {len(ARM_JOINT_NAMES)} arm joints")
        self.set_named_positions(ARM_JOINT_NAMES, positions)

    def set_gripper(self, open_: bool = True) -> None:
        targets = GRIPPER_OPEN if open_ else GRIPPER_CLOSED
        try:
            self.set_named_positions(GRIPPER_JOINT_NAMES, targets)
        except KeyError as e:
            log(f"Gripper joints missing, skip: {e}")

    def home(self) -> None:
        self.set_arm_positions(HOME_ARM_POSITIONS)
        self.set_gripper(open_=True)

    def dof_index(self, joint_name: str) -> int:
        self._ensure()
        return list(self._art.dof_names).index(joint_name)


def apply_joint_targets(
    prim_path: str,
    joint_targets: dict[str, float],
    *,
    quiet: bool = True,
) -> int:
    """
    Pose joints without ROS / without requiring timeline play.

    ``joint_targets`` are ROS units (radians revolute, metres prismatic).
    USD angular Drive / JointState attrs use degrees — converted here.

    Returns number of joints updated.
    """
    import math

    import omni.usd
    from pxr import PhysxSchema, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    root = stage.GetPrimAtPath(prim_path)
    if not root.IsValid():
        raise RuntimeError(f"Invalid prim {prim_path}")

    updated = 0
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if not path.startswith(prim_path.rstrip("/") + "/") and path != prim_path:
            if not path.startswith(prim_path):
                continue
        name = prim.GetName()
        if name not in joint_targets:
            continue
        value = float(joint_targets[name])

        # Prefer existing drive axis (revolute=angular, prismatic=linear)
        axis = "angular"
        drive = UsdPhysics.DriveAPI.Get(prim, "angular")
        if not drive:
            drive = UsdPhysics.DriveAPI.Get(prim, "linear")
            if drive:
                axis = "linear"
            else:
                drive = UsdPhysics.DriveAPI.Apply(prim, "angular")

        # Angular USD attrs are degrees; linear stays metres.
        usd_value = math.degrees(value) if axis == "angular" else value

        tattr = drive.GetTargetPositionAttr()
        if not tattr:
            tattr = drive.CreateTargetPositionAttr(0.0)
        tattr.Set(usd_value)

        try:
            state = PhysxSchema.JointStateAPI.Get(prim, axis)
            if not state:
                state = PhysxSchema.JointStateAPI.Apply(prim, axis)
            pattr = state.GetPositionAttr()
            if not pattr:
                pattr = state.CreatePositionAttr(0.0)
            pattr.Set(usd_value)
            vattr = state.GetVelocityAttr()
            if not vattr:
                vattr = state.CreateVelocityAttr(0.0)
            vattr.Set(0.0)
        except Exception:
            for attr_name in (
                f"state:{axis}:physics:position",
                f"state:{axis}:physics:velocity",
            ):
                attr = prim.GetAttribute(attr_name)
                if attr and "position" in attr_name:
                    attr.Set(usd_value)
                elif attr and "velocity" in attr_name:
                    attr.Set(0.0)

        updated += 1

    # Viewport meshes only move if link Xforms update (PhysX Play is unsafe here).
    try:
        from common.kinematics import apply_kinematic_pose

        n_links = apply_kinematic_pose(prim_path, joint_targets)
        if not quiet:
            log(f"Kinematic pose links={n_links}")
    except Exception as e:
        # Always surface — silent FK failure looks like "ROS works but arm frozen".
        log(f"Kinematic pose failed: {e}")

    if not quiet:
        log(f"Joint targets applied: {updated}/{len(joint_targets)}")
    return updated


# Back-compat alias
def set_drive_targets_usd(
    prim_path: str,
    joint_targets: dict[str, float],
    *,
    quiet: bool = False,
) -> None:
    apply_joint_targets(prim_path, joint_targets, quiet=quiet)
