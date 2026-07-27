"""Pose Piper link Xforms without PhysX, preserving Isaac's imported rest poses.

Isaac's URDF import places every link as a *sibling* under ``/World/piper`` (flat).
Writing absolute URDF FK (or per-link ``rest @ inv(fk0) @ fk``) breaks the mesh
origins and explodes the arm.

Correct approach: keep Isaac's rest *relative* geometry between URDF parent/child
links, and only apply each joint's motion:

  Rel0(child) = inv(T_rest[parent]) @ T_rest[child]
  T(child)    = T(parent) @ Rel0(child) @ JointMotion(q)

At q=0 this reproduces the imported assembly; nonzero q moves the chain without
pulling links apart. Nested USD (link under link) uses the same joint motion on
the child's local rest: ``T_rest[child] @ JointMotion(q)``.

Gf.Matrix4d is row-vector; FK math is column-vector — transpose on convert.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import numpy as np

from common.paths import PIPER_URDF


def log(msg: str) -> None:
    print(f"[piper_chess.kin] {msg}", flush=True)


def _v3(s: str) -> np.ndarray:
    return np.array([float(x) for x in s.split()], dtype=float)


def _axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = axis / (np.linalg.norm(axis) + 1e-12)
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array(
        [
            [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
        ],
        dtype=float,
    )


def _T(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = t
    return M


def _gf_matrix_to_T(m) -> np.ndarray:
    """Gf.Matrix4d (row-vector) → column-vector 4x4 (transpose)."""
    rows = np.array([[float(m[i][j]) for j in range(4)] for i in range(4)], dtype=float)
    return rows.T


def _T_to_gf_matrix(T: np.ndarray):
    """Column-vector 4x4 → Gf.Matrix4d (row-vector via transpose).

    Preserves scale/shear in the linear block — do NOT SVD-orthogonalize,
    or mesh scale from the URDF importer is destroyed and the arm looks frozen.
    """
    from pxr import Gf

    M = np.asarray(T, dtype=float).T  # column → row for Gf
    return Gf.Matrix4d(
        float(M[0, 0]), float(M[0, 1]), float(M[0, 2]), float(M[0, 3]),
        float(M[1, 0]), float(M[1, 1]), float(M[1, 2]), float(M[1, 3]),
        float(M[2, 0]), float(M[2, 1]), float(M[2, 2]), float(M[2, 3]),
        float(M[3, 0]), float(M[3, 1]), float(M[3, 2]), float(M[3, 3]),
    )


@dataclass
class JointSpec:
    name: str
    joint_type: str
    parent: str
    child: str
    xyz: np.ndarray
    rpy: np.ndarray
    axis: np.ndarray


def load_urdf_joints(urdf_path: Path = PIPER_URDF) -> List[JointSpec]:
    root = ET.parse(urdf_path).getroot()
    joints: List[JointSpec] = []
    for j in root.findall("joint"):
        origin = j.find("origin")
        xyz = _v3(origin.get("xyz", "0 0 0")) if origin is not None else np.zeros(3)
        rpy = _v3(origin.get("rpy", "0 0 0")) if origin is not None else np.zeros(3)
        axis_el = j.find("axis")
        axis = _v3(axis_el.get("xyz", "0 0 1")) if axis_el is not None else np.array([0.0, 0.0, 1.0])
        joints.append(
            JointSpec(
                name=j.get("name", ""),
                joint_type=j.get("type", "fixed"),
                parent=j.find("parent").get("link"),
                child=j.find("child").get("link"),
                xyz=xyz,
                rpy=rpy,
                axis=axis,
            )
        )
    return joints


def _joint_motion(j: JointSpec, q: float) -> np.ndarray:
    if j.joint_type == "revolute":
        return _T(_axis_angle_matrix(j.axis, q), np.zeros(3))
    if j.joint_type == "prismatic":
        return _T(np.eye(3), j.axis * q)
    return np.eye(4)


class KinematicPoser:
    def __init__(self, robot_prim_path: str, urdf_path: Path = PIPER_URDF) -> None:
        self.robot_prim_path = robot_prim_path.rstrip("/")
        self.joints = load_urdf_joints(urdf_path)
        self._link_prims: Dict[str, object] = {}
        self._rest_local: Dict[str, np.ndarray] = {}
        self._rel0: Dict[str, np.ndarray] = {}  # child -> inv(rest_parent) @ rest_child
        self._usd_parent: Dict[str, str] = {}
        self._nested = False
        self._ready = False
        self._base_link = "base_link"
        self._topo: List[JointSpec] = []
        self._logged_motion = False

    def _build_topo(self) -> None:
        children: Dict[str, List[JointSpec]] = {}
        for j in self.joints:
            children.setdefault(j.parent, []).append(j)
        self._topo = []
        order = [self._base_link]
        seen = {self._base_link}
        qi = 0
        while qi < len(order):
            parent = order[qi]
            qi += 1
            for j in children.get(parent, []):
                self._topo.append(j)
                if j.child not in seen:
                    order.append(j.child)
                    seen.add(j.child)

    def _find_link_prims_and_rest(self) -> None:
        import omni.usd
        from pxr import Usd, UsdGeom

        stage = omni.usd.get_context().get_stage()
        root = stage.GetPrimAtPath(self.robot_prim_path)
        if not root.IsValid():
            raise RuntimeError(f"Robot prim missing: {self.robot_prim_path}")

        names = {self._base_link}
        for j in self.joints:
            names.add(j.parent)
            names.add(j.child)

        found: Dict[str, Usd.Prim] = {}
        for name in names:
            direct = stage.GetPrimAtPath(f"{self.robot_prim_path}/{name}")
            if direct.IsValid():
                found[name] = direct
        for prim in stage.Traverse():
            path = str(prim.GetPath())
            if not path.startswith(self.robot_prim_path + "/"):
                continue
            name = prim.GetName()
            if name in names and name not in found:
                found[name] = prim

        missing = names - set(found)
        if missing:
            log(f"WARNING: missing link prims: {sorted(missing)}")
        self._link_prims = found

        self._usd_parent = {}
        for name, prim in found.items():
            parent = prim.GetParent()
            self._usd_parent[name] = parent.GetName() if parent else ""
            xf = UsdGeom.Xformable(prim)
            self._rest_local[name] = _gf_matrix_to_T(xf.GetLocalTransformation())

        link_names = set(found)
        self._nested = any(self._usd_parent.get(n) in link_names for n in link_names)

        self._build_topo()
        self._rel0 = {}
        for j in self._topo:
            Tp = self._rest_local.get(j.parent)
            Tc = self._rest_local.get(j.child)
            if Tp is None or Tc is None:
                continue
            if self._nested:
                # Child local is already parent-relative.
                self._rel0[j.child] = Tc.copy()
            else:
                self._rel0[j.child] = np.linalg.inv(Tp) @ Tc

        self._ready = True
        chain = ", ".join(f"{n}←{self._usd_parent.get(n)}" for n in sorted(found))
        log(
            f"FK ready nested={self._nested} links={len(found)} "
            f"mode={'nested-local' if self._nested else 'flat-chain-rel'} "
            f"parents=[{chain}]"
        )

    def _write_local_T(self, link: str, T: np.ndarray) -> None:
        """Author a single matrix xform on the root layer (override URDF reference)."""
        from pxr import Usd, UsdGeom

        prim = self._link_prims.get(link)
        if prim is None:
            return
        stage = prim.GetStage()
        # Referenced Piper USD: write overs on the stage root layer so viewport sees them.
        with Usd.EditContext(stage, stage.GetEditTarget().GetLayer()):
            xf = UsdGeom.Xformable(prim)
            # MakeMatrixXform clears prior ops and installs one transformOp — required so
            # opinions from the URDF reference do not keep fighting our FK.
            op = xf.MakeMatrixXform()
            op.Set(_T_to_gf_matrix(T))

    def apply(self, joint_targets: Dict[str, float]) -> int:
        if not self._ready:
            self._find_link_prims_and_rest()

        qmap = {j.name: 0.0 for j in self.joints if j.joint_type != "fixed"}
        qmap.update({k: float(v) for k, v in joint_targets.items()})

        if self._nested:
            for link, T_rest in self._rest_local.items():
                self._write_local_T(link, T_rest)
            for j in self._topo:
                T_rest = self._rest_local.get(j.child)
                if T_rest is None:
                    continue
                q = float(qmap.get(j.name, 0.0)) if j.joint_type != "fixed" else 0.0
                self._write_local_T(j.child, T_rest @ _joint_motion(j, q))
            if any(abs(float(v)) > 0.05 for v in qmap.values()):
                tip = self._link_prims.get("link6") or self._link_prims.get("link5")
                tip_xyz = "?"
                if tip is not None:
                    from pxr import Usd, UsdGeom

                    w = UsdGeom.Xformable(tip).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                    tip_xyz = f"({float(w[3][0]):.3f},{float(w[3][1]):.3f},{float(w[3][2]):.3f})"
                sample = {k: round(float(qmap[k]), 3) for k in ("joint1", "joint2", "joint3") if k in qmap}
                # Log first motion and whenever tip jumps (proves viewport FK is updating).
                tip_key = tip_xyz
                if not self._logged_motion or tip_key != getattr(self, "_last_tip_log", None):
                    if not self._logged_motion or abs(float(qmap.get("joint2", 0.0)) - getattr(self, "_last_j2_log", 0.0)) > 0.15:
                        log(f"nested FK applied sample={sample} link6_world={tip_xyz}")
                        self._last_tip_log = tip_key
                        self._last_j2_log = float(qmap.get("joint2", 0.0))
                        self._logged_motion = True
            return len(self._rest_local)

        # Flat: all link xforms are relative to robot root — rebuild chain.
        T_pose: Dict[str, np.ndarray] = {}
        T_base = self._rest_local.get(self._base_link, np.eye(4))
        T_pose[self._base_link] = T_base
        self._write_local_T(self._base_link, T_base)

        for j in self._topo:
            if j.parent not in T_pose:
                continue
            Rel0 = self._rel0.get(j.child)
            if Rel0 is None:
                continue
            q = float(qmap.get(j.name, 0.0)) if j.joint_type != "fixed" else 0.0
            T_child = T_pose[j.parent] @ Rel0 @ _joint_motion(j, q)
            T_pose[j.child] = T_child
            self._write_local_T(j.child, T_child)

        # Any link not in the URDF chain: keep rest.
        for link, T_rest in self._rest_local.items():
            if link not in T_pose:
                self._write_local_T(link, T_rest)
                T_pose[link] = T_rest

        if not self._logged_motion and any(abs(float(v)) > 1e-3 for v in qmap.values()):
            self._logged_motion = True
            parts = []
            for j in self._topo:
                if j.child not in T_pose or j.parent not in T_pose:
                    continue
                d = float(np.linalg.norm(T_pose[j.child][:3, 3] - T_pose[j.parent][:3, 3]))
                parts.append(f"{j.name}:{d:.3f}")
            # Rest gaps for comparison (revolute must preserve these magnitudes).
            rest_parts = []
            for j in self._topo:
                Rel0 = self._rel0.get(j.child)
                if Rel0 is None:
                    continue
                rest_parts.append(f"{j.name}:{float(np.linalg.norm(Rel0[:3, 3])):.3f}")
            log(
                "motion gaps "
                + " ".join(parts[:6])
                + " | rest "
                + " ".join(rest_parts[:6])
            )

        return len(T_pose)


_POSER: Optional[KinematicPoser] = None
_FK_FAILS = 0


def apply_kinematic_pose(robot_prim_path: str, joint_targets: Dict[str, float]) -> int:
    global _POSER, _FK_FAILS
    try:
        if _POSER is None or _POSER.robot_prim_path != robot_prim_path.rstrip("/"):
            _POSER = KinematicPoser(robot_prim_path)
        return _POSER.apply(joint_targets)
    except Exception as e:
        _FK_FAILS += 1
        if _FK_FAILS <= 5:
            log(f"FK apply failed #{_FK_FAILS}: {e}")
        raise


def reset_kinematic_poser() -> None:
    global _POSER, _FK_FAILS
    _POSER = None
    _FK_FAILS = 0
