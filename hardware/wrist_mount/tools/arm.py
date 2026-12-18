"""Elbo arm kinematics and where the printed sensor parts sit on it (for clearance checks and renders).

Reads the Elbo sim URDF (elbo submodule) and poses each link's visual mesh for a joint configuration.
Units: metres, like the URDF. The printed parts are modelled in mm and scaled here.
"""

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
from trimesh.transformations import euler_matrix, rotation_matrix

REPO = Path(__file__).resolve().parents[3]
URDF = REPO / "elbo/src/elbo_description/urdf/elbo.sim.urdf"
BUILD = Path(__file__).resolve().parents[1] / "build"

ARM = ["base", "turret", "upper_arm", "forearm", "roll_link", "wrist", "gripper_carriage", "gripper_pinion", "jaw_a", "jaw_b"]
JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]

# ElRobot Gripper_Base.stl frame (mm) -> Elbo gripper_carriage link frame (m). Found by fitting the ElRobot
# gripper to the URDF gripper mesh with its camera removed: axis-aligned rotation, translation by trimmed ICP,
# median surface gap 1.1 mm (the URDF mesh is a slightly different revision of the same part).
T_CARRIAGE_FROM_ELROBOT = np.array([
    [0.0, -1.0, 0.0, 0.00464],
    [0.0, 0.0, 1.0, -0.03525],
    [-1.0, 0.0, 0.0, -0.03068],
    [0.0, 0.0, 0.0, 1.0],
])
MOUNT_IN_ELROBOT_MM = (-12.1, 0.0, 50.5)  # wrist-mount frame origin in the Gripper_Base frame (see wrist_mount.py)

# Forearm cradle on the forearm's top face (forearm link frame, m). Cradle frame: x along the forearm,
# z out of the face. The face is flat at y = 15 mm for x in [-48, -20] mm and z in [-2, 34] mm.
CRADLE_ORIGIN_MM = (-33.5, 15.0, 16.0)
T_FOREARM_FROM_CRADLE = np.array([
    [1.0, 0.0, 0.0, CRADLE_ORIGIN_MM[0] / 1000],
    [0.0, 0.0, 1.0, CRADLE_ORIGIN_MM[1] / 1000],
    [0.0, -1.0, 0.0, CRADLE_ORIGIN_MM[2] / 1000],
    [0.0, 0.0, 0.0, 1.0],
])


def _T(el) -> np.ndarray:
    o = el.find("origin")
    xyz = [float(v) for v in o.get("xyz", "0 0 0").split()] if o is not None else [0.0] * 3
    rpy = [float(v) for v in o.get("rpy", "0 0 0").split()] if o is not None else [0.0] * 3
    T = euler_matrix(*rpy, "sxyz")
    T[:3, 3] = xyz
    return T


_root = ET.parse(URDF).getroot()
joints = {j.get("name"): j for j in _root.findall("joint")}
links = {l.get("name"): l for l in _root.findall("link")}
_child_joint = {j.find("child").get("link"): j for j in joints.values()}


def limits(name: str) -> tuple[float, float]:
    lim = joints[name].find("limit")
    return float(lim.get("lower")), float(lim.get("upper"))


def joint_local(j, q: float) -> np.ndarray:
    T = _T(j)
    axis = [float(v) for v in j.find("axis").get("xyz").split()] if j.find("axis") is not None else [0, 0, 1]
    if j.get("type") in ("revolute", "continuous"):
        T = T @ rotation_matrix(q, axis)
    elif j.get("type") == "prismatic":
        M = np.eye(4)
        M[:3, 3] = np.array(axis) * q
        T = T @ M
    return T


def link_T(name: str, q: dict) -> np.ndarray:
    """Pose of a link in the base_link frame. Mimic joints (gripper jaws) are left at 0."""
    T = np.eye(4)
    while name in _child_joint:
        j = _child_joint[name]
        T = joint_local(j, q.get(j.get("name"), 0.0)) @ T
        name = j.find("parent").get("link")
    return T


def visual(name: str, drop_camera: bool = True) -> trimesh.Trimesh:
    """A link's visual mesh in its link frame. The gripper's built-in camera and its arm are removed."""
    v = links[name].find("visual")
    m = trimesh.load(URDF.parent / v.find("geometry/mesh").get("filename"), force="mesh")
    m.apply_transform(_T(v))
    if name == "gripper_carriage" and drop_camera:
        # The camera and its mount are separate shells that start 14 mm out on +y.
        m = trimesh.util.concatenate([p for p in m.split(only_watertight=False) if p.bounds[0][1] < 0.014])
    return m


def mount_to_carriage() -> np.ndarray:
    """Wrist-mount frame (mm) -> gripper_carriage frame (m)."""
    S = np.diag([0.001, 0.001, 0.001, 1.0])
    S[:3, 3] = np.array(MOUNT_IN_ELROBOT_MM) / 1000
    return T_CARRIAGE_FROM_ELROBOT @ S


def cradle_to_forearm() -> np.ndarray:
    """Cradle frame (mm) -> forearm frame (m)."""
    return T_FOREARM_FROM_CRADLE @ np.diag([0.001, 0.001, 0.001, 1.0])
