# Majd, Christian
"""Load and inspect the arm models inherited from LIMB-HT25."""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from pathlib import Path
from tempfile import TemporaryDirectory

import pybullet as p

from aurora.simulation.dmp.table_settings import FOREARM_CM, UPPER_ARM_CM

SIM_DIR = Path(__file__).resolve().parent
RIGHT_ARM_JOINTS = (
    "jRightShoulder_rotz",
    "jRightShoulder_roty",
    "jRightShoulder_rotx",
    "jRightElbow_roty",
    "jRightWrist_rotation",
)
RIGHT_HAND_LINK = "right_hand"
LEFT_ARM_JOINTS = (
    "jLeftShoulder_rotz",
    "jLeftShoulder_roty",
    "jLeftShoulder_rotx",
    "jLeftElbow_roty",
    "jLeftWrist_rotation",
)
LEFT_HAND_LINK = "left_hand"
UPPER_ARM_LENGTH_M = UPPER_ARM_CM / 100
FOREARM_LENGTH_M = FOREARM_CM / 100
RIGHT_GRIP_OFFSET_M = (0.105, 0.0, 0.0)
LEFT_GRIP_OFFSET_M = (-0.105, 0.0, 0.0)


JOINT_MAPPING = (
    ("elbow_flexion", "jLeftElbow_roty", 1.0),
    ("shoulder_flexion", "jLeftShoulder_roty", 1.0),
    ("shoulder_abduction", "jLeftShoulder_rotz", -1.0),
    ("shoulder_internal_rotation", "jLeftShoulder_rotx", 1.0),
)


def joint_index(body_uid: int, name: str) -> int:
    """Return the PyBullet index for a named URDF joint."""
    for index in range(p.getNumJoints(body_uid)):
        if p.getJointInfo(body_uid, index)[1].decode("utf-8") == name:
            return index
    raise KeyError(f"Joint not found in URDF: {name}")


@contextmanager
def model_directory():
    """Use ASCII relative mesh paths when loading URDFs on Windows."""
    previous = Path.cwd()
    os.chdir(SIM_DIR)
    try:
        yield
    finally:
        os.chdir(previous)


def load_right_arm(
    client=p,
    base_position=(0.0, 0.0, 0.7),
    base_orientation=(0.0, 0.0, 0.0, 1.0),
) -> int:
    """Load the current five-actuator right arm at the task-scene base pose."""
    with model_directory():
        return client.loadURDF(
            "arm/right_arm.urdf",
            base_position,
            base_orientation,
            useFixedBase=True,
        )


def load_left_arm(
    client=p,
    base_position=(0.0, 0.0, 0.7),
    base_orientation=(0.0, 0.0, 0.0, 1.0),
) -> int:
    """Load the exact X-reflected arm; its URDF contains the mirrored base pose."""
    with model_directory():
        return client.loadURDF(
            "arm/left_arm.urdf",
            base_position,
            base_orientation,
            useFixedBase=True,
        )


def load_lab_arm(
    client=p,
    base_position=(0.0, 0.0, 0.7),
    base_orientation=(0.0, 0.0, 0.0, 1.0),
    *,
    v11=False,
    free_rotation=False,
):
    """Scale visual and collision geometry together, preserving the reference URDF."""
    source = SIM_DIR / "arm" / "left_arm.urdf"
    root = ET.parse(source)
    if free_rotation:
        # Keep finger stops, motor effort and speed in the temporary keyboard model.
        for name in LEFT_ARM_JOINTS:
            joint = root.find(f"./joint[@name='{name}']")
            joint.set("type", "continuous")
            limit = joint.find("limit")
            limit.attrib.pop("lower", None)
            limit.attrib.pop("upper", None)
    elif v11:
        for name in ("jLeftShoulder_roty", "jLeftElbow_roty"):
            root.find(f"./joint[@name='{name}']/limit").set("upper", str(math.pi / 2))
    pivot = root.find("./joint[@name='jLeftShoulder_rotx']/origin")
    shoulder_offset = abs(float(pivot.get("xyz").split()[0]))
    for joint, link, span in (
        ("jLeftElbow_roty", "left_upper_arm", UPPER_ARM_LENGTH_M - shoulder_offset),
        ("jLeftWrist_rotation", "left_forearm", FOREARM_LENGTH_M),
    ):
        origin = root.find(f"./joint[@name='{joint}']/origin")
        xyz = origin.get("xyz").split()
        original = abs(float(xyz[0]))
        length = math.sqrt(span**2 - sum(float(v)**2 for v in xyz[1:]))
        xyz[0] = str(-length)
        origin.set("xyz", " ".join(xyz))
        for mesh in root.findall(f"./link[@name='{link}']//mesh"):
            scale = mesh.get("scale").split()
            scale[2] = str(float(scale[2]) * length / original)
            mesh.set("scale", " ".join(scale))
    # Bullet on Windows cannot resolve absolute mesh paths with non-ASCII characters.
    # Retain the same relative arm/... paths as the unmodified URDF.
    with TemporaryDirectory() as folder, model_directory():
        temp = Path(folder) / "lab.urdf"
        root.write(temp, encoding="utf-8")
        return client.loadURDF(str(temp), base_position, base_orientation, useFixedBase=True)


def link_name_index(body_id: int, client=p) -> dict[str, int]:
    result = {client.getBodyInfo(body_id)[0].decode("utf-8"): -1}
    result.update(
        {
            client.getJointInfo(body_id, index)[12].decode("utf-8"): index
            for index in range(client.getNumJoints(body_id))
        }
    )
    return result


def moving_joint_indices(body_id: int, client=p) -> tuple[int, ...]:
    """Return all movable joints in generalized-coordinate order."""
    entries = [
        (client.getJointInfo(body_id, index)[3], index)
        for index in range(client.getNumJoints(body_id))
        if client.getJointInfo(body_id, index)[3] >= 0
    ]
    return tuple(index for _, index in sorted(entries))


def inspect_model(
    body_id: int,
    client=p,
    urdf_name: str = "right_arm.urdf",
) -> list[dict[str, object]]:
    """Return URDF-origin, motion-limit, mass and inertia data for every joint."""
    rows = []
    # PyBullet reports parent frame positions relative to the parent's inertial
    # frame, which are not the xyz values written in the URDF. Keep both.
    urdf_joints = {
        element.attrib["name"]: element
        for element in ET.parse(SIM_DIR / "arm" / urdf_name).getroot().findall("joint")
    }
    base_name = client.getBodyInfo(body_id)[0].decode("utf-8")
    for index in range(client.getNumJoints(body_id)):
        info = client.getJointInfo(body_id, index)
        dynamics = client.getDynamicsInfo(body_id, index)
        parent_index = info[16]
        parent_name = (
            base_name
            if parent_index < 0
            else client.getJointInfo(body_id, parent_index)[12].decode("utf-8")
        )
        urdf_joint = urdf_joints.get(info[1].decode("utf-8"))
        origin = None if urdf_joint is None else urdf_joint.find("origin")
        rows.append(
            {
                "index": index,
                "q_index": info[3],
                "joint": info[1].decode("utf-8"),
                "parent_link": parent_name,
                "child_link": info[12].decode("utf-8"),
                "type": {
                    client.JOINT_REVOLUTE: "revolute",
                    client.JOINT_PRISMATIC: "prismatic",
                    client.JOINT_FIXED: "fixed",
                }.get(info[2], str(info[2])),
                "axis": list(info[13]),
                "joint_origin_xyz": (
                    [float(value) for value in origin.get("xyz", "0 0 0").split()]
                    if origin is not None
                    else [0.0, 0.0, 0.0]
                ),
                "joint_origin_rpy": (
                    [float(value) for value in origin.get("rpy", "0 0 0").split()]
                    if origin is not None
                    else [0.0, 0.0, 0.0]
                ),
                "bullet_parent_frame_xyz": list(info[14]),
                "bullet_parent_frame_quaternion": list(info[15]),
                "limits_rad": [info[8], info[9]] if info[3] >= 0 else None,
                "max_effort_Nm": info[10],
                "max_speed_rad_s": info[11],
                "damping": info[6],
                "friction": info[7],
                "mass_kg": dynamics[0],
                "local_com_xyz_m": list(dynamics[3]),
                "local_inertia_xyz_kg_m2": list(dynamics[2]),
                "local_inertial_quaternion": list(dynamics[4]),
            }
        )
    return rows
