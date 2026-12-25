# Majd, Christian
"""Reachability and two-link inverse kinematics for the AURORA task scene."""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np
import pybullet as p
from scipy.optimize import least_squares

from aurora.simulation.dmp.table_settings import tabletop
from aurora.simulation.interactive.settings import CUP_START_CLEARANCE_M
from aurora.simulation.model.joint_limits import LEFT_ARM_LIMITS_DEG
from aurora.simulation.model.robot_model import (
    FOREARM_LENGTH_M,
    LEFT_GRIP_OFFSET_M,
    UPPER_ARM_LENGTH_M,
)

SHOULDER_ORIGIN = (0.0, 0.0, 0.0)
HAND_GRIP_LENGTH_M = abs(LEFT_GRIP_OFFSET_M[0])
LOWER_CHAIN_LENGTH_M = FOREARM_LENGTH_M + HAND_GRIP_LENGTH_M

MAX_REACH_M = UPPER_ARM_LENGTH_M + LOWER_CHAIN_LENGTH_M
ELBOW_FLEXION_LIMIT = LEFT_ARM_LIMITS_DEG["elbow_x"]
SHOULDER_FLEXION_LIMIT = LEFT_ARM_LIMITS_DEG["shoulder_y"]
IK_POSITION_TOLERANCE_M = 0.04
MIN_ELBOW_ANGLE_RAD = math.radians(180.0 - ELBOW_FLEXION_LIMIT.upper)
MIN_REACH_M = math.sqrt(
    UPPER_ARM_LENGTH_M**2
    + LOWER_CHAIN_LENGTH_M**2
    - 2.0 * UPPER_ARM_LENGTH_M * LOWER_CHAIN_LENGTH_M * math.cos(MIN_ELBOW_ANGLE_RAD)
)


def _target_components(target: Sequence[float]) -> tuple[float, float, float]:
    """Validate and return a three-dimensional target position."""
    if len(target) != 3:
        raise ValueError("target must contain x, y, and z")
    x, y, z = (float(value) for value in target)
    if not all(math.isfinite(value) for value in (x, y, z)):
        raise ValueError("target coordinates must be finite")
    return x, y, z


def is_reachable(target: Sequence[float]) -> tuple[bool, str]:
    """Check whether the target fits the assisted approach model."""
    try:
        target_x, target_y, target_z = _target_components(target)
    except (TypeError, ValueError) as error:
        return False, f"INVALID TARGET: {error}"

    x = target_x - SHOULDER_ORIGIN[0]
    y = target_y - SHOULDER_ORIGIN[1]
    z = target_z - SHOULDER_ORIGIN[2]
    distance = math.sqrt(x * x + y * y + z * z)

    if distance > MAX_REACH_M:
        return False, f"TOO FAR: target {distance:.2f} m (max {MAX_REACH_M:.2f} m)"
    if distance < MIN_REACH_M:
        return False, f"DEAD ZONE: target {distance:.2f} m (min {MIN_REACH_M:.2f} m)"

    # Targets are in the mounted shoulder's frame. The mirrored arm points
    # along local +Y at zero; negative shoulder-Z turns toward local -X.
    azimuth = 90.0 - math.degrees(math.atan2(y, x))
    azimuth = (azimuth + 180.0) % 360.0 - 180.0
    azimuth_limit = LEFT_ARM_LIMITS_DEG["shoulder_z"]
    if not azimuth_limit.lower <= azimuth <= azimuth_limit.upper:
        return False, f"AZIMUTH OUT OF LIMIT: {azimuth:.1f} deg"

    horizontal_distance = math.hypot(x, y)
    shoulder, elbow = calculate_ik_angles(horizontal_distance, z)
    if not SHOULDER_FLEXION_LIMIT.lower <= shoulder <= SHOULDER_FLEXION_LIMIT.upper:
        return False, f"SHOULDER OUT OF LIMIT: {shoulder:.1f} deg"
    if not ELBOW_FLEXION_LIMIT.lower <= elbow <= ELBOW_FLEXION_LIMIT.upper:
        return False, f"ELBOW OUT OF LIMIT: {elbow:.1f} deg"
    reached_horizontal, reached_height = _planar_position(shoulder, elbow)
    residual = math.hypot(
        reached_horizontal - horizontal_distance,
        reached_height - z,
    )
    if residual > IK_POSITION_TOLERANCE_M:
        return False, f"JOINT-LIMIT REACH ERROR: {residual:.2f} m"

    return True, f"OK: target is reachable ({distance:.2f} m)"


def calculate_ik_angles(
    horizontal_distance: float,
    height_difference: float,
) -> tuple[float, float]:
    """Find shoulder and elbow angles within the arm's reach."""
    horizontal_distance = float(horizontal_distance)
    height_difference = float(height_difference)
    if not all(math.isfinite(value) for value in (horizontal_distance, height_difference)):
        raise ValueError("IK distances must be finite")
    if horizontal_distance < 0:
        raise ValueError("horizontal distance cannot be negative")

    target_distance = math.hypot(horizontal_distance, height_difference)
    safe_distance = max(MIN_REACH_M, min(target_distance, MAX_REACH_M))

    alpha_cosine = (UPPER_ARM_LENGTH_M**2 + safe_distance**2 - LOWER_CHAIN_LENGTH_M**2) / (
        2.0 * UPPER_ARM_LENGTH_M * safe_distance
    )
    gamma_cosine = (UPPER_ARM_LENGTH_M**2 + LOWER_CHAIN_LENGTH_M**2 - safe_distance**2) / (
        2.0 * UPPER_ARM_LENGTH_M * LOWER_CHAIN_LENGTH_M
    )
    alpha = math.degrees(math.acos(max(-1.0, min(1.0, alpha_cosine))))
    gamma = math.degrees(math.acos(max(-1.0, min(1.0, gamma_cosine))))
    target_slope = math.degrees(math.atan2(height_difference, horizontal_distance))

    # Elbow flexion is positive in the left-arm model.
    shoulder_elevation = alpha - target_slope
    elbow_flexion = 180.0 - gamma
    return shoulder_elevation, elbow_flexion


def _planar_position(shoulder_deg: float, elbow_deg: float) -> tuple[float, float]:
    """Return horizontal reach and height for left-arm flexion angles."""
    shoulder = math.radians(shoulder_deg)
    lower = shoulder - math.radians(elbow_deg)
    return (
        UPPER_ARM_LENGTH_M * math.cos(shoulder) + LOWER_CHAIN_LENGTH_M * math.cos(lower),
        -UPPER_ARM_LENGTH_M * math.sin(shoulder) - LOWER_CHAIN_LENGTH_M * math.sin(lower),
    )


def fit_side_approach(sim, approach):
    """Translate the reference approach to the cup and preserve palm tilt."""
    reference = np.array(tabletop()[2][0])
    reference[2] += CUP_START_CLEARANCE_M
    shift = np.asarray(sim.target_position) - reference
    if np.linalg.norm(shift) < 0.0005:
        return approach

    names = ("shoulder_x", "shoulder_y", "shoulder_z", "elbow_x", "wrist_rotation")
    indices = [sim.joint_indices[name] for name in names]
    bounds = [[getattr(LEFT_ARM_LIMITS_DEG[name], end) for name in names]
              for end in ("lower", "upper")]
    saved = p.getJointStates(sim.robot_body, indices)

    def hand(angles):
        for index, value in zip(indices, angles, strict=True):
            p.resetJointState(sim.robot_body, index, math.radians(value))
        state = p.getLinkState(sim.robot_body, sim.hand_link_index, computeForwardKinematics=True)
        return np.array(state[4]), np.array(p.getMatrixFromQuaternion(state[5])).reshape(3, 3)

    def fit(seed):
        origin, rotation = hand(seed)
        local_cup = rotation.T @ (reference - origin)

        def residual(angles):
            pos, rot = hand(angles)
            return np.r_[pos + rot @ local_cup - sim.target_position,
                         0.2 * (rot[2] - rotation[2]), 0.00004 * (angles - seed)]

        result = least_squares(residual, seed, bounds=bounds, diff_step=0.001, max_nfev=60)
        if np.linalg.norm(result.fun[:3]) > 0.004:
            raise ValueError("No side grip within 4 mm of the cup")
        return tuple(result.x)

    try:
        return tuple(fit(seed) for seed in approach)
    finally:
        for index, state in zip(indices, saved, strict=True):
            p.resetJointState(sim.robot_body, index, state[0], state[1])
