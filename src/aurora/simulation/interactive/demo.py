# Majd, Christian
"""Repeatable cup and gesture demos for the default simulator scene."""

import math
from collections import deque

import pybullet as p

from aurora.simulation.interactive.arm_control import (
    get_angles_deg,
    set_elbow,
    set_shoulder,
    set_wrist,
)
from aurora.simulation.interactive.kinematics import calculate_ik_angles
from aurora.simulation.interactive.settings import (
    LOWERED_POSE_DEG,
    MAX_GRASP_CURL,
    TABLETOP_ENTRY_POSES_DEG,
)

# Lift outside the table, bend the elbow, then line up with the task scene.
TABLETOP_ENTRY = tuple(
    (label, duration, (0, *pose, 0, 0))
    for (label, duration), pose in zip(
        (
            ("Lift beside the table", 0.9),
            ("Bend the elbow", 0.8),
            ("Turn toward the table", 0.4),
            ("Ready at the table", 0.3),
        ),
        TABLETOP_ENTRY_POSES_DEG,
        strict=True,
    )
)


class DemoSequence:
    """Advance the simulator through poses, then check the result in PyBullet."""

    def __init__(self, mode):
        self.mode = mode
        self.phases = None
        self.status = "Starting demo"
        self.origin = None
        self.elapsed = 0.0
        self.finished = False

    def setup(self, simulator):
        if self.mode == "cup":
            x, y, z = simulator.target_relative_position
            shoulder, elbow = calculate_ik_angles(math.hypot(x, y), z)
            azimuth = 90 - math.degrees(math.atan2(y, x))
            self.phases = deque(
                [
                    *TABLETOP_ENTRY,
                    ("Line up with the cup", 1.1, (0, 25, azimuth, elbow, 0, 0)),
                    ("Approach", 0.9, (0, shoulder, azimuth, elbow, 0, 0)),
                    ("Grip the cup", 0.25, True),
                    ("Lift", 0.8, (0, 25, azimuth, elbow, 0, 0.1)),
                    ("Carry", 0.9, (0, 25, -5, 40, 0, MAX_GRASP_CURL)),
                    ("Align over the marker", 0.8, (-30, 30, -5, 40, 0, MAX_GRASP_CURL)),
                    ("Release", 0.5, False),
                    ("Check placement", 1.0, None),
                ]
            )
        else:
            self.phases = deque(
                [
                    *TABLETOP_ENTRY,
                    ("Raise the hand", 1.1, (0, 25, -5, 78, 45, 0)),
                    ("Wave left", 0.45, (15, 25, -5, 78, 15, 0)),
                    ("Wave right", 0.6, (-15, 25, -5, 78, 75, 0)),
                    ("Wave left", 0.6, (15, 25, -5, 78, 15, 0)),
                    ("Centre the wrist", 0.5, (0, 25, -5, 78, 45, 0)),
                    ("Close the hand", 0.65, (0, 25, -5, 78, 45, MAX_GRASP_CURL)),
                    ("Open the hand", 0.65, (0, 25, -5, 78, 45, 0)),
                    ("Return to ready", 1.1, (0, 45, -35, 45, 0, 0)),
                    ("Align beside the table", 0.4, (0, 45, -40, 40, 0, 0)),
                    ("Straighten the elbow", 0.8, (0, 45, -40, 0, 0, 0)),
                    ("Lower the arm", 0.9, (*LOWERED_POSE_DEG.values(), 0)),
                ]
            )

    def step(self, simulator):
        if self.phases is None:
            self.setup(simulator)
        if not self.phases:
            self.finished = True
            self.status = "Gesture complete"
            if self.mode == "cup":
                position, _ = p.getBasePositionAndOrientation(simulator.target_body)
                on_table = p.getContactPoints(simulator.target_body, simulator.table_body)
                placed = math.dist(position[:2], simulator.target_destination_position[:2]) < 0.04
                self.status = (
                    "Cup placed on the marker" if placed and on_table else "Cup missed the marker"
                )
            return

        self.status, duration, action = self.phases[0]
        self.elapsed += simulator.loop_dt_s
        grip = None
        if isinstance(action, tuple):
            if self.origin is None:
                self.origin = (*get_angles_deg(simulator.arm).values(), simulator.arm.hand.curl)
            progress = min(1.0, self.elapsed / duration)
            smooth = progress * progress * (3 - 2 * progress)
            x, y, z, elbow, wrist, curl = (
                start + (end - start) * smooth
                for start, end in zip(self.origin, action, strict=True)
            )
            set_shoulder(simulator.arm, x=x, y=y, z=z)
            set_elbow(simulator.arm, x=elbow)
            set_wrist(simulator.arm, wrist)
            simulator.arm.hand.curl = curl
        elif action is True and simulator.grasp_transform is None:
            grip = True
        elif action is False:
            grip = False
        simulator.update_grasp(scripted=True, grip=grip)

        if self.elapsed >= duration:
            if action is True and simulator.grasp_transform is None:
                self.status = "Grip failed: cup outside reach"
                self.finished = True
                return
            self.phases.popleft()
            self.origin = None
            self.elapsed = 0.0
