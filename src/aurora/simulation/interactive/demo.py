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


# Joint angles for the default table and cup, in shoulder X/Y/Z, elbow, wrist order.
# Align the palm vertically before moving sideways to the cup at mid-height.
CUP_SIDE_GRIP = (9.6, 43.43, -21.14, 42.62, 82.86)
CUP_GRIP_CURL = 0.82
CUP_TRANSFER = (
    ("Turn the wrist beside the cup", 1.2, (9.11, 40.13, -26.99, 45.12, 83.53, 0)),
    ("Lower beside the cup", 0.65, (9.11, 45.13, -26.99, 45.12, 83.53, 0)),
    ("Approach from the side", 0.8, (*CUP_SIDE_GRIP, 0)),
    ("Wrap fingers around the cup", 0.65, (*CUP_SIDE_GRIP, CUP_GRIP_CURL)),
    ("Grip the cup", 0.25, True),
    ("Lift upright", 0.8, (9.91, 37.85, -21.10, 40.77, 82.56, CUP_GRIP_CURL)),
    ("Carry upright", 1.1, (-36.37, 33.71, -28.33, 44.78, 119.83, CUP_GRIP_CURL)),
    ("Align over the marker", 0.9, (-39.5, 26.49, -13.4, 32.86, 124.70, CUP_GRIP_CURL)),
    ("Lower onto the marker", 1.0, (-11.68, 33.10, -5.00, 28.18, 98.98, CUP_GRIP_CURL)),
    ("Release", 0.6, False),
    ("Retreat sideways", 0.8, (-11.84, 42.98, -13.11, 48.85, 97.76, 0)),
    ("Check placement", 0.7, None),
)


def has_side_grip_contact(simulator):
    """Require the thumb and an opposing fingertip to reach the mug before attaching it."""
    fingers = ("thumb", "index", "middle", "ring", "pinky")
    touching = {
        finger for finger in fingers
        if simulator.fingertip_link_indices[finger] >= 0
        and p.getClosestPoints(
            simulator.robot_body, simulator.target_body, 0.003,
            linkIndexA=simulator.fingertip_link_indices[finger],
        )
    }
    return "thumb" in touching and len(touching) >= 2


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
            self.phases = deque((*TABLETOP_ENTRY, *CUP_TRANSFER))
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
            grip = has_side_grip_contact(simulator) or None
        elif action is False:
            grip = False
        simulator.update_grasp(scripted=True, grip=grip)

        if self.elapsed >= duration:
            if action is True and simulator.grasp_transform is None:
                self.status = "Grip failed: fingers did not reach both sides of the cup"
                self.finished = True
                return
            self.phases.popleft()
            self.origin = None
            self.elapsed = 0.0
