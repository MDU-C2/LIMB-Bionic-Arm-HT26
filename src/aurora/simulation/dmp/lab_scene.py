# Majd
"""Visual layout for the front-facing two-table lab demo, in metres."""

from math import cos, sin, tau

import pybullet as p

from aurora.simulation.dmp.table_settings import (
    BENCH_DEPTH_CM,
    BENCH_HEIGHT_CM,
    BENCH_OVERHANG_CM,
    BENCH_SIDE_CM,
    BENCH_WIDTH_CM,
    GUIDE_INSETS_CM,
    GUIDE_LENGTH_CM,
    GUIDE_REAR_CM,
    MARK_DIAMETER_CM,
    TORSO_OVERHANG_CM,
    TORSO_WIDTH_CM,
)
from aurora.simulation.model.robot_model import model_directory

ORANGE = (1, .32, .055, 1)
STEEL = (.54, .58, .62, 1)
CUP = (.97, .90, .74, 1)
WHITE = (.98, .98, .96, 1)
INK = (.15, .16, .18, 1)


def box(center, size, color):
    half = [x / 2 for x in size]
    return p.createMultiBody(
        baseMass=0, basePosition=center,
        baseCollisionShapeIndex=p.createCollisionShape(p.GEOM_BOX, halfExtents=half),
        baseVisualShapeIndex=p.createVisualShape(p.GEOM_BOX, halfExtents=half, rgbaColor=color),
    )


def marker(x, y, z, number):
    # Flat, visual-only ink. Both the ring and numerals appear in video exports.
    centers, sizes, rotations = [], [], []

    def stroke(dx, dy, length, angle):
        centers.append([dx, dy, 0])
        sizes.append([length / 2, .0014, .0003])
        rotations.append(p.getQuaternionFromEuler([0, 0, angle]))

    radius = MARK_DIAMETER_CM / 200
    for i in range(40):
        a = tau * i / 40
        stroke(radius * cos(a), radius * sin(a), radius * tau / 36, a + tau / 4)
    for dy in (-.018, 0, .018):
        stroke(0, dy, .024, 0)
    stroke(-.012, -.009, .018, tau / 4)
    stroke(.012 if number == 2 else -.012, .009, .018, tau / 4)
    for start in range(0, len(sizes), 12):
        part = slice(start, start + 12)
        count = len(sizes[part])
        visual = p.createVisualShapeArray(
            shapeTypes=[p.GEOM_BOX] * count, halfExtents=sizes[part],
            visualFramePositions=centers[part], visualFrameOrientations=rotations[part],
            rgbaColors=[INK] * count,
        )
        body = p.createMultiBody(baseVisualShapeIndex=visual, basePosition=[x, y, z + .0005])
    return body


def build_lab(scene, shoulder):
    x, y, z = shoulder
    p.changeVisualShape(scene.ground_body, -1, textureUniqueId=-1, rgbaColor=(.34, .35, .37, 1))
    for number, center in enumerate(scene.mark_centres, 2):
        ink = marker(*center[:2], scene.table_bounds[1][2], number)
        if number == 3:
            scene.destination_marker_body = ink

    # Short guide lines 1 and 4 near the robot, estimated from the overhead view.
    (_, rear, _), (_, _, top) = scene.table_bounds
    right = scene.table_bounds[0][0]
    for inset in GUIDE_INSETS_CM:
        ink = p.createVisualShape(p.GEOM_BOX, halfExtents=(.001, GUIDE_LENGTH_CM / 200, .0003), rgbaColor=INK)
        p.createMultiBody(baseVisualShapeIndex=ink, basePosition=(right + inset / 100, rear + GUIDE_REAR_CM / 100, top + .0005))

    # Keep the right-hand edge clear for the lowered arm.
    width, depth = BENCH_WIDTH_CM / 100, BENCH_DEPTH_CM / 100
    edge = x + BENCH_SIDE_CM / 100
    front = y + BENCH_OVERHANG_CM / 100
    height = BENCH_HEIGHT_CM / 100
    legs = height - .03
    supports = [box((edge + width / 2, front - depth / 2, height - .015), (width, depth, .03), WHITE)]
    for dx in (.035, width - .035):
        for dy in (.04, depth - .04):
            supports.append(box((edge + dx, front - dy, legs / 2), (.04, .04, legs), STEEL))
    # LIMB1 STL spans 311 mm across, with the shoulder datum 298 mm up.
    # Uprights extend to the broad lower plate around the central boss.
    stand = z - .298 + .035 - height
    for dx in (.025, TORSO_WIDTH_CM / 100 - .095):
        supports.append(box((edge + dx, y, height + stand / 2), (.028, .04, stand), STEEL))
    scene.torso_body = add_torso(shoulder)
    return supports


def add_torso(shoulder, *, facing=1):
    """Attach the same visual shell in the lab and mirrored comparison views."""
    x, y, z = shoulder
    offset = (BENCH_SIDE_CM + TORSO_WIDTH_CM / 2 - TORSO_OVERHANG_CM) / 100
    with model_directory():
        torso = p.createVisualShape(
            p.GEOM_MESH, fileName="arm/limb1_torso.stl",
            meshScale=[.001, TORSO_WIDTH_CM / 31100, .001], rgbaColor=ORANGE,
        )
    return p.createMultiBody(
        baseVisualShapeIndex=torso, basePosition=(x + facing * offset, y, z - .298),
        baseOrientation=p.getQuaternionFromEuler((0, 0, facing * tau / 4)),
    )
