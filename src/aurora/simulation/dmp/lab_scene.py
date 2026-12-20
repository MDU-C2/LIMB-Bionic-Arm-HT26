# Majd
"""Visual layout for the front-facing two-table lab demo, in metres."""

from math import cos, sin, tau

import pybullet as p

from aurora.simulation.model.robot_model import SIM_DIR

CAMERA = (1.83, 158, -28, [-0.12, 0.32, 0.79])
ORANGE = (1, .32, .055, 1)
STEEL = (.54, .58, .62, 1)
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

    for i in range(40):
        a = tau * i / 40
        stroke(.040 * cos(a), .040 * sin(a), .007, a + tau / 4)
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
        p.createMultiBody(baseVisualShapeIndex=visual, basePosition=[x, y, z + .0005])


def build_lab(scene, shoulder):
    x, y, z = shoulder
    p.changeVisualShape(scene.ground_body, -1, textureUniqueId=-1, rgbaColor=(.34, .35, .37, 1))
    p.changeVisualShape(scene.table_body, -1, rgbaColor=(.98, .98, .96, 1))
    p.changeVisualShape(scene.target_body, -1, rgbaColor=(.97, .90, .74, 1))
    p.removeBody(scene.destination_marker_body)
    for number, center in enumerate((scene.target_start_position, scene.target_destination_position), 2):
        marker(*center[:2], scene.table_bounds[1][2], number)

    # Short guide lines 1 and 4 near the robot, estimated from the overhead view.
    (_, rear, _), (_, _, top) = scene.table_bounds
    right = scene.table_bounds[0][0]
    for dx in (.08, .25):
        ink = p.createVisualShape(p.GEOM_BOX, halfExtents=(.001, .04, .0003), rgbaColor=INK)
        p.createMultiBody(baseVisualShapeIndex=ink, basePosition=(right + dx, rear + .06, top + .0005))

    # Keep the right-hand edge clear for the lowered arm.
    supports = [box((x + .42, y - .16, z - .415), (.70, .48, .03), WHITE)]
    for dx in (.105, .735):
        for dy in (-.36, .04):
            supports.append(box((x + dx, y + dy, .365), (.04, .04, .73), STEEL))
    for dx in (.105, .275):
        supports.append(box((x + dx, y, z - .328), (.028, .04, .144), STEEL))
    torso = p.createVisualShape(
        p.GEOM_MESH, fileName=str(SIM_DIR / "arm" / "limb1_torso.stl"),
        meshScale=[.001] * 3, rgbaColor=ORANGE,
    )
    p.createMultiBody(baseVisualShapeIndex=torso, basePosition=(x + .19, y, z - .298),
                      baseOrientation=p.getQuaternionFromEuler((0, 0, tau / 4)))
    return supports
