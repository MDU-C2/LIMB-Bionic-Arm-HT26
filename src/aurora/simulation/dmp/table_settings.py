# Majd
"""Lab layout in centimetres, shared by the GUI, camera preview and simulation."""

from math import dist, isfinite
from typing import NamedTuple


class Dimension(NamedTuple):
    label: str
    default: int
    minimum: int
    maximum: int


# The order also defines the table vector stored in preview.npz.
DIMENSIONS = {
    "width": Dimension("Sim table width (cm)", 60, 45, 100),
    "depth": Dimension("Sim table depth (cm)", 60, 35, 100),
    "height": Dimension("Table height from floor (cm)", 72, 25, 95),
    # Gap is measured from the shoulder, not between the two tabletops.
    "gap": Dimension("Shoulder to rear table edge (cm)", 28, 14, 60),
}
DEFAULT_TABLE = tuple(dim.default for dim in DIMENSIONS.values())
# Shared December measurements. All distances below are in cm.
BENCH_HEIGHT_CM = 76
SHOULDER_RISE_CM = 40
SHOULDER_INSET_CM = 17  # From the right edge, facing the robot
BENCH_OVERHANG_CM = 8  # 28 cm shoulder setback minus 20 cm clear gap
TORSO_WIDTH_CM = 31
UPPER_ARM_CM = 36  # Updated joint-centre measurement, supersedes the 34 cm sketch
FOREARM_CM = 30
CUP_HEIGHT_CM = 10
CUP_DIAMETER_CM = 7  # approximate
MARK_SPACING_CM = 30
MARK_DIAMETER_CM = 8
MARK_REAR_CM = 29  # estimated from photos at nominal depth
BENCH_WIDTH_CM, BENCH_DEPTH_CM = 70, 48  # estimated
BENCH_SIDE_CM = 7  # estimated lateral clearance
TORSO_OVERHANG_CM = 3.5  # estimated lateral extension beyond the bench
ARM_BASE_YAW_DEG = -28.0  # estimated mounting angle
ARM_BASE_POSITION_M = (-.36, .04, (BENCH_HEIGHT_CM + SHOULDER_RISE_CM) / 100)
CAMERA = (1.95, 211, -26, (-.17, .30, .65))
GUIDE_INSETS_CM = (8, 25)
GUIDE_REAR_CM = 6
GUIDE_LENGTH_CM = 8


# Include these dimensions with saved paths. A table vector alone cannot
# distinguish older plans that used a different arm or mounting point.
LAB_GEOMETRY = (
    UPPER_ARM_CM, FOREARM_CM, CUP_HEIGHT_CM, CUP_DIAMETER_CM, BENCH_HEIGHT_CM,
    SHOULDER_RISE_CM, SHOULDER_INSET_CM, BENCH_OVERHANG_CM, MARK_SPACING_CM,
    MARK_REAR_CM, BENCH_WIDTH_CM, BENCH_DEPTH_CM, BENCH_SIDE_CM, ARM_BASE_YAW_DEG,
    TORSO_WIDTH_CM, MARK_DIAMETER_CM, *ARM_BASE_POSITION_M,
)


def tabletop(table=DEFAULT_TABLE, markers=None, *, radius_m=CUP_DIAMETER_CM / 200):
    """Return bounds and cup centres in metres. Camera UV starts at upper left."""
    validate_table(table)
    width, depth, height, setback = table
    x, y, _ = ARM_BASE_POSITION_M
    right = x - SHOULDER_INSET_CM / 100
    rear = y + setback / 100
    left, front = right + width / 100, rear + depth / 100
    top = height / 100
    if markers is None:
        row = rear + (MARK_REAR_CM + (depth - DEFAULT_TABLE[1]) / 2) / 100
        xy = [(right + (width + sign * MARK_SPACING_CM) / 200, row) for sign in (-1, 1)]
    else:
        u, v, a, b = markers
        xy = [(left - i * width / 100, front - j * depth / 100) for i, j in ((u, v), (a, b))]
    margin = max(.05, radius_m)
    if not isfinite(radius_m) or radius_m <= 0:
        raise ValueError("Invalid cup radius.")
    for i, j in xy:
        if not (right + margin <= i <= left - margin and rear + margin <= j <= front - margin):
            raise ValueError("Both cup marks must be at least 5 cm inside the tabletop.")
    if dist(*xy) < max(.10, 2 * radius_m):
        raise ValueError("Place the two marks at least 10 cm apart.")
    return (right, rear, top), (left, front, top), [
        (i, j, top + CUP_HEIGHT_CM / 200) for i, j in xy
    ]


def add_table_arguments(parser):
    for name, dim in DIMENSIONS.items():
        parser.add_argument("--" + name, type=float, default=dim.default, help=dim.label)


def validate_table(table):
    for value, dim in zip(table, DIMENSIONS.values(), strict=True):
        if not dim.minimum <= value <= dim.maximum:
            raise ValueError(f"{dim.label} must be between {dim.minimum} and {dim.maximum}.")
