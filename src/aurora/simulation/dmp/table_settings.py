# Majd
"""V11 layout in centimetres, shared by the GUI, camera preview and simulation."""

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
CUP_DIAMETER_CM = 7


def add_table_arguments(parser):
    for name, dim in DIMENSIONS.items():
        parser.add_argument("--" + name, type=float, default=dim.default, help=dim.label)


def validate_table(table):
    for value, dim in zip(table, DIMENSIONS.values(), strict=True):
        if not dim.minimum <= value <= dim.maximum:
            raise ValueError(f"{dim.label} must be between {dim.minimum} and {dim.maximum}.")
