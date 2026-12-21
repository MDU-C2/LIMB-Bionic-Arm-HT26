# Mechanical CAD inventory

The folders below await verified files for the assembled arm. The [simulation models](../../src/aurora/simulation/model/arm/)
contain URDF descriptions and meshes for visualization and simulation. The
`PCB_Designs/` directory in the source checkout includes electronic component
and enclosure geometry. Neither collection establishes the final arm revision.

For older gearbox designs, inspect the history in a checkout with the full project history.

```sh
git ls-tree -r --name-only 2b7bb975 -- CAD_Designs
```

That snapshot includes 20-1 Micro Cyclodial and 8-1 Micro Lotus parts with
multiple variants. Confirm which parts were fitted before reusing them.

## When drawings arrive

For each assembly, record the owner, revision, date, units, coordinate frame,
source CAD application and matching installed hardware. Keep editable sources
and neutral exports together. Note differences from the simulated joint axes,
link lengths and mechanical stops. Mark unverified alternatives separately.

## Awaiting verification

- [Shoulder](shoulder/README.md)
- [Elbow](elbow/README.md)
- [Wrist](wrist/README.md)
- [Hand](hand/README.md)
- [Mounts](mounts/README.md)
