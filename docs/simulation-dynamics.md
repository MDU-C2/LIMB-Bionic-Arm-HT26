# AURORA robot model and dynamics

## Model

The interactive scene and V11 use `load_lab_arm` to adapt the mirrored HT25
left-arm URDF to the [lab measurements](lab-layout.md). A temporary URDF
scales the mesh and collision shapes along the links. The original left and
right URDFs remain available for CAD inspection. Direct preview uses
`resetJointState`. Physics mode uses gravity and position motors.

The left URDF has **five driven arm joints**: shoulder Z and Y, upper-arm X
rotation, elbow Y, and forearm/wrist X rotation, plus articulated fingers.
Wrist bend and deviation are fixed. The [older HT25 simulation](https://github.com/MDU-C2/LIMB-HT25/tree/main/LIMB%20Simulation)
described seven arm DOFs. The reference URDFs and
`src/aurora/simulation/model/joint_limits.py` retain the HT25 travel ranges.
For keyboard control, the temporary URDF makes the five arm joints continuous
so that motor physics and direct preview allow the same angular travel.
Finger limits, motor speeds and effort settings remain in effect.
See [Joint limits](joint-limits.md).

The old BOM's seven arm motors are not the same as seven verified joints. It
lists three NEMA17, two NEMA23, and two HV2060MG motors, while the final firmware
only maps two HV2060MG shoulder motors and two NEMA17 motors to arm joints. See
the [motor inventory](motor-settings.md) for the evidence and unresolved assignments.

`interactive/kinematics.py` keeps a planar two-link IK approximation. The old
HT25 [control-layer FK and Jacobian](https://github.com/MDU-C2/LIMB-HT25/blob/main/src/layers/control/control_layer.py)
assume a different shoulder rotation order. The loaded URDF supplies FK and
the Jacobian for `src/aurora/simulation/model/dynamics.py`.

The lab model uses 0.360 m from shoulder to elbow and 0.300 m from elbow to
wrist. Including the 0.105 m grip offset gives a nominal straight reach of
0.765 m to the grip point. V11 extends shoulder lift and elbow travel to
90 degrees in simulation. Live control and assisted reach targets keep the HT25 ranges.

The imported `r_shoulder_base.stl` and `r_shoulder.stl` skins are mounted on
the same shoulder-elevation stage, as one visual assembly. This preserves the
legacy CAD alignment throughout W/S movement instead of letting one skin turn
through the other. The bicep still starts at the CAD's 0.116 m offset, so this
visual correction does not alter shoulder-to-elbow length or end-effector FK.

Repeated link masses and inertias in the URDF appear to be placeholders.
`src/aurora/simulation/model/controller_params.py` contains simulation gains and torque caps. Neither
set has been verified against the current arm; CAD and bench measurements are
needed before using torque or payload results for hardware decisions.

## Modes and commands

The GUI's **Simulation** tab has a **Motor physics** checkbox. In that mode,
the target is held by a constraint and its mass affects the arm. The dashboard
shows current PyBullet motor effort, a ten-second graph for all five arm
motors, and estimated shoulder gravity torque. The graph is simulation output;
it is not a measurement from the physical actuators. The
estimate adds a 0.1 kg point payload while grasping. Motor requests are capped
by the URDF effort and speed fields.

In physics mode, live grip closes at the configured servo speed and requires
contact on at least two of the five fingertip links. The direct live preview
follows the bounded grip target without the motor speed limit. Holding **F** assists a
manual grip when the hand touches the cup or the thumb and an opposing
fingertip are both within 3 mm. **Space** requires simulated contact at the
thumb and at least one opposing fingertip. Both controls require the grip
point to be within 10 cm of the cup centre.

**H** and **Space** use the same side approach. When the cup moves or
table dimensions change, the simulator fits the reference hand poses to
the new cup centre within the assisted joint ranges. It rejects a fit with
more than 4 mm of position error. The arm and a held cup are checked against
the tables before applying the next keyboard pose. A secured cup keeps its
pose relative to the hand in preview. Motor physics uses a joint constraint.

The dashboard's fingertip values are virtual haptic signals: Physics mode uses
normal contact force, while Direct mode estimates a signal from collision
penetration. They are useful for control logic and visualization but are not
calibrated pressure sensor measurements.

Run either mode directly:

```powershell
micromamba run -n aurora python -m aurora.simulation.interactive --mode kinematic
micromamba run -n aurora python -m aurora.simulation.interactive --mode dynamic
```

Add `--torque-out outputs/simulation/torque.csv` for a long-format CSV that
names each movement and its firmware-mapped motor. The GUI can create a
timestamped file automatically. Add
`--telemetry-out outputs/simulation/physics.jsonl` to save time, joint
states and commands, motor torque, grip pose and velocity, Jacobians, mass
matrix, and dynamics terms. Arrays contain five arm joints followed by finger
joints. Position control has no commanded torque, so that field is null.

Inspect the complete loaded model or calculate an optional point payload:

```powershell
micromamba run -n aurora python -m aurora.simulation.model.dynamics --inspect
micromamba run -n aurora python -m aurora.simulation.model.dynamics --payload-kg 0.5
```

`--inspect` prints joint/link names, axes, origins, limits, mass, CoM, inertia,
and damping/friction. `--payload-kg` adds an ideal point mass at the grip
center; it does not model cup shape or grasp contact.

The module uses PyBullet's `calculateMassMatrix` and
`calculateInverseDynamics`. Gravity is inverse dynamics at zero velocity and
acceleration; subtracting it from zero-acceleration inverse dynamics isolates
the velocity term. A point payload adds `Jᵀ m(a − g)` with
`a = J qdd + Jdot qd`. Contact, damping, and controller effects can differ
from this rigid-body estimate.

## Validation and limits

`tests/test_simulation_dynamics.py` checks FK/Jacobian agreement, mass matrix,
inverse dynamics, gravity and payload effects, motor movement, and a grasped
0.1 kg object. Tests run headlessly; GUI windows and the physical arm have not
been validated by them.
