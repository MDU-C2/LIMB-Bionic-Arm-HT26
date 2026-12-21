# Christian, Majd
"""V11 simulation only. DMP progress plus programmed task IK and finger control."""

import argparse
import hashlib
import json
import math
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pybullet as p
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares

from aurora.paths import RESOURCE_DIRECTORY
from aurora.simulation.dmp.lab_scene import CAMERA, build_lab
from aurora.simulation.dmp.table_settings import (
    CUP_DIAMETER_CM,
    DEFAULT_TABLE,
    add_table_arguments,
    validate_table,
)
from aurora.simulation.interactive.arm_control import build_joint_index_map
from aurora.simulation.interactive.scene import SceneMixin
from aurora.simulation.interactive.settings import (
    TABLE_CENTER_XY,
    TABLE_TOP_HEIGHT_M,
    TARGET_HEIGHT_M,
)
from aurora.simulation.model.joint_limits import finger_joint_angles_rad
from aurora.simulation.model.robot_model import (
    JOINT_MAPPING,
    LEFT_HAND_LINK,
    SIM_DIR,
    joint_index,
    link_name_index,
)

ROOT = RESOURCE_DIRECTORY / "artifacts/dmp_natural_motion_v11"
ARM_BASE_YAW_DEG = -28.0
GRIP_CURL_RAD = 1.20
# Model shoulder 90 degrees corresponds to anatomical zero (upper arm down).
DOWN = np.array([0.0, 90.0, 35.0, 0.0, 90.0])
HOME = np.array([90.0, 90.0, 35.0, 0.0, 90.0])
ARM_BASE_POSITION_M = (-0.36, 0.04, 1.16)


def load_sim(client, position, orientation):
    import xml.etree.ElementTree as ET
    from tempfile import TemporaryDirectory

    source = SIM_DIR / "arm" / "left_arm.urdf"
    root = ET.parse(source)
    for name in ("jLeftShoulder_roty", "jLeftElbow_roty"):
        root.find(f"./joint[@name='{name}']/limit").set("upper", str(math.pi / 2))
    # Lab dimensions apply to both V11 clients, leaving the hardware model intact.
    for joint, link, length, original in (
        ("jLeftElbow_roty", "left_upper_arm", .340 - .116, .189),
        ("jLeftWrist_rotation", "left_forearm", math.sqrt(.300**2 - .0085**2 - .005**2), .310),
    ):
        origin = root.find(f"./joint[@name='{joint}']/origin")
        xyz = origin.get("xyz").split()
        xyz[0] = str(-length)
        origin.set("xyz", " ".join(xyz))
        for mesh in root.findall(f"./link[@name='{link}']//mesh"):
            scale = mesh.get("scale").split()
            scale[2] = str(float(scale[2]) * length / original)
            mesh.set("scale", " ".join(scale))
    for mesh in root.iter("mesh"):
        mesh.set("filename", str(source.parent.parent / mesh.get("filename")))
    with TemporaryDirectory() as folder:
        temp = Path(folder) / "v11.urdf"
        root.write(temp, encoding="utf-8")
        return client.loadURDF(str(temp), position, orientation, useFixedBase=True)


class Workbench(SceneMixin):
    def initialize_table(self):
        super().initialize_table()
        offset = np.array([ARM_BASE_POSITION_M[0] - .17 + self.args.table_width_cm / 200,
                           self.args.front_y + self.args.table_depth_cm / 200 - TABLE_CENTER_XY[1],
                           self.args.height - TABLE_TOP_HEIGHT_M])
        p.resetBasePositionAndOrientation(self.table_body, offset, [0, 0, 0, 1])
        self.table_bounds = tuple(tuple(np.array(pt) + offset) for pt in self.table_bounds)


def initialize(live=False, table=DEFAULT_TABLE, markers=None, *, radius_m=CUP_DIAMETER_CM / 200):
    global s, r, c, j, ids, sign, h, A, B
    s = Workbench()
    validate_table(table)
    width, depth, height, gap = table
    s.args = SimpleNamespace(mode="v11", headless=not live, table_width_cm=width, table_depth_cm=depth,
                             height=height / 100, front_y=ARM_BASE_POSITION_M[1] + gap / 100)
    s.args.table_height_m = s.args.height
    s.args.target_radius_m = radius_m
    s.table, s.markers = table, markers
    s.initialize_scene()
    p.resetBasePositionAndOrientation(s.ground_body, (0, 0, 0), (0, 0, 0, 1))
    if live:
        p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0)
    r = load_sim(
        p, ARM_BASE_POSITION_M, p.getQuaternionFromEuler([0, 0, math.radians(ARM_BASE_YAW_DEG)])
    )
    c = s.target_body
    j = build_joint_index_map(r, p)
    ids = [joint_index(r, n) for _, n, _ in JOINT_MAPPING] + [j["wrist_rotation"]]
    sign = np.array([1, 1, -1, 1, 1])
    h = link_name_index(r, p)[LEFT_HAND_LINK]
    lo, hi = np.array(s.table_bounds)[:, :2]
    # Normalized image coordinates after rectifying the four table corners.
    if markers is None:
        # Positions 2 and 3, 15 cm either side of centre, estimated 29 cm from rear.
        xy = (lo + hi) / 2 + np.array([[-.15, -.01], [.15, -.01]])
    else:
        xy = hi - np.asarray(markers, dtype=float).reshape(2, 2) * (hi - lo)
    if not np.isfinite(xy).all() or np.any(xy < lo + .05) or np.any(xy > hi - .05):
        raise ValueError("Both cup marks must be at least 5 cm inside the tabletop.")
    if np.linalg.norm(xy[0] - xy[1]) < .10:
        raise ValueError("Place the two marks at least 10 cm apart.")
    A, B = np.column_stack([xy, np.full(2, s.args.height + TARGET_HEIGHT_M / 2)])
    s.target_start_position, s.target_destination_position = A, B
    p.resetBasePositionAndOrientation(c, A + [0, 0, .002], s.target_start_orientation)
    p.changeVisualShape(r, j["shoulder_x"], rgbaColor=(1, .32, .055, 1))
    s.supports = build_lab(s, ARM_BASE_POSITION_M)


def pose(q):
    for i, x in zip(ids, np.radians(q) * sign, strict=True):
        p.resetJointState(r, i, x)
    st = p.getLinkState(r, h)
    return np.array(st[4]), np.array(p.getMatrixFromQuaternion(st[5])).reshape(3, 3)


def fingers(a):
    for n, x in finger_joint_angles_rad(a).items():
        p.resetJointState(r, j[n], x)


def ik(t, q, off, planner, grip_up=None):
    def err(x):
        client, robot = planner
        for index, value in zip(ids, np.radians(x) * sign, strict=True):
            p.resetJointState(robot, index, value, physicsClientId=client)
        st = p.getLinkState(robot, h, physicsClientId=client)
        a, b = np.array(st[4]), np.array(p.getMatrixFromQuaternion(st[5])).reshape(3, 3)
        # Preserve the vertical in hand coordinates through lift, carry and descent.
        # This leaves yaw free and does not attach or pose the cup.
        rotation = ([0.04 * (b[2, 1] - 1), 0.02 * b[2, 0]] if grip_up is None
                    else 0.20 * (b[2] - grip_up))
        return np.r_[a + b @ off - t, rotation, 0.00004 * (x - q)]

    res = least_squares(
        err,
        q,
        bounds=([0.1, 0.1, 5.1, -59.9, 0.1], [74.9, 74.9, 39.9, 59.9, 139.9]),
        diff_step=0.001,
    )
    return res.x


def profiles():
    with np.load(ROOT / "model.npz") as data:
        return {
            name: CubicSpline(np.linspace(0, 1, 201), data[name], bc_type="clamped")
            for name in ("reach", "hold", "lift", "move", "down", "release", "back")
        }


def direct_plan():
    with np.load(ROOT / "model.npz") as data:
        q = np.column_stack([data["q"], np.full(201, 90.0)])
        curl = np.clip(np.radians(data["direct"][:, 3]), 0, 1.5)
        bounds = data["bounds"]
        tau = float(data["tau"])
    return q, curl, bounds, tau


def simulate(
    off=(-0.116, -0.006, -0.060), force=0.17, friction=1.5, close=GRIP_CURL_RAD, writer=None, direct=False,
    *, bias_deg=None, table_error_m=0.0, capture=True, cancel=None,
):
    p.setPhysicsEngineParameter(fixedTimeStep=1 / 240, numSubSteps=1, numSolverIterations=100)
    p.changeDynamics(c, -1, lateralFriction=friction)
    for i in range(6, 25):
        p.changeDynamics(r, i, lateralFriction=friction, jointDamping=0.0005)
    if direct:
        joint, grip, bounds, tau = direct_plan()
        home = joint[0]
        plan = []
        for name, a, b in zip(
            ("reach", "lift", "move", "down", "back"), bounds[:-1], bounds[1:], strict=True
        ):
            for idx in range(a, b):
                plan.append((name, joint[idx + 1], grip[idx + 1], tau / 200))
        curl = grip[0]
    else:
        from pybullet_utils.bullet_client import BulletClient

        client = BulletClient(connection_mode=p.DIRECT)
        try:
            planner = (
                client._client,
                load_sim(
                    client,
                    ARM_BASE_POSITION_M,
                    p.getQuaternionFromEuler([0, 0, math.radians(ARM_BASE_YAW_DEG)]),
                ),
            )
            q = ik(A, [20, 25, 30, -10, 110.0], off, planner)
            grip_up = pose(q)[1][2].copy()
            home = HOME.copy()
            plan = []
            paths = profiles()
            last = home
            curl = 0
            # Compensate for measured slip in the simulated 7 cm grip.
            # B remains the physical mark used to score the released cup.
            drop = B + [.016, .012, 0]
            for name, target, g, duration in [
                ("reach", q, 0, 3.5),
                ("hold", q, close, 1.3),
                ("lift", A + [0, 0, 0.065], close, 3.2),
                ("move", drop + [0, 0, 0.065], close, 5.6),
                ("down", drop, close, 3.2),
                ("release", None, 0, 1.3),
                ("back", home, 0, 6.8),
            ]:
                goal = (
                    last
                    if target is None
                    else ik(target, last, off, planner, grip_up)
                    if len(target) == 3
                    else target
                )
                # Stretch each phase to respect directional speeds and acceleration.
                grid = np.linspace(0, 1, 2001)
                shape = paths[name](grid)
                vel = np.gradient(shape, grid)[:, None] * (goal - last)
                acc = np.gradient(vel, grid, axis=0)
                speed = np.where(vel >= 0, [40, 10, 20, 40, 100], [40, 20, 10, 40, 100])
                duration = max(
                    duration,
                    1.02 * np.max(abs(vel) / speed),
                    1.02 * np.sqrt(np.max(abs(acc[:, :4]) / [20, 15, 15, 20])),
                )
                plan.append((name, goal, g, duration))
                last = goal
        finally:
            client.disconnect()
    # Move around the table edge before starting the learned profiles.
    if not direct:
        bend = np.array([90.0, 90.0, 35.0, 47.0, 90.0])
        mid = np.array([25.0, 90.0, 35.0, 47.0, 90.0])
        prep = [
            ("rest", DOWN, 0.0, 0.75),
            ("swing", mid, 0.0, 3.0),
            ("bend", bend, 0.0, 4.5),
            ("align", HOME, 0.0, 2.9),
            ("ready", HOME, 0.0, 0.7),
        ]
        plan = (
            prep
            + plan
            + [("clear", bend, 0.0, 2.9), ("fold", mid, 0.0, 4.5), ("lower", DOWN, 0.0, 3.0)]
        )
        home = DOWN
    pose(home)
    fingers(curl)
    last = home
    trace = []
    s.preview = []
    s.samples, s.phases, s.cup_poses, s.finger_poses = [], [], [], []
    s.table_error_m = table_error_m
    s.edge_contacts = 0
    s.table_contacts = 0
    s.carry_drift_mm = 0.
    grip_start = None
    s.bench_contacts = 0
    live = not s.args.headless
    if live:
        p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1)
        time.sleep(0.8)
    deadline = time.monotonic()
    start = np.array(p.getLinkState(r, h, computeForwardKinematics=True)[4])
    for name, goal, g, duration in plan + [("settle", plan[-1][1], plan[-1][2], 1.0)]:
        if live:
            print(f"V11  {name.upper()}  {duration:.1f} s", flush=True)
        for u in np.linspace(0, 1, round(duration * 240)):
            if cancel is not None and len(trace) % 60 == 0 and cancel.is_set():
                raise InterruptedError("Simulation cancelled.")
            w = (
                float(u)
                if direct
                # Bound the learned progress, including small cubic overshoots.
                else min(1.0, max(0.0, float(paths[name](u))))
                if name in paths
                else u**3 * (10 - 15 * u + 6 * u * u)
            )
            v = last + w * (goal - last)
            if bias_deg is not None:
                v = v + bias_deg
            closure = curl + w * (g - curl)
            f = finger_joint_angles_rad(closure)
            p.setJointMotorControlArray(
                r,
                ids + [j[n] for n in f],
                p.POSITION_CONTROL,
                targetPositions=list(np.radians(v) * sign) + list(f.values()),
                forces=[10, 20, 20, 15, 4] + [force] * len(f),
            )
            if live and len(trace) % 4 == 0:
                while True:
                    if not p.isConnected():
                        raise KeyboardInterrupt
                    keys = p.getKeyboardEvents()
                    if keys.get(ord("q"), 0) & p.KEY_WAS_TRIGGERED:
                        raise KeyboardInterrupt
                    if keys.get(ord("r"), 0) & p.KEY_WAS_TRIGGERED:
                        return []
                    if keys.get(32, 0) & p.KEY_WAS_TRIGGERED:
                        s.paused = not s.paused
                    if not s.paused:
                        break
                    time.sleep(0.02)
                deadline = max(deadline + 1 / 60, time.monotonic())
                time.sleep(max(0, deadline - time.monotonic()))
            p.stepSimulation()
            touches_table = bool(p.getContactPoints(r, s.table_body))
            s.table_contacts += int(touches_table)
            if name in {"swing", "fold", "bend", "align", "clear", "lower", "ready", "rest"}:
                s.edge_contacts += int(touches_table)
            s.bench_contacts += int(any(contact[2] in s.supports for contact in p.getContactPoints(r)))
            a, b = p.getBasePositionAndOrientation(c)
            tilt = np.degrees(np.arccos(np.clip(p.getMatrixFromQuaternion(b)[8], -1, 1)))
            contacts = {x[3] for x in p.getContactPoints(r, c) if x[9] > 0.01}
            held = bool(
                contacts & {8, 9, 10}
                and contacts & {11, 12, 13, 14, 15, 16, 18, 19, 20, 22, 23, 24}
            )
            hand = p.getLinkState(r, h, computeForwardKinematics=True)
            wrist = np.array(hand[4])
            if name == "move":
                orientation = np.array(p.getMatrixFromQuaternion(hand[5])).reshape(3, 3)
                relative = orientation.T @ (a - wrist)
                if grip_start is None:
                    grip_start = relative
                drift = float(np.linalg.norm(relative - grip_start) * 1000)
                s.carry_drift_mm = max(s.carry_drift_mm, drift)
            actual = np.degrees([x[0] for x in p.getJointStates(r, ids)]) * sign
            if capture:
                s.samples.append([*v, closure])
                s.phases.append(name)
            if capture and len(trace) % 4 == 0:
                s.cup_poses.append([*a, *b])
                s.finger_poses.append([state[0] for state in p.getJointStates(r, [j[n] for n in f])])
                s.preview.append([len(trace) / 240, *actual, np.clip(closure, 0, 1.5)])
            trace.append(
                [
                    name,
                    *a,
                    tilt,
                    held,
                    bool(contacts),
                    bool(p.getContactPoints(c, s.table_body)),
                    np.linalg.norm(wrist - start),
                    *actual,
                ]
            )
            if writer is not None and len(trace) % 16 == 1:
                render(writer, name)
        last = goal
        curl = g

    return trace


def summarize(trace):
    phases = np.array([x[0] for x in trace])
    rows = np.array([x[1:] for x in trace], dtype=float)
    move = rows[phases == "move"]
    settled = rows[phases == "settle"]
    result = dict(
        bench_contacts=s.bench_contacts,
        arm_table_contact_steps=s.table_contacts,
        carry_drift_mm=s.carry_drift_mm,
        preparation_table_contacts=s.edge_contacts,
        duration_s=len(rows) / 240,
        min_carry_height_cm=float(100 * (move[:, 2].min() - A[2] - s.table_error_m)),
        opposing_contact_fraction=float(move[:, 4].mean()),
        table_contact_during_carry=bool(move[:, 6].any()),
        final_error_cm=float(100 * np.linalg.norm(settled[-1, :2] - B[:2])),
        final_tilt_deg=float(rows[-1, 3]),
        peak_tilt_deg=float(rows[:, 3].max()),
        released=bool(move[:, 4].any() and not settled[:, 5].any() and settled[-1, 6]),
        home_error_mm=float(rows[-1, 7] * 1000),
        joint_min=rows[:, 8:].min(0).tolist(),
        joint_max=rows[:, 8:].max(0).tolist(),
    )
    result["passed"] = bool(
        result["bench_contacts"] == 0
        and result["preparation_table_contacts"] == 0
        and result["arm_table_contact_steps"] == 0
        and result["min_carry_height_cm"] > 4
        and result["opposing_contact_fraction"] > 0.98
        and not result["table_contact_during_carry"]
        and result["final_error_cm"] < 2
        and result["final_tilt_deg"] < 5
        and result["released"]
        and result["home_error_mm"] < 2
        and np.all(rows[:, 8:] >= [-0.01, 0, 4.99, -60, 0])
        and np.all(rows[:, 8:] <= [90.01, 90.01, 40.01, 60, 140])
    )
    return result


def render(writer, name):
    import cv2

    view = p.computeViewMatrixFromYawPitchRoll(CAMERA[3], *CAMERA[:3], 0, 2)
    proj = p.computeProjectionMatrixFOV(40, 1.6, 0.02, 6)
    rgba = p.getCameraImage(800, 500, view, proj, renderer=p.ER_TINY_RENDERER)[2]
    frame = cv2.cvtColor(np.asarray(rgba), cv2.COLOR_RGBA2BGR)
    cv2.rectangle(frame, (0, 0), (800, 39), (44, 31, 20), -1)
    cv2.putText(
        frame,
        "V11    /    DMP + IK     |     SIMULATION",
        (18, 26),
        0,
        0.57,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    label = dict(
        rest="REST",
        swing="START",
        fold="FOLD",
        bend="BEND",
        align="ALIGN",
        ready="READY",
        clear="CLEAR",
        lower="RELAX",
        reach="01   REACH",
        hold="02   GRASP",
        lift="03   LIFT",
        move="04   TRANSPORT",
        down="05   LOWER",
        release="06   RELEASE",
        back="07   RETURN",
        settle="08   REST",
    )[name]
    cv2.putText(frame, label, (580, 27), 0, 0.65, (150, 240, 190), 2, cv2.LINE_AA)
    if name in ("hold", "lift", "move", "down", "release"):
        focus = p.getBasePositionAndOrientation(c)[0]
        close_view = p.computeViewMatrixFromYawPitchRoll(focus, 0.33, 155, -24, 0, 2)
        close_proj = p.computeProjectionMatrixFOV(40, 1.35, 0.01, 4)
        crop = p.getCameraImage(216, 160, close_view, close_proj, renderer=p.ER_TINY_RENDERER)[2]
        frame[333:497, 3:223] = (255, 255, 255)
        frame[335:495, 5:221] = cv2.cvtColor(np.asarray(crop), cv2.COLOR_RGBA2BGR)
    writer.write(frame)


def save_result(out, result, direct):
    if result["passed"] and not direct:
        # Keep the older 60 Hz replay key. Audit every control step at 240 Hz.
        temp = out / "preview.pending.npz"
        np.savez_compressed(
            temp, trajectory=s.preview, commands=s.samples, phases=s.phases,
            cup=s.cup_poses, fingers=s.finger_poses, table=s.table,
            markers=[] if s.markers is None else s.markers, hz=240, grip_rad=GRIP_CURL_RAD,
        )
        result = {**result, "preview_sha256": hashlib.sha256(temp.read_bytes()).hexdigest()}
        temp.replace(out / "preview.npz")
    summary = out / "result.pending.json"
    summary.write_text(json.dumps(result, indent=2), encoding="utf-8")
    summary.replace(out / "result.json")
    if result["passed"] and not direct:
        print("V11 transfer passed. Replay available in Camera arm twin.", flush=True)


def main():
    from aurora.recording.common import enable_ctrl_break_as_interrupt

    enable_ctrl_break_as_interrupt(stdin_stop=True)
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--video", action="store_true")
    mode.add_argument("--live", action="store_true")
    parser.add_argument("--once", action="store_true", help="Close after one live cycle")
    parser.add_argument("--direct", action="store_true")
    parser.add_argument("--markers", type=float, nargs=4)
    add_table_arguments(parser)
    args = parser.parse_args()
    from aurora.paths import REPOSITORY_ROOT

    out = REPOSITORY_ROOT / "outputs/v11" / ("direct" if args.direct else "cup")
    out.mkdir(parents=True, exist_ok=True)
    writer = None
    try:
        initialize(args.live, (args.width, args.depth, args.height, args.gap), args.markers)
        if args.live:
            p.resetDebugVisualizerCamera(*CAMERA)
            state = p.saveState()
            while p.isConnected():
                s.paused = False
                trace = simulate(direct=args.direct)
                if trace:
                    result = summarize(trace)
                    print(json.dumps(result), flush=True)
                    save_result(out, result, args.direct)
                    if args.once or not result["passed"]:
                        return 0 if result["passed"] else 1
                    time.sleep(1)
                if p.isConnected():
                    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0)
                    p.restoreState(state)
            return 0
        if args.video:
            import cv2

            writer = cv2.VideoWriter(
                str(out / "V11-cup.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 15, (800, 500)
            )
            if not writer.isOpened():
                raise OSError("Video encoder unavailable")
        trace = simulate(writer=writer, direct=args.direct)
        result = summarize(trace)
        import csv

        with (out / "trace.csv").open("w", newline="") as stream:
            log = csv.writer(stream)
            log.writerow(
                [
                    "phase",
                    "x_m",
                    "y_m",
                    "z_m",
                    "tilt_deg",
                    "thumb_and_finger",
                    "contact",
                    "on_table",
                    "home_error_m",
                    "elbow",
                    "flexion",
                    "abduction",
                    "rotation",
                    "wrist",
                ]
            )
            log.writerows(trace)
        save_result(out, result, args.direct)
        print(result)
        return 0 if result["passed"] else 1
    except KeyboardInterrupt:
        return 0
    except p.error:
        if p.isConnected():
            raise
        return 0
    finally:
        if writer is not None:
            writer.release()
        if p.isConnected():
            p.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
