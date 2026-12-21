# Majd
"""Compare a local, manually trimmed demonstration to a recorded PyBullet run."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from aurora.robot.v11_check import OUT, PREVIEW, read_trace


def time_map(phases, start, end, carry=None, fps=15):
    """Match two clip boundaries and optional start/end of lateral travel."""
    if not (0 <= start < end and 0.2 <= end - start <= 120):
        raise ValueError("Choose a clip between 0.2 and 120 seconds.")
    left = [start, end]
    right = [np.flatnonzero(phases == "reach")[0], np.flatnonzero(phases == "release")[-1]]
    if carry is not None:
        if not start < carry[0] < carry[1] < end:
            raise ValueError("Carry times must be inside the clip, in increasing order.")
        left[1:1] = carry
        move = np.flatnonzero(phases == "move")
        right[1:1] = [move[0], move[-1]]
    t = np.linspace(start, end, round(fps * (end - start)), endpoint=False)
    return t, np.rint(np.interp(t, left, right)).astype(int)


class Frame:
    def write(self, pixels):
        self.pixels = pixels


def compose(recording, simulation, source_s, sim_s, height, tilt, progress):
    canvas = np.full((624, 1616, 3), (36, 27, 21), np.uint8)

    def label(text, x, y, color=(245, 241, 238), scale=.63):
        cv2.putText(canvas, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)

    h, w = recording.shape[:2]
    factor = min(800 / w, 500 / h)
    w, h = round(w * factor), round(h * factor)
    x, y = (800 - w) // 2, 48 + (500 - h) // 2
    canvas[y:y+h, x:x+w] = cv2.resize(recording, (w, h), interpolation=cv2.INTER_AREA)
    canvas[48:548, 816:] = simulation
    label("01   /   RECORDED DEMONSTRATION", 22, 32, (197, 216, 248))
    label(f"Video   {source_s:.2f} s", 610, 32)
    label("02   /   V11    SIMULATED ARM", 838, 32, (160, 235, 182))
    label(f"Simulation   {sim_s:.2f} s", 1350, 32)
    label("Manual time alignment   /   Separate clocks   /   Visual comparison only", 22, 591)
    label(f"Cup lift    {height:5.1f} cm       |       Tilt    {tilt:4.1f} deg", 838, 591)
    cv2.rectangle(canvas, (0, 617), (round(progress * 1615), 623), (147, 222, 164), -1)
    return canvas


def compare(video, start, end, carry=None, out=OUT, preview=PREVIEW, progress=print, cancel=None):
    from aurora.simulation.dmp import v11 as sim
    from aurora.simulation.model.joint_limits import finger_joint_angles_rad

    trace = read_trace(preview)
    phases = trace["phases"][::4]
    times, indices = time_map(phases, start, end, carry)
    out.mkdir(parents=True, exist_ok=True)
    dest = out / "comparison.mp4"
    temp = out / "comparison.pending.mp4"
    if video.resolve() in (dest.resolve(), temp.resolve()):
        raise ValueError("Select an original camera recording.")
    cap = cv2.VideoCapture(str(video))
    writer = None
    try:
        rate = cap.get(cv2.CAP_PROP_FPS)
        if not cap.isOpened() or not rate > 0 or end > cap.get(cv2.CAP_PROP_FRAME_COUNT) / rate + .001:
            raise ValueError("Check the recording and clip end time.")
        writer = cv2.VideoWriter(str(temp), cv2.VideoWriter_fourcc(*"mp4v"), 15, (1616, 624))
        if not writer.isOpened():
            raise OSError("MP4 encoder unavailable.")
        sim.initialize(table=trace["table"], markers=trace["markers"] if trace["markers"].size else None)
        frame = Frame()
        finger_ids = [sim.j[n] for n in finger_joint_angles_rad(0)]
        frame_index = int(times[0] * rate)
        cap.set(cv2.CAP_PROP_POS_FRAMES, frame_index)
        rgb = None
        for n, (stamp, i) in enumerate(zip(times, indices, strict=True)):
            if cancel is not None and cancel.is_set():
                raise InterruptedError("Video export cancelled.")
            while frame_index <= int(stamp * rate):
                ok, rgb = cap.read()
                if not ok:
                    raise ValueError(f"Unable to decode video at {stamp:.2f}s.")
                frame_index += 1
            q = trace["trajectory"][i]
            sim.pose(q[1:6])
            for joint, angle in zip(finger_ids, trace["fingers"][i], strict=True):
                sim.p.resetJointState(sim.r, joint, angle)
            cup = trace["cup"][i]
            sim.p.resetBasePositionAndOrientation(sim.c, cup[:3], cup[3:])
            sim.render(frame, phases[i])
            tilt = np.degrees(np.arccos(np.clip(sim.p.getMatrixFromQuaternion(cup[3:])[8], -1, 1)))
            image = compose(rgb, frame.pixels, stamp, q[0], (cup[2] - sim.A[2]) * 100,
                            tilt, (n + 1) / len(times))
            writer.write(image)
            if n % 15 == 0:
                progress(f"Rendering comparison {n+1}/{len(times)}")
    finally:
        if writer is not None:
            writer.release()
        cap.release()
        if sim.p.isConnected():
            sim.p.disconnect()
    temp.replace(dest)
    (out / "comparison.json").write_text(json.dumps(dict(
        video=str(video.resolve()), start=start, end=end, carry=carry,
        frames=len(times), alignment="manual", fps=15,
    ), indent=2), encoding="utf-8")
    return dest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("--start", type=float, default=0.)
    parser.add_argument("--end", type=float, required=True)
    parser.add_argument("--carry", nargs=2, type=float)
    print(compare(**vars(parser.parse_args())))
