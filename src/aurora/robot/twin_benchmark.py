# Majd
"""Measure stationary robot tracking on the connected OAK-D without motor access."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from time import monotonic, sleep

import cv2
import numpy as np

from aurora.robot.twin_overlay import RobotOverlay
from aurora.sensors.camera.cup_detection import CupDetector
from aurora.sensors.camera.front_arm_pose import FrontArmPose, angles_and_lengths, depth_landmarks
from aurora.sensors.camera.oak_camera import TWIN_MODES


def measure(mode, seconds=12):
    from aurora.robot.arm_twin import open_camera

    print(f"Starting {mode}. Keep the robot and camera still.", flush=True)
    with ExitStack() as stack:
        frames, rgb, depth, matrix = open_camera(stack, stereo=True, mode=mode)
        detector = CupDetector(cv2, np)
        stack.callback(detector.close)
        overlay = RobotOverlay(detector, stack.enter_context(ThreadPoolExecutor(max_workers=1)))
        tracker = FrontArmPose(mode)
        ref, samples, delays, skew = [], [], [], []
        count = tracked = paired = 0
        start = monotonic() + 4
        while monotonic() < start + seconds:
            frame, dep = frames.poll(rgb, depth)
            if frame is None:
                sleep(.002)
                continue
            raw = frame.latest_frame
            stamp = frame.received_at_s
            mm = dep.depth_mm if dep is not None else None
            points, _ = overlay.update(raw, raw.copy(), mm, matrix)
            positions = depth_landmarks(points, mm, raw.shape[1::-1], matrix) if points is not None else None
            if stamp < start:
                if angles_and_lengths(positions) is not None:
                    ref.append(positions)
                continue
            if tracker.reference is None:
                if len(ref) < 5:
                    raise ValueError("Too few usable reference frames. Check that the entire arm faces the camera and depth is available.")
                tracker.calibrate(np.median(ref, axis=0), {"shoulder_y": 0., "elbow_x": 0.})
            count += 1
            tracked += int(points is not None)
            if dep is not None:
                paired += 1
                skew.append(abs(frame.device_time_ns - dep.device_time_ns) / 1e6)
            tracker.observe(positions, stamp)
            delays.append((monotonic() - stamp) * 1000)
            if tracker.stamp == stamp:
                samples.append([*tracker.pose.values(), *tracker.display_pose.values(), *positions[:, 2] * 1000])
        duration = monotonic() - start
        if len(samples) < 10:
            raise ValueError(f"{len(samples)} usable poses from {count} frames. Check camera alignment.")
        sd = np.std(samples, axis=0).round(3).tolist()
        return dict(mode=mode, frames=count, paired=paired, tracked=tracked, valid=len(samples),
                    fps=round(count/duration, 2), valid_fps=round(len(samples)/duration, 2),
                    valid_percent=round(100*len(samples)/count, 1),
                    raw_deg_sd=sd[:2], display_deg_sd=sd[2:4], depth_mm_sd=sd[4:],
                    link_mm=(tracker.lengths * 1000).round(1).tolist(),
                    median_pair_skew_ms=round(float(np.median(skew)), 2),
                    processing_ms_p95=round(float(np.percentile(delays, 95)), 2))


def main():
    print("Joint SD order is shoulder lift, elbow. Depth SD order is shoulder, elbow, wrist.", flush=True)
    failed = False
    for i, mode in enumerate(TWIN_MODES):
        if i:
            sleep(2)
        try:
            result = measure(mode)
            print(f"{mode} | {result['valid']}/{result['frames']} valid poses | "
                  f"{result['valid_fps']} valid fps | {result['paired']} depth pairs | "
                  f"{result['tracked']} arm traces", flush=True)
            print(f"Angle SD before smoothing {result['raw_deg_sd']} deg | "
                  f"display {result['display_deg_sd']} deg | depth SD {result['depth_mm_sd']} mm", flush=True)
            print(f"Landmark spans {result['link_mm']} mm | median pair skew {result['median_pair_skew_ms']} ms | "
                  f"processing p95 {result['processing_ms_p95']} ms", flush=True)
        except (RuntimeError, ValueError, OSError) as exc:
            print(f"{mode} benchmark failed. {exc}", flush=True)
            failed = True
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
