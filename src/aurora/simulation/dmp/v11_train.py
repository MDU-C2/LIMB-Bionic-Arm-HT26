# Christian, Majd
"""Offline demonstration-only fitting. No cup coordinates enter the training."""

import json
import zipfile
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d

from .v11_data import (
    _SceneKinematics,
    fit_reference,
    inverse,
    landmarks,
    read_data,
    relative,
    rollout_reference,
    warp,
)

ROOT = Path("artifacts/dmp_natural_motion_v11")
GRID = np.linspace(0, 1, 201)


def load(folder):
    data = read_data(folder)
    mask = data["group"] == "train"
    raw = relative(data["xyz"][mask])
    finger = []
    with zipfile.ZipFile(folder / "raw data.zip") as archive:
        names = {n.split("/")[-3]: n for n in archive.namelist() if n.endswith("/camera/pose.json")}
        for session in data["id"][mask]:
            frames = json.loads(archive.read(names[session]))["data"]
            rows = []
            for f in frames:
                vals = [
                    v
                    for k, v in (f.get("finger_angles_deg") or {}).items()
                    if k.endswith("_mcp") and "thumb" not in k and v is not None and np.isfinite(v)
                ]
                if len(vals) >= 3:
                    rows.append((f["time_s"], np.median(vals)))
            if len(rows) < 10:
                finger.append(np.full(201, np.nan))
                continue
            t, a = zip(*rows, strict=True)
            finger.append(np.interp(np.linspace(t[0], t[-1], 201), t, a))
    return raw, gaussian_filter1d(np.array(finger), 4, axis=1), float(np.median(data["tau"][mask]))


if __name__ == "__main__":
    x, f, t = load(Path.home() / "Desktop")
    Path("outputs/v11").mkdir(exist_ok=True, parents=True)
    np.savez("outputs/v11/train.npz", xyz=x, f=f, t=t)


def train(x, f, t):
    b = np.array([landmarks(r) for r in x])
    dst = np.median(b, axis=0).astype(int)
    ref = np.nanmedian(
        [warp(np.column_stack([r, g]), k, dst) for r, g, k in zip(x, f, b, strict=True)], axis=0
    )
    model = fit_reference(ref, t, 35, 0.001)
    direct = rollout_reference(model, ref)[0]
    scene = _SceneKinematics()
    try:
        q = np.degrees(inverse(scene, direct[:, :3]))
    finally:
        scene.close()
    paths = {}
    counts = {}
    for name, i, k, col, sign in [
        ("reach", 0, 1, 0, 1),
        ("hold", 1, 2, 3, 1),
        ("lift", 1, 2, 2, 1),
        ("move", 2, 3, 1, -1),
        ("down", 3, 4, 2, -1),
        ("release", 4, 5, 3, -1),
        ("back", 4, 5, 0, -1),
    ]:
        samples = []
        for r, g, bb in zip(x, f, b, strict=True):
            v = (r[:, col] if col < 3 else g)[bb[i] : bb[k] + 1]
            if not np.isfinite(v).all() or sign * (v[-1] - v[0]) < (5 if col == 3 else 0.01):
                continue
            samples.append(np.interp(GRID, np.linspace(0, 1, len(v)), (v - v[0]) / (v[-1] - v[0])))
        counts[name] = len(samples)
        y = np.median(samples, axis=0)
        y = gaussian_filter1d(np.maximum.accumulate(np.clip(y, 0, 1)), 12)
        y = np.interp(GRID, np.linspace(0.10, 0.90, len(y)), (y - y[0]) / (y[-1] - y[0]))[:, None]
        m = fit_reference(y, 1.0, 15, 0.001)
        z = rollout_reference(m, y)[0][:, 0]
        paths[name] = (z - z[0]) / (z[-1] - z[0])
        paths[name + "_weights"] = m.weights
        paths[name + "_reference"] = y[:, 0]
    print(counts)
    np.savez(
        ROOT / "model.npz",
        **paths,
        q=q,
        direct=direct,
        ref=ref,
        bounds=dst,
        tau=t,
        weights=model.weights,
    )
    (ROOT / "training.json").write_text(json.dumps(dict(samples=len(x), segments=counts), indent=2))


if __name__ == "__main__":
    train(x, f, t)
