"""Write a camera trajectory for s2r.renderPayloadPoses: a precision-landing descent over the payload.

    <sim2real>/.venv/Scripts/python.exe frame_following/make_trajectory.py descent [--frames 40]

Trajectories (camera position relative to the payload, metres; heading in degrees):

* ``descent``: 10 m -> 2 m in 6 s (1.33 m/s, the final approach). The drone starts offset
  (1.2, -0.8) m, converging on the payload with an exponential decay plus a 0.25 m wind wobble
  (0.6 Hz); the heading drifts from 0 to 25 degrees.
* ``hover``: 5 m, 3 s, small station-keeping wander (0.15 m), heading +/-5 degrees: the easy case.

Rendered frames are sparse in time (40 frames over 6 s = 6.7 Hz) while the B0332 runs at 100 FPS, so
the image moves ~15x further between consecutive rendered frames than between real ones: a harder
test of frame following than flight. The script prints that motion so the report can state it.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

RING_Z = 0.405 + 0.03     # ring height above the soil on grass (sim2real assets/payload/geometry.json)


def descent(n: int):
    t = np.linspace(0.0, 6.0, n)
    h = 10.0 - (10.0 - 2.0) * t / 6.0
    decay = np.exp(-t / 2.0)
    dx = 1.2 * decay + 0.25 * np.sin(2 * math.pi * 0.6 * t)
    dy = -0.8 * decay + 0.25 * np.cos(2 * math.pi * 0.6 * t + 0.7) - 0.25 * math.cos(0.7) * decay
    yaw = 25.0 * t / 6.0
    return t, dx, dy, h, yaw


def hover(n: int):
    t = np.linspace(0.0, 3.0, n)
    h = np.full_like(t, 5.0)
    dx = 0.15 * np.sin(2 * math.pi * 0.4 * t)
    dy = 0.15 * np.sin(2 * math.pi * 0.27 * t + 1.0)
    yaw = 5.0 * np.sin(2 * math.pi * 0.2 * t)
    return t, dx, dy, h, yaw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name", choices=["descent", "hover"])
    ap.add_argument("--frames", type=int, default=40)
    ap.add_argument("--out", type=Path, default=None, help="CSV path (default trajectories/<name>.csv)")
    a = ap.parse_args()
    t, dx, dy, h, yaw = {"descent": descent, "hover": hover}[a.name](a.frames)
    out = a.out or HERE / "trajectories" / f"{a.name}.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["frame", "t_s", "cam_dx_m", "cam_dy_m", "height_m", "cam_yaw_deg"])
        for i in range(len(t)):
            w.writerow([i, f"{t[i]:.4f}", f"{dx[i]:.4f}", f"{dy[i]:.4f}", f"{h[i]:.4f}", f"{yaw[i]:.3f}"])
    # expected image motion of the payload between consecutive rendered frames (sim2real's projection)
    from truth import K, ring_centre_px
    fx = K[0, 0]
    z = h - RING_Z
    px = []
    for i in range(len(t)):
        up = (math.sin(math.radians(yaw[i])), math.cos(math.radians(yaw[i])), 0.0)
        uv, _ = ring_centre_px((dx[i], dy[i], h[i]), up, (0.0, 0.0), RING_Z)
        px.append(uv - np.array([640.0, 400.0]))
    px = np.array(px)
    step = np.linalg.norm(np.diff(px, axis=0), axis=1)
    rings_a = 0.125 * fx / z               # outer white band's outer radius in px (0.125 m)
    print(f"wrote {out}: {len(t)} frames over {t[-1]:.1f} s ({(len(t) - 1) / t[-1]:.1f} Hz); "
          f"payload image offset from centre up to {np.abs(px).max():.0f} px; "
          f"motion between frames median {np.median(step):.1f} px, max {step.max():.1f} px "
          f"(tracker ROI gate 0.5 x ring radius = {0.5 * rings_a.min():.0f}-{0.5 * rings_a.max():.0f} px); "
          f"at 100 FPS the same path moves {np.median(step) * (len(t) - 1) / t[-1] / 100:.2f} px per frame")


if __name__ == "__main__":
    main()
