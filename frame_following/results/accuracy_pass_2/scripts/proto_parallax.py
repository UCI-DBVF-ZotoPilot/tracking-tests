"""Prototype (study only, NOT in payload_vision: it needs the payload's ring geometry inside the detector,
which is a design decision for the user). Corrects each group ellipse's centre for the height of its
ring on the funnel cone, then takes the median.

For a near-nadir camera the image of the payload axis at height z satisfies (u(z) - pp) * D(z) = const,
with D the depth of that plane. A ring edge of plan radius r at height z_e with semi-major a has
D_e ~ f r / a (from its own size, no truth), and the plane at z_ref lies z_e - z_ref further away:
    u_ref = pp + (u_e - pp) * D_e / (D_e + z_e - z_ref)     (undistorted px; then re-distorted)
Labels: `--labels oracle` matches sizes to the truth-projected edges (upper bound on what labelling
can give); `--labels ratio` labels from the group's own size ratios (no truth): every edge hypothesis
for the largest ellipse is tried, and the one whose implied distance makes the most other ellipses
match an edge (within 6% in size) wins.

    python proto_parallax.py descent100_full [--labels ratio]
"""
from __future__ import annotations

import argparse
import math
import sys

import cv2
import numpy as np

import common as C
from payload_vision import CameraModel, Tracker

F = float(C.K[0, 0])
PP = C.K[:2, 2]
Z_REF = 0.405
CAM = CameraModel(C.K, C.DIST)


def redistort(u):
    n = (np.asarray(u, float) - PP) / [C.K[0, 0], C.K[1, 1]]
    p, _ = cv2.projectPoints(np.r_[n, 1.0].reshape(1, 3), np.zeros(3), np.zeros(3), C.K, C.DIST)
    return p.reshape(2)


def label_ratio(ells_u, tol=0.06):
    """Labels from size ratios only: hypothesis = (largest ellipse is edge X) -> D; score = matches."""
    names = list(C.EDGES)
    a0 = ells_u[0].a
    best = None
    for h in names:
        r0, z0 = C.EDGES[h]
        D0 = F * r0 / a0
        labs, score = [], 0
        for e in ells_u:
            cand = [(abs(math.log(e.a / (F * r / (D0 + z0 - z)))), n) for n, (r, z) in C.EDGES.items()]
            d, n = min(cand)
            labs.append(n if d < tol else None)
            score += d < tol
        if best is None or score > best[0]:
            best = (score, labs)
    return best[1]


def corrected_centre(det, labels):
    us = []
    for e, lab in zip(det.ellipses_undistorted, labels):
        if lab is None:
            continue
        r, z = C.EDGES[lab]
        D = F * r / e.a
        us.append(PP + (np.array([e.cx, e.cy]) - PP) * D / (D + z - Z_REF))
    if not us:
        return None
    return redistort(np.median(us, axis=0))


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("sequence")
    ap.add_argument("--labels", choices=("oracle", "ratio"), default="ratio")
    ap.add_argument("--stride", type=int, default=1)
    a = ap.parse_args()
    fdirs, poses = C.load_sequence(a.sequence, a.stride)
    trk = Tracker(camera=CAM)
    E0, E1, H, unl = [], [], [], 0
    for fd, ps in zip(fdirs, poses):
        d = trk.update(C.read(fd))
        if d is None:
            continue
        tr = C.truth_px(ps)
        if a.labels == "oracle":
            pred = C.predicted_edges(ps)
            labels = [C.match_edge(e, pred)[0] if C.match_edge(e, pred)[1] < 0.08 else None for e in d.ellipses]
        else:
            labels = label_ratio(d.ellipses_undistorted)
        unl += sum(l is None for l in labels)
        c1 = corrected_centre(d, labels)
        E0.append(math.dist(d.centre, tr))
        E1.append(math.dist(c1, tr) if c1 is not None else E0[-1])
        H.append(ps["height_m"])
    E0, E1, H = map(np.array, (E0, E1, H))
    print(f"{a.sequence} labels={a.labels}: {len(E0)} frames, unlabelled ellipses {unl}")
    for b in ("all",) + C.BANDS:
        m = np.ones(len(H), bool) if b == "all" else np.array([C.band(h) == b for h in H])
        if m.any():
            print(f"  {b:8s} n {m.sum():3d}  median {np.median(E0[m]):.3f} -> {np.median(E1[m]):.3f}   p95 "
                  f"{np.percentile(E0[m], 95):.3f} -> {np.percentile(E1[m], 95):.3f}   max {E0[m].max():.3f} -> {E1[m].max():.3f}")


if __name__ == "__main__":
    main()
