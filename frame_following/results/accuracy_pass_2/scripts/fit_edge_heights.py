"""Effective height of each ring edge as the renders show it (planning input for ring labelling).

For each truth-labelled ellipse (diag_<seq>_f1.json), in undistorted px, with t the truth centre and
D the depth of the truth plane:   c_e - t = (t - pp) * dz_e / D + b_e
dz_e (edge height above the truth plane, m) and b_e (a constant localisation bias, px) are fitted by
least squares over all frames. Compared with the mesh table in common.EDGES.

    python fit_edge_heights.py descent100_full [f1|f1s]
"""
from __future__ import annotations

import json
import sys

import numpy as np

import common as C
from proto_parallax import CAM, PP, Z_REF


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    seq = sys.argv[1] if len(sys.argv) > 1 else "descent100_full"
    SUFFIX = sys.argv[2] if len(sys.argv) > 2 else "f1"   # f1s: truth with the render scale (truth.py)
    rows = json.loads((C.HERE.parent / "data" / f"diag_{seq}_{SUFFIX}.json").read_text())
    acc = {}
    for r in rows:
        t = CAM.undistort_points(np.array([r["truth"]]))[0]
        D = r["h"] - (Z_REF + 0.03)
        for e in r.get("ells", []):
            if e["match"] >= 0.08:
                continue
            c = CAM.undistort_points(np.array([[e["cx"], e["cy"]]]))[0]
            acc.setdefault(e["edge"], []).append((c - t, (t - PP) / D))
    print(f"{seq}: dz = edge height above the truth plane (z_ref {Z_REF} m); b = constant bias px")
    print("| edge | n | mesh dz mm | fitted dz mm (± 1 sd) | b px (x, y) | rms residual px |")
    for k in sorted(acc, key=lambda k: C.EDGES[k][0]):
        v = acc[k]
        if len(v) < 20:
            continue
        y = np.concatenate([d for d, _ in v])                      # 2n
        g = np.concatenate([s for _, s in v])                      # 2n
        n = len(v)
        X = np.zeros((2 * n, 3))
        X[:, 0] = g
        X[0::2, 1] = 1
        X[1::2, 2] = 1
        beta, *_ = np.linalg.lstsq(X, y, rcond=None)
        res = y - X @ beta
        s2 = res @ res / max(2 * n - 3, 1)
        cov = s2 * np.linalg.inv(X.T @ X)
        print(f"| {k} | {n} | {1000 * (C.EDGES[k][1] - Z_REF):+.1f} | {1000 * beta[0]:+.1f} ± {1000 * np.sqrt(cov[0, 0]):.1f} | "
              f"({beta[1]:+.2f}, {beta[2]:+.2f}) | {np.sqrt(s2):.2f} |")


if __name__ == "__main__":
    main()
