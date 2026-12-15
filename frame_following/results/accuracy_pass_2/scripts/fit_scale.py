"""Is the 'edges read 6.5 mm high' effect a height offset or an image-scale error?

For each truth-labelled band edge (diag_<seq>_f1.json), predict its centre exactly: the image of the
payload axis at the edge's mesh height (common.axis_px). In undistorted px, fit
    c - pred = k (pred - pp) + b
k = radial image-scale error about the principal point (a height offset instead gives k ~ dz/D, growing
with height). Reported per sequence, per height band, keyframes vs warped frames.

    python fit_scale.py
"""
import json
import sys

import numpy as np

import common as C
from proto_parallax import CAM, PP

SUFFIX = sys.argv[1] if len(sys.argv) > 1 else "f1"
EDG = ("b1_in", "b1_out", "b2_in", "b2_out")


def fit(rows):
    ys, gs = [], []
    for r, pose in rows:
        for e in r["ells"]:
            if e["match"] >= 0.08 or e["edge"] not in EDG:
                continue
            pred = CAM.undistort_points(np.array([C.axis_px(pose, C.EDGES[e["edge"]][1])]))[0]
            c = CAM.undistort_points(np.array([[e["cx"], e["cy"]]]))[0]
            ys.append(c - pred)
            gs.append(pred - PP)
    if len(gs) < 10:
        return None
    y, g = np.concatenate(ys), np.concatenate(gs)
    X = np.c_[g, np.tile([1, 0], len(gs)), np.tile([0, 1], len(gs))]
    beta, *_ = np.linalg.lstsq(X, y, rcond=None)
    res = y - X @ beta
    se = np.sqrt(res @ res / (len(y) - 3) * np.linalg.inv(X.T @ X)[0, 0])
    return len(gs), beta[0], se, beta[1:], np.sqrt(np.mean(res ** 2))


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    print("| sequence | subset | n edges | k (scale error) x1e3 | b px | rms px |")
    for seq in C.SEQUENCES:
        fdirs, poses = C.load_sequence(seq)
        byf = {d.name: p for d, p in zip(fdirs, poses)}
        rows = [(r, byf[r["frame"]]) for r in json.loads((C.HERE.parent / "data" / f"diag_{seq}_{SUFFIX}.json").read_text())
                if r["frame"] in byf]
        subsets = {"all": rows,
                   "keyframes": [x for x in rows if x[1].get("keyframe", True)],
                   "warped": [x for x in rows if not x[1].get("keyframe", True)]}
        for lo, hi in ((1.9, 3.2), (3.2, 5), (5, 10.1)):
            subsets[f"h {lo}-{hi}"] = [x for x in rows if lo <= x[1]["height_m"] < hi]
        for name, sub in subsets.items():
            f = fit(sub)
            if f:
                n, k, se, b, rms = f
                print(f"| {seq} | {name} | {n} | {1e3 * k:+.2f} ± {1e3 * se:.2f} | ({b[0]:+.2f}, {b[1]:+.2f}) | {rms:.2f} |")


if __name__ == "__main__":
    main()
