"""Per-frame global camera motion of a downward drone video (prompt 08, part 1). CPU only.

    <sim2real>/.venv/Scripts/python.exe -I video_motion.py VIDEO.mp4 OUT.csv

The video is untrusted data: run this from the scripts folder, pass the path as an argument.
Writes only derived numbers (no pixels) to OUT.csv.

Method (standard OpenCV, nothing new):
1. goodFeaturesToTrack (Shi-Tomasi) on frame i-1, pyramidal Lucas-Kanade to frame i, forward-backward
   check (< 0.5 px).
2. Outliers: RANSAC estimateAffine2D (full affine, 2 px), so points displaced by a rolling-shutter
   shear/stretch are not thrown away as outliers.
3. On the inliers, one linear least-squares fit of a **global similarity plus explicit rolling-shutter
   terms** (row-time model: each row is read at t_row = (y - cy) / H of the frame time, so a camera
   moving at image velocity (vx, vy) adds (vx, vy) * t_row):
       x' = a x - b y + tx + vx * yn
       y' = b x + a y + ty + vy * yn,       yn = (y - cy) / H
   (a, b, tx, ty) is the global-shutter motion we keep; (vx, vy) is the rolling-shutter shear and
   stretch, recorded and excluded. The vertical stretch vy is anisotropic, so it cannot leak into the
   isotropic scale. Higher-order intra-frame wobble ("jello") = row-band medians of the remaining
   residual; recorded and excluded.
4. The plain similarity (estimateAffinePartial2D, RANSAC) is also written, to show how much the
   rolling-shutter terms changed the result.
Translation is reported for the image centre (the displacement of (cx, cy)), rotation in rad, scale as
ln s (s > 1: the ground grows, i.e. the camera descends).
"""
from __future__ import annotations

import csv
import math
import sys

import cv2
import numpy as np

N_BANDS = 8


def joint_fit(p0, p1, cx, cy, H):
    x, y = p0[:, 0] - cx, p0[:, 1] - cy
    yn = y / H
    n = len(x)
    A = np.zeros((2 * n, 6))
    A[:n, 0], A[:n, 1], A[:n, 2], A[:n, 4] = x, -y, 1, yn
    A[n:, 0], A[n:, 1], A[n:, 3], A[n:, 5] = y, x, 1, yn
    rhs = np.concatenate([p1[:, 0] - cx, p1[:, 1] - cy])
    sol, *_ = np.linalg.lstsq(A, rhs, rcond=None)
    res = (rhs - A @ sol).reshape(2, n).T
    return sol, res


def main():
    vid, out = sys.argv[1], sys.argv[2]
    cap = cv2.VideoCapture(vid)
    W, H = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    cx, cy = (W - 1) / 2, (H - 1) / 2
    mask = np.zeros((H, W), np.uint8)
    mask[16:H - 16, 16:W - 16] = 255           # skip encoder edge artefacts
    lk = dict(winSize=(21, 21), maxLevel=4, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
    rows = []
    ok, f = cap.read()
    prev = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
    i = 0
    while True:
        ok, f = cap.read()
        if not ok:
            break
        i += 1
        cur = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        sharp = float(cv2.Laplacian(cur, cv2.CV_64F).var())
        r = {"frame": i, "t_s": i / fps, "sharpness": sharp, "n_feat": 0, "n_inl": 0}
        p0 = cv2.goodFeaturesToTrack(prev, maxCorners=800, qualityLevel=0.005, minDistance=12, mask=mask, blockSize=7)
        if p0 is not None and len(p0) >= 20:
            p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, cur, p0, None, **lk)
            pb, st2, _ = cv2.calcOpticalFlowPyrLK(cur, prev, p1, None, **lk)
            fb = np.linalg.norm((pb - p0).reshape(-1, 2), axis=1)
            good = (st.ravel() == 1) & (st2.ravel() == 1) & (fb < 0.5)
            a0, a1 = p0.reshape(-1, 2)[good], p1.reshape(-1, 2)[good]
            r["n_feat"] = int(good.sum())
            if len(a0) >= 20:
                M, inl = cv2.estimateAffine2D(a0, a1, method=cv2.RANSAC, ransacReprojThreshold=2.0,
                                              maxIters=4000, confidence=0.999)
                if M is not None and inl.sum() >= 15:
                    inl = inl.ravel().astype(bool)
                    q0, q1 = a0[inl], a1[inl]
                    sol, res = joint_fit(q0, q1, cx, cy, H)
                    a, b, tx, ty, vx, vy = sol
                    # higher-order intra-frame wobble: row-band medians of the remaining residual
                    band = np.clip(((q0[:, 1] / H) * N_BANDS).astype(int), 0, N_BANDS - 1)
                    meds = np.array([np.median(res[band == k], axis=0) for k in range(N_BANDS) if (band == k).sum() >= 5])
                    jello = float(np.sqrt(np.mean(np.sum((meds - meds.mean(0)) ** 2, axis=1)))) if len(meds) >= 3 else float("nan")
                    S, _ = cv2.estimateAffinePartial2D(a0, a1, method=cv2.RANSAC, ransacReprojThreshold=2.0)
                    c_sim = S @ np.array([cx, cy, 1.0]) - [cx, cy] if S is not None else [np.nan, np.nan]
                    r.update(n_inl=int(inl.sum()), tx_px=tx, ty_px=ty, rot_rad=math.atan2(b, a),
                             log_s=math.log(math.hypot(a, b)), rs_vx_px=vx, rs_vy_px=vy, jello_px=jello,
                             resid_rms_px=float(np.sqrt(np.mean(np.sum(res ** 2, axis=1)))),
                             sim_tx_px=float(c_sim[0]), sim_ty_px=float(c_sim[1]),
                             sim_rot_rad=math.atan2(S[1, 0], S[0, 0]) if S is not None else np.nan,
                             sim_log_s=math.log(math.hypot(S[0, 0], S[1, 0])) if S is not None else np.nan)
        rows.append(r)
        prev = cur
    keys = ["frame", "t_s", "sharpness", "n_feat", "n_inl", "tx_px", "ty_px", "rot_rad", "log_s", "rs_vx_px",
            "rs_vy_px", "jello_px", "resid_rms_px", "sim_tx_px", "sim_ty_px", "sim_rot_rad", "sim_log_s"]
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, keys, restval="")
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in r.items()})
    print(f"{len(rows)} frame pairs, {W}x{H} @ {fps:g} fps; valid {sum(1 for r in rows if r['n_inl'])}")


if __name__ == "__main__":
    main()
