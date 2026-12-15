"""Prototype (before touching payload_vision): refit each group ellipse on sub-pixel gradient-maximum
points sampled along the fitted ellipse's normals, and compare per-edge residuals with the threshold
contour fit.

    python proto_subpix.py descent100_full --stride 50
"""
from __future__ import annotations

import argparse
import sys
import time

import cv2
import numpy as np

import common as C
from payload_vision import detect
from payload_vision.detect import best_group, find_ellipses


def refine(img, gx, gy, e, n_pts=96, half=2.0, step=0.25, min_rel=0.3):
    """Gradient-max points along the normals of ellipse e (processed-image coordinates)."""
    t = np.linspace(0, 2 * np.pi, n_pts, endpoint=False)
    ca, sa = np.cos(np.radians(e.angle_deg)), np.sin(np.radians(e.angle_deg))
    x = e.a * np.cos(t)
    y = e.b * np.sin(t)
    px = e.cx + ca * x - sa * y
    py = e.cy + sa * x + ca * y
    nx_l, ny_l = np.cos(t) / e.a, np.sin(t) / e.b          # outward normal in the ellipse frame
    nx = ca * nx_l - sa * ny_l
    ny = sa * nx_l + ca * ny_l
    nn = np.hypot(nx, ny)
    nx, ny = nx / nn, ny / nn
    s = np.arange(-half, half + 1e-9, step)
    X = (px[:, None] + nx[:, None] * s[None]).astype(np.float32)
    Y = (py[:, None] + ny[:, None] * s[None]).astype(np.float32)
    GX = cv2.remap(gx, X, Y, cv2.INTER_LINEAR)
    GY = cv2.remap(gy, X, Y, cv2.INTER_LINEAR)
    gn = GX * nx[:, None] + GY * ny[:, None]                # signed derivative along the outward normal
    sign = np.sign(np.median(gn.sum(1)))
    gn = gn * sign
    k = np.argmax(gn, axis=1)
    ok = (k > 0) & (k < len(s) - 1)
    peak = gn[np.arange(len(k)), k]
    ok &= peak > min_rel * np.median(peak)
    i = np.arange(len(k))[ok]
    k = k[ok]
    g0, g1, g2 = gn[i, k - 1], gn[i, k], gn[i, k + 1]
    den = g0 - 2 * g1 + g2
    off = np.where(np.abs(den) > 1e-9, 0.5 * (g0 - g2) / den, 0.0)
    sk = s[k] + np.clip(off, -0.5, 0.5) * step
    pts = np.c_[px[i] + nx[i] * sk, py[i] + ny[i] * sk].astype(np.float32)
    if len(pts) < 12:
        return None
    (cx, cy), (A, B), ang = cv2.fitEllipse(pts)
    return cx, cy, max(A, B) / 2, min(A, B) / 2


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("sequence")
    ap.add_argument("--stride", type=int, default=50)
    ap.add_argument("--half", type=float, default=2.0)
    a = ap.parse_args()
    fdirs, poses = C.load_sequence(a.sequence, a.stride)
    E0, E1, R0, R1 = [], [], [], []
    for fd, ps in zip(fdirs, poses):
        img = C.read(fd)
        tr = C.truth_px(ps)
        pred = C.predicted_edges(ps)
        d = detect(img, roi=(int(tr[0]) - 120, int(tr[1]) - 120, 240, 240))
        x0, y0 = d.roi[:2]
        crop = img[y0:y0 + d.roi[3], x0:x0 + d.roi[2]]
        g = crop.astype(np.float32)
        gx = cv2.Sobel(g, cv2.CV_32F, 1, 0) / 8
        gy = cv2.Sobel(g, cv2.CV_32F, 0, 1) / 8
        t0 = time.perf_counter()
        cs = []
        for e in d.ellipses:
            el = type(e)(e.cx - x0, e.cy - y0, e.a, e.b, e.angle_deg, e.polarity, e.strength)
            r = refine(crop, gx, gy, el, half=min(a.half, max(0.75, 0.25 * e.b)))
            name, _ = C.match_edge(e, pred)
            R0.append((name, e.polarity, *(np.array([e.cx, e.cy]) - pred[name][0])))
            if r is None:
                continue
            c = np.array([r[0] + x0, r[1] + y0])
            cs.append(c)
            R1.append((name, e.polarity, *(c - pred[name][0])))
        ms = (time.perf_counter() - t0) * 1e3
        c1 = np.median(cs, axis=0)
        E0.append(np.array(d.centre) - tr)
        E1.append(c1 - tr)
        print(f"{fd.name} h {ps['height_m']:.2f} err {np.hypot(*E0[-1]):.3f} -> {np.hypot(*E1[-1]):.3f}  refine {ms:.2f} ms ({len(d.ellipses)} ells)")
    E0, E1 = np.array(E0), np.array(E1)
    print("median |err|", np.median(np.hypot(*E0.T)).round(3), "->", np.median(np.hypot(*E1.T)).round(3),
          " max", np.hypot(*E0.T).max().round(3), "->", np.hypot(*E1.T).max().round(3))
    for lab, R in (("threshold", R0), ("subpix", R1)):
        print(lab)
        names = sorted({(r[0], r[1]) for r in R}, key=lambda k: C.EDGES[k[0]][0])
        for k in names:
            v = np.array([r[2:] for r in R if (r[0], r[1]) == k], float)
            print(f"   {k[0]:9s} {k[1]:+d} ({v[:, 0].mean():+.3f}, {v[:, 1].mean():+.3f}) n {len(v)}")


if __name__ == "__main__":
    main()
