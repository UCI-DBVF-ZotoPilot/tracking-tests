"""Ring-labelling feasibility (planning input, study only):
1. how often a size-ratio labeller (no truth) agrees with the truth-matched labels;
2. which labelled centre estimator beats today's median, with truth labels and with ratio labels.

    python label_feasibility.py descent100_full [--stride 1]

Estimators (all from the same tracker detections, undistorted, re-distorted at the end):
  median      today's detector centre (median of all group centres)
  inner       median of inner band edges only (b1_in, b2_in, hole), no parallax correction
  inner_par   inner edges, each corrected to the truth plane z_ref by its height (parallax)
  pair_par    band midlines: mean of a band's inner and outer edge centres (cancels the outer/inner
              edge bias), parallax-corrected at the band's mean height; unpaired edges dropped
  nocode      all labelled edges except the rim code band and the floor ring, no correction
"""
from __future__ import annotations

import argparse
import math
import sys

import numpy as np

import common as C
from payload_vision import CameraModel, Tracker
from proto_parallax import CAM, F, PP, Z_REF, redistort

INNER = ("hole", "b1_in", "b2_in")
BANDS_P = {"b1": ("b1_in", "b1_out"), "b2": ("b2_in", "b2_out")}
EXCL = ("code_in", "code_out", "floor_in", "floor_out")


def label_ratio(ells_u, tol=0.06):
    """Labels from the group's own sizes: try each edge as the largest ellipse, keep the hypothesis
    under which the most ellipses match an edge's predicted size (nadir model a = f r / D)."""
    a0 = ells_u[0].a
    best = None
    for h, (r0, z0) in C.EDGES.items():
        D0 = F * r0 / a0
        labs, score = [], 0
        for e in ells_u:
            cand = []
            for n, (r, z) in C.EDGES.items():
                D = D0 + z0 - z
                if D > 0.2:
                    cand.append((abs(math.log(e.a / (F * r / D))), n))
            d, n = min(cand) if cand else (9, None)
            labs.append(n if d < tol else None)
            score += d < tol
        if best is None or score > best[0]:
            best = (score, labs)
    return best[1]


RISE = {"floor_in", "b1_in", "b2_in"}          # dark -> bright going outward
FALL = {"floor_out", "b1_out", "b2_out", "code_out"}


def polarity(img, e, off=1.5, n=48):
    """+1 if the image gets brighter going outward across the ellipse, -1 if darker."""
    import cv2
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    th = math.radians(e.angle_deg)
    ct, st = np.cos(t), np.sin(t)
    def pts(s):
        x = (e.a + s) * ct
        y = (e.b + s) * st
        return (e.cx + x * math.cos(th) - y * math.sin(th)).astype(np.float32), \
               (e.cy + x * math.sin(th) + y * math.cos(th)).astype(np.float32)
    f = img.astype(np.float32)
    vo = cv2.remap(f, *pts(off), cv2.INTER_LINEAR).ravel()
    vi = cv2.remap(f, *pts(-off), cv2.INTER_LINEAR).ravel()
    return 1 if np.median(vo - vi) > 0 else -1


def label_v2(img, ells, ells_u, tol=0.05, dup=0.015, D_prior=None, prior_tol=0.15):
    """Size ratios + edge polarity + monotone one-to-one order (bigger ellipse -> bigger edge radius).
    Near-equal ellipses (|log a ratio| < dup: the two contours of one threshold blob after the refit)
    share one label. Hypotheses: each edge as the largest cluster; the scale D is refitted from all
    assigned clusters and the assignment repeated once. Best = most labelled clusters, then lowest rms."""
    pol = [polarity(img, e) for e in ells]
    order = sorted(range(len(ells_u)), key=lambda i: -ells_u[i].a)
    clusters = []                                   # [indices], largest first
    for i in order:
        if clusters and abs(math.log(ells_u[clusters[-1][0]].a / ells_u[i].a)) < dup:
            clusters[-1].append(i)
        else:
            clusters.append([i])
    ca = [float(np.mean([ells_u[i].a for i in c])) for c in clusters]
    cp = [1 if sum(pol[i] for i in c) > 0 else -1 for c in clusters]
    names = sorted(C.EDGES, key=lambda k: -C.EDGES[k][0])

    def assign(Dtop, ztop):
        labs, res, last = [], [], 1e9
        for a, p in zip(ca, cp):
            cand = []
            for n in names:
                r, z = C.EDGES[n]
                ok_pol = (n in RISE and p > 0) or (n in FALL and p < 0) or n not in RISE | FALL
                D = Dtop + ztop - z
                if ok_pol and r < last and D > 0.2:
                    cand.append((abs(math.log(a / (F * r / D))), n))
            d, n = min(cand) if cand else (9, None)
            if d < tol:
                labs.append(n); res.append(d); last = C.EDGES[n][0]
            else:
                labs.append(None)
        return labs, res

    best = None
    for h in names:
        r0, z0 = C.EDGES[h]
        labs, res = assign(F * r0 / ca[0], z0)
        if labs[0] is None:
            continue
        # refit the plane depth at z0 from every labelled cluster, then reassign once
        Ds = [F * C.EDGES[n][0] / a - (z0 - C.EDGES[n][1]) for n, a in zip(labs, ca) if n]
        Dfit = float(np.median(Ds))
        if D_prior is not None and abs(math.log((Dfit + z0 - Z_REF) / D_prior)) > prior_tol:
            continue                                # hypothesis contradicts the height prior
        labs, res = assign(Dfit, z0)
        score = (sum(x is not None for x in labs), -float(np.sqrt(np.mean(np.square(res)))) if res else 0)
        if best is None or score > best[0]:
            best = (score, labs)
    out = [None] * len(ells_u)
    if best:
        for c, n in zip(clusters, best[1]):
            for i in c:
                out[i] = n
    return out


def label_prior(img, ells, ells_u, D_ring, tol=0.05, dup=0.015):
    """Labels from a height prior (camera-to-ring-plane depth D_ring, e.g. the previous frame's estimate
    or the altimeter): each near-equal cluster takes the polarity-compatible edge whose predicted size
    at that depth is closest within tol, one edge per cluster, monotone in size."""
    pol = [polarity(img, e) for e in ells]
    order = sorted(range(len(ells_u)), key=lambda i: -ells_u[i].a)
    out, last, prev_a, prev_n = [None] * len(ells_u), 1e9, None, None
    for i in order:
        a, p = ells_u[i].a, pol[i]
        if prev_a is not None and prev_n and abs(math.log(prev_a / a)) < dup:
            out[i] = prev_n
            continue
        cand = []
        for n, (r, z) in C.EDGES.items():
            ok_pol = (n in RISE and p > 0) or (n in FALL and p < 0) or n not in RISE | FALL
            D = D_ring + Z_REF - z
            if ok_pol and r < last:
                cand.append((abs(math.log(a / (F * r / D))), n))
        d, n = min(cand) if cand else (9, None)
        if d < tol:
            out[i] = n
            last = C.EDGES[n][0]
        prev_a, prev_n = a, out[i]
    return out


def corr(e, lab):
    r, z = C.EDGES[lab]
    D = F * r / e.a
    return PP + (np.array([e.cx, e.cy]) - PP) * D / (D + z - Z_REF)


def estimators(d, labels):
    eu = d.ellipses_undistorted
    L = list(zip(eu, labels))
    out = {}
    inn = [np.array([e.cx, e.cy]) for e, l in L if l in INNER]
    out["inner"] = np.median(inn, axis=0) if inn else None
    innc = [corr(e, l) for e, l in L if l in INNER]
    out["inner_par"] = np.median(innc, axis=0) if innc else None
    mids = []
    for bi, bo in BANDS_P.values():
        ci = [corr(e, l) for e, l in L if l == bi]
        co = [corr(e, l) for e, l in L if l == bo]
        if ci and co:
            mids.append((np.mean(ci, axis=0) + np.mean(co, axis=0)) / 2)
    out["pair_par"] = np.median(mids, axis=0) if mids else None
    nc = [np.array([e.cx, e.cy]) for e, l in L if l is not None and l not in EXCL]
    out["nocode"] = np.median(nc, axis=0) if nc else None
    out = {k: (redistort(v) if v is not None else None) for k, v in out.items()}
    out["hybrid"] = out["pair_par"] if out["pair_par"] is not None else np.array(d.centre)
    return out


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("sequence")
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--labeller", default="v2", choices=("v1", "v2", "prior"))
    ap.add_argument("--prior-noise", type=float, default=0.05, help="1-sd relative error of the height prior")
    ap.add_argument("--dz", type=float, default=0.0, help="add to every edge height (m): the fitted render offset")
    a = ap.parse_args()
    if a.dz:
        for k, (r, z) in list(C.EDGES.items()):
            C.EDGES[k] = (r, z + a.dz)
    fdirs, poses = C.load_sequence(a.sequence, a.stride)
    trk = Tracker(camera=CAM)
    rng = np.random.default_rng(0)
    H, agree, total, unl_o, unl_r = [], 0, 0, 0, 0
    ab, wrong = {}, 0
    names = ("median", "inner", "inner_par", "pair_par", "nocode", "hybrid")
    err = {(lab, n): [] for lab in ("oracle", "ratio") for n in names}
    for fd, ps in zip(fdirs, poses):
        img = C.read(fd)
        d = trk.update(img)
        if d is None:
            continue
        tr = C.truth_px(ps)
        pred = C.predicted_edges(ps)
        lo = [m[0] if m[1] < 0.08 else None for m in (C.match_edge(e, pred) for e in d.ellipses)]
        if a.labeller == "prior":
            D_true = ps["height_m"] - Z_REF - ps["lift_m"]
            lr = label_v2(img, d.ellipses, d.ellipses_undistorted,
                          D_prior=D_true * (1 + a.prior_noise * rng.standard_normal()))
        elif a.labeller == "v2":
            lr = label_v2(img, d.ellipses, d.ellipses_undistorted)
        else:
            lr = label_ratio(d.ellipses_undistorted)
        bb = C.band(ps["height_m"])
        for x, y in zip(lo, lr):
            if x is not None:
                total += 1
                agree += x == y
                ab.setdefault(bb, [0, 0])
                ab[bb][0] += x == y
                ab[bb][1] += 1
                wrong += y is not None and x != y
        unl_o += sum(x is None for x in lo)
        unl_r += sum(y is None for y in lr)
        H.append(ps["height_m"])
        for lab, L in (("oracle", lo), ("ratio", lr)):
            est = estimators(d, L)
            err[(lab, "median")].append(math.dist(d.centre, tr))
            for n in names[1:]:
                c = est[n]
                err[(lab, n)].append(math.dist(c, tr) if c is not None else math.nan)
    H = np.array(H)
    print(f"{a.sequence}: {len(H)} frames; ratio labels agree with truth labels on {agree}/{total} "
          f"({100 * agree / max(total, 1):.1f} %); unlabelled ellipses oracle {unl_o}, ratio {unl_r}")
    print("agreement by band: " + ", ".join(f"{b} {v[0]}/{v[1]}" for b, v in ab.items())
          + f"; labelled but wrong: {wrong}")
    print("| labels | estimator | " + " | ".join(f"{b} med / p95 / max (missing)" for b in ("all",) + C.BANDS) + " |")
    for (lab, n), v in err.items():
        if lab == "ratio" and n == "median":
            continue
        v = np.array(v)
        cells = []
        for b in ("all",) + C.BANDS:
            m = np.ones(len(H), bool) if b == "all" else np.array([C.band(h) == b for h in H])
            x = v[m]
            ok = x[~np.isnan(x)]
            cells.append(f"{np.median(ok):.3f} / {np.percentile(ok, 95):.3f} / {ok.max():.3f} ({np.isnan(x).sum()})"
                         if len(ok) else "-")
        print(f"| {lab} | {n} | " + " | ".join(cells) + " |")


if __name__ == "__main__":
    main()
