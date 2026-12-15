"""Before/after evaluation of payload_vision settings on the four rendered sequences (CPU only).

    python evaluate.py --tag subpix_on  [--set subpixel_edges=False ...] [--seqs a,b] [--per-frame] [--labelled]

Runs the shipped Tracker (and optionally per-frame detection) with DetectorConfig overrides, and writes
data/eval_<tag>.json: per sequence and height band, centre error median / p95 / max, ms median / max
(tracker, ROI frames), found, ID accepted / wrong (decode_id on every found frame).
--labelled: the Tracker gets the calibrated camera, label_rings is set, and centre_labelled is scored
(with the count of each centre_labelled_method).
--attitude: with --labelled, every frame also passes the camera's gravity direction (from pose.json) as
gravity_cam, so centre_labelled is corrected for a tilted camera (payload_vision, 2026-12-15).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import replace

import cv2
import numpy as np

import common as C
from payload_vision import DetectorConfig, Tracker, decode_id, detect
from proto_parallax import CAM


def parse_set(items):
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        cur = getattr(DetectorConfig(), k)
        out[k] = (v.lower() in ("1", "true", "yes")) if isinstance(cur, bool) else type(cur)(v)
    return out


def stats(errs, ms=None):
    e = np.asarray([x for x in errs if x is not None], float)
    d = dict(n=len(errs), found=int(len(e)))
    if len(e):
        d.update(med=round(float(np.median(e)), 3), p95=round(float(np.percentile(e, 95)), 3), max=round(float(e.max()), 3))
    if ms is not None and len(ms):
        d.update(ms_med=round(float(np.median(ms)), 2), ms_max=round(float(np.max(ms)), 2))
    return d


def run_seq(name, cfg, per_frame, k_true=7, frames=None, labelled=False, attitude=False):
    fdirs, poses = C.load_sequence(name)
    imgs = frames or [C.read(f) for f in fdirs]
    truths = [C.truth_px(p) for p in poses]
    hs = [p["height_m"] for p in poses]
    gs = [C.cam(p)[0] @ np.array([0.0, 0.0, -1.0]) if attitude else None for p in poses]
    out = {}
    cam = CAM if labelled else None
    runs = [("tracker", Tracker(cfg, camera=cam))] + ([("per_frame", None)] if per_frame else [])
    for rn, trk in runs:
        errs, ms, modes, ids, methods = [], [], [], [], []
        for img, tr, g in zip(imgs, truths, gs):
            t0 = time.perf_counter()
            if trk is None:
                d = detect(img, cfg, camera=cam, gravity_cam=g)
                d = d if d is not None and d.confident else None
                mode = "full"
            else:
                d = trk.update(img, gravity_cam=g) if g is not None else trk.update(img)
                mode = trk.last_mode
            dt = (time.perf_counter() - t0) * 1e3
            modes.append(mode)
            ms.append(dt)
            if d is None:
                errs.append(None)
                ids.append(None)
                continue
            errs.append(math.dist(d.centre_labelled if labelled else d.centre, tr))
            methods.append(d.centre_labelled_method)
            r = decode_id(img, d)
            ids.append(r.k if r.accepted else 0)
        res = {"all": stats(errs, [m for m, md in zip(ms, modes) if md == "roi"] or ms)}
        for b in C.BANDS:
            idx = [i for i, h in enumerate(hs) if C.band(h) == b]
            if idx:
                res[b] = stats([errs[i] for i in idx], [ms[i] for i in idx if modes[i] == "roi"] or [ms[i] for i in idx])
        res["id_accepted"] = sum(1 for k in ids if k)
        res["id_wrong"] = sum(1 for k in ids if k and k != k_true)
        res["modes"] = {m: modes.count(m) for m in set(modes)}
        if labelled:
            res["methods"] = {m: methods.count(m) for m in set(methods)}
        res["errors"] = [None if e is None else round(e, 4) for e in errs]
        out[rn] = res
    return out


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    cv2.setNumThreads(1)
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--seqs", default=",".join(C.SEQUENCES))
    ap.add_argument("--per-frame", action="store_true")
    ap.add_argument("--labelled", action="store_true")
    ap.add_argument("--attitude", action="store_true")
    a = ap.parse_args()
    cfg = replace(DetectorConfig(), **({"label_rings": True} if a.labelled else {}), **parse_set(a.set))
    res = {"tag": a.tag, "config": {k: v for k, v in vars(cfg).items()}, "sequences": {}}
    for s in a.seqs.split(","):
        res["sequences"][s] = run_seq(s, cfg, a.per_frame, labelled=a.labelled, attitude=a.attitude)
        for rn, r in res["sequences"][s].items():
            print(f"{a.tag} {s:20s} {rn:9s} all {r['all']}  ID {r['id_accepted']} wrong {r['id_wrong']} {r.get('methods', '')}")
            for b in C.BANDS:
                if b in r:
                    print(f"      {b:8s} {r[b]}")
    p = (C.HERE / ".." / "data" / f"eval_{a.tag}.json").resolve()
    p.write_text(json.dumps(res, indent=1, default=str))
    print("->", p)


if __name__ == "__main__":
    main()
