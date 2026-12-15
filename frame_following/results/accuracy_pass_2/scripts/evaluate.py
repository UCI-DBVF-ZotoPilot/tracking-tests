"""Before/after evaluation of payload_vision settings on the four rendered sequences (CPU only).

    python evaluate.py --tag subpix_on  [--set subpixel_edges=False ...] [--seqs a,b] [--per-frame]

Runs the shipped Tracker (and optionally per-frame detection) with DetectorConfig overrides, and writes
data/eval_<tag>.json: per sequence and height band, centre error median / p95 / max, ms median / max
(tracker, ROI frames), found, ID accepted / wrong (decode_id on every found frame).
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


def run_seq(name, cfg, per_frame, k_true=7, frames=None):
    fdirs, poses = C.load_sequence(name)
    imgs = frames or [C.read(f) for f in fdirs]
    truths = [C.truth_px(p) for p in poses]
    hs = [p["height_m"] for p in poses]
    out = {}
    runs = [("tracker", Tracker(cfg))] + ([("per_frame", None)] if per_frame else [])
    for rn, trk in runs:
        errs, ms, modes, ids = [], [], [], []
        for img, tr in zip(imgs, truths):
            t0 = time.perf_counter()
            if trk is None:
                d = detect(img, cfg)
                d = d if d is not None and d.confident else None
                mode = "full"
            else:
                d = trk.update(img)
                mode = trk.last_mode
            dt = (time.perf_counter() - t0) * 1e3
            modes.append(mode)
            ms.append(dt)
            if d is None:
                errs.append(None)
                ids.append(None)
                continue
            errs.append(math.dist(d.centre, tr))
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
    a = ap.parse_args()
    cfg = replace(DetectorConfig(), **parse_set(a.set))
    res = {"tag": a.tag, "config": {k: v for k, v in vars(cfg).items()}, "sequences": {}}
    for s in a.seqs.split(","):
        res["sequences"][s] = run_seq(s, cfg, a.per_frame)
        for rn, r in res["sequences"][s].items():
            print(f"{a.tag} {s:20s} {rn:9s} all {r['all']}  ID {r['id_accepted']} wrong {r['id_wrong']}")
            for b in C.BANDS:
                if b in r:
                    print(f"      {b:8s} {r[b]}")
    p = (C.HERE / ".." / "data" / f"eval_{a.tag}.json").resolve()
    p.write_text(json.dumps(res, indent=1, default=str))
    print("->", p)


if __name__ == "__main__":
    main()
