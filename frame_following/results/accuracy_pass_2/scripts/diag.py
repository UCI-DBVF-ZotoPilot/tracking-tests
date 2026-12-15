"""Decompose the centre error per frame: which physical edges the group holds, where each edge's exact
imaged ellipse centre lies vs truth (geometry), and each detected ellipse's residual vs its own exact
ellipse (edge localisation).

    python diag.py descent100_full [--stride 1] [--image 3_mjpeg.png] [--out diag_descent100_full.json]
"""
from __future__ import annotations

import argparse
import json
import sys
import time

import numpy as np

import common as C
from payload_vision import Tracker


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("sequence")
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--image", default="3_mjpeg.png")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    fdirs, poses = C.load_sequence(a.sequence, a.stride)
    trk = Tracker()
    rows = []
    for fd, ps in zip(fdirs, poses):
        img = C.read(fd, a.image)
        t0 = time.perf_counter()
        d = trk.update(img)
        ms = (time.perf_counter() - t0) * 1e3
        tr = C.truth_px(ps)
        pred = C.predicted_edges(ps)
        row = dict(frame=fd.name, h=ps["height_m"], truth=tr.tolist(), ms=ms, mode=trk.last_mode,
                   frac=(tr - np.floor(tr)).tolist(),
                   pred={k: dict(c=v[0].tolist(), a=v[1], b=v[2], axis=v[3].tolist()) for k, v in pred.items()})
        if d is not None:
            row["centre"] = list(d.centre)
            row["err"] = (np.array(d.centre) - tr).tolist()
            ells = []
            for e in d.ellipses:
                name, dist = C.match_edge(e, pred)
                ells.append(dict(cx=e.cx, cy=e.cy, a=e.a, b=e.b, ang=e.angle_deg, pol=e.polarity, st=e.strength,
                                 edge=name, match=dist, res=(np.array([e.cx, e.cy]) - pred[name][0]).tolist(),
                                 da=e.a - pred[name][1]))
            row["ells"] = ells
        rows.append(row)
    out = a.out or f"diag_{a.sequence}.json"
    C.HERE.joinpath("..", "data").mkdir(exist_ok=True)
    p = (C.HERE / ".." / "data" / out).resolve()
    p.write_text(json.dumps(rows))
    errs = np.array([np.hypot(*r["err"]) for r in rows if "err" in r])
    print(a.sequence, len(rows), "frames; median / p95 / max", np.round(np.percentile(errs, [50, 95, 100]), 3), "->", p)


if __name__ == "__main__":
    main()
