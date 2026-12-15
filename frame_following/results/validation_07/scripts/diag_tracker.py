"""Replay the shipped Tracker (label_rings + calibrated camera + gravity_cam) over a frame range, streaming
frames (low memory), and print per frame: mode, ROI, downscale, method, errors, depth prior.

    python diag_tracker.py <sequence> <first> <last> [--set k=v ...] [--show a,b]
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "accuracy_pass_2" / "scripts"))
import common as C  # noqa: E402
import evaluate as E  # noqa: E402
from payload_vision import DetectorConfig, Tracker  # noqa: E402
from proto_parallax import CAM  # noqa: E402


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("seq"); ap.add_argument("first", type=int); ap.add_argument("last", type=int)
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--show", default="")
    a = ap.parse_args()
    show = {int(x) for x in a.show.split(",") if x}
    cfg = replace(DetectorConfig(), label_rings=True, **E.parse_set(a.set))
    trk = Tracker(cfg, camera=CAM)
    for f in range(a.first, a.last + 1):
        fd = C.RENDERS / a.seq / f"f{f:04d}"
        pose = json.loads((fd / "pose.json").read_text())
        g = C.cam(pose)[0] @ np.array([0.0, 0.0, -1.0])
        prior = trk.depth_prior
        d = trk.update(C.read(fd), gravity_cam=g)
        tr = C.truth_px(pose)
        if d is None:
            print(f"f{f:04d} lost"); continue
        el = math.dist(d.centre_labelled, tr) if d.centre_labelled else float("nan")
        if f in show or not show:
            print(f"f{f:04d} h {pose['height_m']:.2f} mode {trk.last_mode:5s} roi {d.roi} prior "
                  f"{prior if prior is None else round(prior, 3)} method {d.centre_labelled_method:5s} "
                  f"err c {math.dist(d.centre, tr):.3f} lab {el:.3f} n_ell {len(d.ellipses)} labels {d.labels}")
            if show:
                pred = C.predicted_edges(pose)
                eu = d.ellipses_undistorted or d.ellipses
                print("    a (undist):", " ".join(f"{e.a:.2f}" for e in eu),
                      "| nearest:", " ".join(f"{C.match_edge(e, pred)[0]}{C.match_edge(e, pred)[1]:+.3f}" for e in d.ellipses))


if __name__ == "__main__":
    main()
