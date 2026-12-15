"""Print one frame's detection, labels and every group ellipse against the predicted edges (CPU, one frame).

    python diag_frame.py <sequence> <frame> [--prior TRUE|none] [--set k=v ...]

For each ellipse of the group (undistorted fit when labelling): a, polarity, label, and the physical edge
with the closest predicted size + its size ratio. Then centre / centre_labelled / truth and the method.
--prior TRUE passes the true camera-to-z_ref depth as depth_prior_m (what a locked tracker carries).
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
from payload_vision import DetectorConfig, detect, rings  # noqa: E402
from proto_parallax import CAM  # noqa: E402


def true_depth(pose):
    R, t = C.cam(pose)
    px, py = pose["payload_at_m"]
    p = R @ np.array([px, py, pose["ring_z_m"] + pose["lift_m"]]) + t.reshape(3)
    return float(p[2])


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("seq"); ap.add_argument("frame", type=int)
    ap.add_argument("--prior", default="none")
    ap.add_argument("--set", nargs="*", default=[])
    a = ap.parse_args()
    fd = C.RENDERS / a.seq / f"f{a.frame:04d}"
    pose = json.loads((fd / "pose.json").read_text())
    img = C.read(fd)
    g = C.cam(pose)[0] @ np.array([0.0, 0.0, -1.0])
    cfg = replace(DetectorConfig(), label_rings=True, **E.parse_set(a.set))
    dz = true_depth(pose)
    prior = dz if a.prior == "TRUE" else None
    d = detect(img, cfg, camera=CAM, gravity_cam=g, depth_prior_m=prior)
    tr = C.truth_px(pose)
    print(f"{a.seq} f{a.frame:04d}: h {pose['height_m']:.2f} m, roll {pose.get('cam_roll_deg', 0):.1f} pitch "
          f"{pose.get('cam_pitch_deg', 0):.1f}; true depth to z_ref {dz:.3f} m; prior {prior}")
    if d is None:
        print("  not found"); return
    pred = C.predicted_edges(pose)
    eu = d.ellipses_undistorted or d.ellipses
    pol = rings.edge_polarity(img, d.ellipses, cfg.label_polarity_offset_px, cfg.label_polarity_samples)
    for e, eu_, p, lab in zip(d.ellipses, eu, pol, d.labels or [None] * len(d.ellipses)):
        name, r = C.match_edge(e, pred)
        print(f"  a {e.a:7.2f} (undist {eu_.a:7.2f}) b/a {e.b / e.a:.3f} pol {p:+d} label {str(lab):9s} "
              f"nearest {name:9s} pred a {pred[name][1]:7.2f} log-ratio {r:+.3f}  centre ({e.cx:.2f}, {e.cy:.2f})")
    print(f"  centre err {math.dist(d.centre, tr):.3f} px; centre_labelled err "
          f"{math.dist(d.centre_labelled, tr) if d.centre_labelled else float('nan'):.3f} px; method "
          f"{d.centre_labelled_method}; plane z {d.centre_plane_z}; n_sizes {d.n_sizes}")
    if d.labels and any(d.labels):
        print(f"  depth from labels {rings.plane_depth(tuple(eu), d.labels, float(CAM.K[0, 0]), cfg.ring_geometry):.3f} m")


if __name__ == "__main__":
    main()
