"""Check (CPU, no rendering): truth.py's render scale removes the twin's legacy 0.3 % optics magnification.

1. truth.render_image_scale: legacy mono pose -> 1.002957; pose with optics_image_scale -> that value;
   DryRun pose -> 1.
2. On the rendered frames (every 20th of descent100_full, every frame of the 40-frame descent_A7), detected band-edge centres
   vs their exact predicted centres: the radial scale k must be ~0 with the render scale applied
   (|k| < 0.5e-3) and ~+3e-3 without it (the bug the scale corrects).

    python check_render_scale.py
"""
import sys

import numpy as np

import common as C
import truth
from payload_vision import Tracker
from proto_parallax import CAM, PP

EDG = ("b1_in", "b1_out", "b2_in", "b2_out")


def scale_fit(seq, stride=20):
    ys, gs = [], []
    trk = Tracker(camera=CAM)
    fdirs, poses = C.load_sequence(seq, stride)
    for fd, ps in zip(fdirs, poses):
        d = trk.update(C.read(fd))
        if d is None:
            continue
        pred = C.predicted_edges(ps)
        for e in d.ellipses:
            name, dist = C.match_edge(e, pred)
            if dist >= 0.08 or name not in EDG:
                continue
            p = CAM.undistort_points(np.array([C.axis_px(ps, C.EDGES[name][1])]))[0]
            c = CAM.undistort_points(np.array([[e.cx, e.cy]]))[0]
            ys.append(c - p)
            gs.append(p - PP)
    y, g = np.concatenate(ys), np.concatenate(gs)
    X = np.c_[g, np.tile([1, 0], len(gs)), np.tile([0, 1], len(gs))]
    return np.linalg.lstsq(X, y, rcond=None)[0][0], len(gs)


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    legacy = dict(height_m=5.0, ring_z_m=0.405, lift_m=0.03, mono_camera_stage=True)
    assert abs(truth.render_image_scale(legacy) - 1.002957) < 1e-6, truth.render_image_scale(legacy)
    assert truth.render_image_scale({**legacy, "optics_image_scale": 1.0}) == 1.0
    assert truth.render_image_scale({**legacy, "dry_run": True}) == 1.0
    print("[1] render_image_scale: legacy mono 1.002957, recorded value used, DryRun 1")
    ok = True
    for seq, stride in (("descent100_full", 20), ("descent_A7", 1)):
        res = {}
        for on in (True, False):
            C.RENDER_SCALE = on
            res[on] = scale_fit(seq, stride)
        C.RENDER_SCALE = True
        print(f"[2] {seq}: band-edge scale k with render scale {1e3 * res[True][0]:+.2f}e-3, "
              f"without {1e3 * res[False][0]:+.2f}e-3 ({res[True][1]} edges)")
        ok &= abs(res[True][0]) < 0.5e-3 and 2e-3 < res[False][0] < 4e-3
    if not ok:
        raise SystemExit("check_render_scale: FAIL")
    print("check_render_scale: PASS")


if __name__ == "__main__":
    main()
