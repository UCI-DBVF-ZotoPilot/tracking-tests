"""Smoke check on real tilted renders (CPU): does every detected ring ellipse sit on its own physical edge's
projected ellipse? Separates a truth / camera-pose error from the cone parallax of the payload's edges.

    <sim2real>/.venv/Scripts/python.exe results/flight_noise/check_smoke_edges.py renders/<seq> [--png out.png]

For each frame: detect() (full frame, sub-pixel refit as shipped), match each ellipse to the nearest-size
physical edge (accuracy_pass_2 common.EDGES, mesh heights), print the detected - predicted centre offset and
size ratio; and the truth point vs Detection.centre. Optional --png: crops around truth with the predicted
edges (green), detected ellipses (red) and truth (cross).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "accuracy_pass_2" / "scripts"))
import common as C  # noqa: E402
from payload_vision import detect  # noqa: E402


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("sequence", type=Path)
    ap.add_argument("--png", type=Path, default=None)
    args = ap.parse_args()
    fdirs = sorted(p for p in args.sequence.resolve().glob("f[0-9][0-9][0-9][0-9]"))
    crops, worst = [], 0.0
    for fd in fdirs:
        pose = json.loads((fd / "pose.json").read_text())
        img = C.read(fd)
        d = detect(img)
        tr = C.truth_px(pose)
        pred = C.predicted_edges(pose)
        print(f"{fd.name}: h {pose['height_m']:.2f} m roll {pose.get('cam_roll_deg', 0):.1f} pitch "
              f"{pose.get('cam_pitch_deg', 0):.1f}; truth {tr.round(2)}; centre - truth "
              f"{np.round(np.subtract(d.centre, tr), 2)}; {len(d.ellipses)} ellipses")
        for e in d.ellipses:
            k, lr = C.match_edge(e, pred)
            off = np.array([e.cx, e.cy]) - pred[k][0]
            worst = max(worst, float(np.hypot(*off))) if lr < 0.05 else worst
            print(f"   {k:9s} a {e.a:7.2f} (pred {pred[k][1]:7.2f}, log ratio {lr:.3f})  centre - pred "
                  f"[{off[0]:+.2f} {off[1]:+.2f}]  edge centre vs truth [{pred[k][0][0] - tr[0]:+.2f} "
                  f"{pred[k][0][1] - tr[1]:+.2f}]")
        if args.png:
            o = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            for k, (c, a, b, _) in pred.items():
                if k in ("b1_in", "b1_out", "b2_in", "b2_out", "code_out"):
                    px, py = pose["payload_at_m"]
                    r, z = C.EDGES[k]
                    th = np.linspace(0, 2 * np.pi, 360)
                    uv = C.project_w(np.c_[px + r * np.cos(th), py + r * np.sin(th),
                                           np.full(360, z + pose["lift_m"])], pose)
                    cv2.polylines(o, [np.round(uv * 4).astype(np.int32)], True, (0, 200, 0), 1, cv2.LINE_AA, 2)
            for e in d.ellipses:
                cv2.ellipse(o, ((e.cx, e.cy), (2 * e.a, 2 * e.b), e.angle_deg), (0, 0, 255), 1, cv2.LINE_AA)
            cv2.drawMarker(o, tuple(int(round(v)) for v in tr), (255, 200, 0), cv2.MARKER_CROSS, 12, 1)
            half = int(max(e.a for e in d.ellipses) * 1.3)
            x, y = int(tr[0]), int(tr[1])
            crop = o[max(0, y - half):y + half, max(0, x - half):x + half]
            crops.append(cv2.resize(crop, (400, 400), interpolation=cv2.INTER_NEAREST))
    print(f"worst matched-edge centre offset: {worst:.2f} px")
    if args.png:
        cv2.imwrite(str(args.png), np.hstack(crops))
        print("wrote", args.png)


if __name__ == "__main__":
    main()
