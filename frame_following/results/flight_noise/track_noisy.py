"""Track a rendered flight-noise sequence with payload_vision's shipped Tracker, ring labelling off and on,
and report lock loss / re-acquisition against truth (CPU only).

    <sim2real>/.venv/Scripts/python.exe results/flight_noise/track_noisy.py renders/<seq> [--tag NAME]

Truth: truth.from_pose_json (tilted camera via camera_to_m; optics_image_scale from pose.json). Per frame
also: is the ring centre in the image, and is the whole outer ring (code_out edge, r 0.148 m) in it.
Runs:
  * ``off``: Tracker(DetectorConfig()) as shipped, scored on Detection.centre.
  * ``on``:  Tracker(DetectorConfig(label_rings=True), camera=calibrated model), scored on centre_labelled
    (centre is also recorded for the same detections).
Writes results/flight_noise/<tag>_frames.csv and <tag>_summary.json (tag defaults to the folder name).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
FF = HERE.parents[1]
sys.path.insert(0, str(FF))
import truth  # noqa: E402
from payload_vision import CameraModel, DetectorConfig, Tracker, decode_id  # noqa: E402
from s2r.eval.field import camera_pose, project  # noqa: E402

BAD_PX = 10.0
OUTER_R, OUTER_Z = 0.148, 0.4283          # code_out edge: plan radius, height above the bottom face (mesh)


def outer_ring_in_view(pose) -> bool:
    frm = np.asarray(pose["camera_from_m"], float)
    to = pose.get("camera_to_m", [frm[0], frm[1], 0.0])
    R, t = camera_pose(frm, to, pose["camera_up"])
    a = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    x0, y0 = pose["payload_at_m"]
    pts = np.c_[x0 + OUTER_R * np.cos(a), y0 + OUTER_R * np.sin(a), np.full_like(a, OUTER_Z + pose["lift_m"])]
    _, ok = project(pts, R, t, truth.K, truth.DIST, size=(truth.W, truth.H), margin=0)
    return bool(np.all(ok))


def segments(flags):
    """[(start, end_inclusive, value)] runs of a boolean list."""
    out, s = [], 0
    for i in range(1, len(flags) + 1):
        if i == len(flags) or flags[i] != flags[s]:
            out.append((s, i - 1, bool(flags[s])))
            s = i
    return out


def stats(v):
    v = [x for x in v if x is not None]
    if not v:
        return dict(n=0)
    a = np.asarray(v, float)
    return dict(n=len(a), med=round(float(np.median(a)), 3), p95=round(float(np.percentile(a, 95)), 3),
                max=round(float(a.max()), 3))


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("sequence", type=Path)
    ap.add_argument("--tag", default=None)
    ap.add_argument("--k", type=int, default=7)
    ap.add_argument("--window", default="258:353", help="frames of interest, inclusive (out-of-view stretch)")
    args = ap.parse_args()
    seq = args.sequence.resolve()
    tag = args.tag or seq.name
    fdirs = sorted(p for p in seq.glob("f[0-9][0-9][0-9][0-9]") if (p / "3_mjpeg.png").is_file())
    poses = [json.loads((p / "pose.json").read_text()) for p in fdirs]
    imgs = [cv2.imread(str(p / "3_mjpeg.png"), cv2.IMREAD_GRAYSCALE) for p in fdirs]
    truths = [truth.from_pose_json(p) for p in poses]
    ring_in = [outer_ring_in_view(p) for p in poses]
    print(f"{seq.name}: {len(fdirs)} frames; optics_image_scale "
          f"{sorted({truth.render_image_scale(p) for p in poses})}")

    cam = CameraModel(truth.K, truth.DIST)
    runs = {"off": Tracker(DetectorConfig()),
            "on": Tracker(replace(DetectorConfig(), label_rings=True), camera=cam)}
    rows = []
    summary = dict(sequence=seq.name, frames=len(fdirs),
                   frame_numbers=[int(p["frame"]) for p in poses],
                   centre_in_view=sum(ok for _, ok in truths), outer_ring_in_view=sum(ring_in),
                   view_segments=[(int(poses[a]["frame"]), int(poses[b]["frame"]), v)
                                  for a, b, v in segments([ok for _, ok in truths])],
                   runs={})
    w0, w1 = (int(x) for x in args.window.split(":"))
    for rn, trk in runs.items():
        found, err, err_c, methods, modes, ks, ms = [], [], [], [], [], [], []
        for img, pose, (tr, ok), rin in zip(imgs, poses, truths, ring_in):
            t0 = time.perf_counter()
            d = trk.update(img)
            dt = (time.perf_counter() - t0) * 1e3
            row = dict(run=rn, frame=int(pose["frame"]), height_m=round(pose["height_m"], 3),
                       roll=pose.get("cam_roll_deg", 0), pitch=pose.get("cam_pitch_deg", 0),
                       centre_in_view=ok, outer_ring_in_view=rin, truth_x=round(float(tr[0]), 2),
                       truth_y=round(float(tr[1]), 2), found=d is not None, mode=trk.last_mode,
                       ms=round(dt, 1), err_px="", err_centre_px="", method="", k="")
            e = ec = None
            if d is not None:
                ec = math.dist(d.centre, tr)
                c = d.centre_labelled if (rn == "on" and d.centre_labelled is not None) else d.centre
                e = math.dist(c, tr)
                row.update(err_px=round(e, 3), err_centre_px=round(ec, 3),
                           method=d.centre_labelled_method if rn == "on" else "")
                r = decode_id(img, d)
                row["k"] = r.k if r.accepted else ""
            rows.append(row)
            found.append(d is not None)
            err.append(e)
            err_c.append(ec)
            methods.append(row["method"])
            modes.append(trk.last_mode)
            ks.append(row["k"])
            ms.append(dt)
        fr = [r for r in rows if r["run"] == rn]
        segs = [(fr[a]["frame"], fr[b]["frame"], v) for a, b, v in segments(found)]
        losses = [dict(lost_at=fr[i]["frame"], last_found=fr[i - 1]["frame"],
                       centre_in_view=fr[i]["centre_in_view"], outer_ring_in_view=fr[i]["outer_ring_in_view"],
                       prev_outer_ring_in_view=fr[i - 1]["outer_ring_in_view"])
                  for i in range(1, len(fr)) if found[i - 1] and not found[i]]
        reacq = [dict(found_at=fr[i]["frame"], mode=fr[i]["mode"], err_px=fr[i]["err_px"],
                      outer_ring_in_view=fr[i]["outer_ring_in_view"],
                      first_ring_visible_frame_before=next(
                          (fr[j]["frame"] for j in range(i, -1, -1)
                           if fr[j]["outer_ring_in_view"] and (j == 0 or not fr[j - 1]["outer_ring_in_view"])), None))
                 for i in range(1, len(fr)) if not found[i - 1] and found[i]]
        good = [x for x in err if x is not None and x <= BAD_PX]

        def part(sel):
            idx = [i for i, r in enumerate(fr) if sel(r)]
            return dict(frames=len(idx), found=sum(found[i] for i in idx),
                        wrong=sum(1 for i in idx if err[i] is not None and err[i] > BAD_PX),
                        err=stats([err[i] for i in idx if err[i] is not None and err[i] <= BAD_PX]),
                        err_centre=stats([err_c[i] for i in idx if err_c[i] is not None and err_c[i] <= BAD_PX]))

        summary["runs"][rn] = dict(
            found=sum(found), wrong=sum(1 for x in err if x is not None and x > BAD_PX),
            err=stats(good), modes={m: modes.count(m) for m in sorted(set(modes))},
            methods={m: methods.count(m) for m in sorted(set(methods)) if m},
            ms_median=round(float(np.median(ms)), 2), ms_max=round(float(np.max(ms)), 2),
            id_accepted=sum(1 for k in ks if k != ""), id_wrong=sum(1 for k in ks if k not in ("", args.k)),
            found_segments=segs, losses=losses, reacquisitions=reacq,
            before_window=part(lambda r: r["frame"] < w0),
            window=part(lambda r: w0 <= r["frame"] <= w1),
            after_window=part(lambda r: r["frame"] > w1),
            ring_fully_in_view=part(lambda r: r["outer_ring_in_view"]),
            ring_cut=part(lambda r: not r["outer_ring_in_view"] and r["centre_in_view"]),
            centre_out_of_view=part(lambda r: not r["centre_in_view"]),
        )
        s = summary["runs"][rn]
        print(f"[{rn}] found {s['found']}/{len(fr)}, wrong {s['wrong']}, err {s['err']}, modes {s['modes']}, "
              f"methods {s['methods']}, ID accepted {s['id_accepted']} wrong {s['id_wrong']}")
        print(f"   segments {segs}")
        print(f"   losses {losses}")
        print(f"   reacquisitions {reacq}")

    out_csv = HERE / f"{tag}_frames.csv"
    with out_csv.open("w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    (HERE / f"{tag}_summary.json").write_text(json.dumps(summary, indent=1))
    print("wrote", out_csv.name, f"{tag}_summary.json")


if __name__ == "__main__":
    main()
