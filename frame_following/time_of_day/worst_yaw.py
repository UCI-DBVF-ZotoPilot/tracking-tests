"""Rotate a trajectory's heading to the worst case for the drone's own shadow: the constant heading offset
(searched every --step deg) that keeps the shadow in view on the most frames, ties broken by the smallest
image distance between shadow and payload. The trajectory's own yaw wander (and tilt) is kept.

usage: python worst_yaw.py <trajectory.csv> <sun.json> <outdir> [--step 10]
Writes <outdir>/<stem>_worstyaw_HHMM.csv per sun entry and <outdir>/worst_yaw.json (offset, frames in view).
"""
import argparse, csv, json, math, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from shadow_geometry import DRONE_HALF_SPAN, DRONE_Z, K, W, H, project  # noqa: E402
from s2r.scene.drone import body_to_world  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("trajectory", type=Path); ap.add_argument("sun", type=Path); ap.add_argument("outdir", type=Path)
ap.add_argument("--at", type=float, nargs=2, default=(30.48, 0.0)); ap.add_argument("--step", type=float, default=10.0)
a = ap.parse_args()
rows = list(csv.DictReader(a.trajectory.open()))
a.outdir.mkdir(parents=True, exist_ok=True)
summary = []


def score(rows_, toward):
    n, dmin = 0, 1e9
    for r in rows_:
        M = body_to_world(r, a.at)
        c = M[:3, 3] + M[:3, 2] * DRONE_Z
        X = c - (c[2] - 0.03) / toward[2] * toward
        p = project(M, X); q = project(M, [a.at[0], a.at[1], 0.4])
        if p is None:
            continue
        rad = DRONE_HALF_SPAN * K[0, 0] / p[2]
        if -rad < p[0] < W + rad and -rad < p[1] < H + rad:
            n += 1
            dmin = min(dmin, math.hypot(p[0] - q[0], p[1] - q[1]) - rad)
    return n, dmin


for s in json.loads(a.sun.read_text()):
    el, az = math.radians(s["sun_elevation_deg"]), math.radians(s["sun_azimuth_deg"])
    toward = np.array([math.cos(el) * math.sin(az), math.cos(el) * math.cos(az), math.sin(el)])
    best = None
    for off in np.arange(0, 360, a.step):
        rr = [dict(r, cam_yaw_deg=str((float(r["cam_yaw_deg"]) + off) % 360)) for r in rows]
        n, d = score(rr, toward)
        if best is None or (n, -d) > (best[1], -best[2]):
            best = (float(off), n, d)
    hm = s["local_time_edt"][-5:].replace(":", "")
    out = a.outdir / f"{a.trajectory.stem}_worstyaw_{hm}.csv"
    with out.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader()
        for r in rows:
            w.writerow(dict(r, cam_yaw_deg=f"{(float(r['cam_yaw_deg']) + best[0]) % 360:.4f}"))
    summary.append(dict(local_time_edt=s["local_time_edt"], yaw_offset_deg=best[0], frames_shadow_in_view=best[1],
                        frames=len(rows), min_gap_shadow_edge_to_payload_px=None if best[1] == 0 else round(best[2], 1)))
    print(s["local_time_edt"][-5:], f"offset {best[0]:5.0f} deg: shadow in view {best[1]}/{len(rows)}",
          "" if best[1] == 0 else f"closest shadow edge to payload centre {best[2]:.0f} px")
(a.outdir / "worst_yaw.json").write_text(json.dumps(summary, indent=1))
