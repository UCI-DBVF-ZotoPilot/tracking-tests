"""Hover poses that put the drone's shadow centre on the payload's ring plane (worst case for an approach),
for every sun position where the payload is then still in the 1280x800 frame (sun elevation > ~50 deg in April).
Payload placed on the image diagonal (32 deg from image x), level camera. usage: python shadow_on_payload.py <sun.json> <outdir>
"""
import csv, json, math, sys
from pathlib import Path
sun, outdir = json.loads(Path(sys.argv[1]).read_text()), Path(sys.argv[2]); outdir.mkdir(parents=True, exist_ok=True)
Z_RING = 0.405 + 0.03; HALF_DIAG = math.degrees(math.atan(math.hypot(640, 400) / 914.6))
for s in sun:
    el, az = s["sun_elevation_deg"], s["sun_azimuth_deg"]
    if 90 - el > HALF_DIAG - 4:          # payload would be outside (or cut by) the frame when shadowed
        continue
    rows = []
    for k, h in enumerate([2.0, 3.0, 5.0, 7.0, 10.0]):
        off = (h + 0.075 - Z_RING) / math.tan(math.radians(el))
        dx, dy = off * math.sin(math.radians(az)), off * math.cos(math.radians(az))
        yaw = (math.degrees(math.atan2(400, 640)) - math.degrees(math.atan2(-dy, -dx))) % 360
        rows.append(dict(frame=k, t_s=k * 0.01, cam_dx_m=round(dx, 4), cam_dy_m=round(dy, 4), height_m=h, cam_yaw_deg=round(yaw, 3)))
    hm = s["local_time_edt"][-5:].replace(":", "")
    with (outdir / f"shadow_on_payload_{hm}.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    print(hm, f"el {el:.1f}: payload {90 - el:.1f} deg off nadir when shadowed")
