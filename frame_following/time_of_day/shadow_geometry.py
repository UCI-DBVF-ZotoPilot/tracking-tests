"""Where the drone's own shadow falls, per frame and time of day (geometry only, no rendering).

For each trajectory row and each sun position, the airframe's centre (s2r.scene.drone body frame,
~7.5 cm above the camera) is projected along the sun direction onto the ground plane (z = 0.03 m,
grass top approx.) and onto the payload's ring plane. The camera model is the calibrated pinhole
(K from sim2real/assets/camera/calibration/combined/intrinsics.json; distortion ignored: this only
decides "in view / how far from the payload"). The camera pose uses s2r.scene.drone.body_to_world,
which equals s2r.renderPayloadPoses' cameraPose.

usage: python shadow_geometry.py <trajectory.csv> <sun.json> <out.json> [--at 30.48 0]
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

SIM = Path(__file__).resolve().parents[3] / "sim2real"
sys.path.insert(0, str(SIM / "python"))
from s2r.scene.drone import body_to_world  # noqa: E402

K = np.array(json.loads((SIM / "assets/camera/calibration/combined/intrinsics.json").read_text())["camera_matrix"])
GEO = json.loads((SIM / "assets/payload/geometry.json").read_text())
Z_RING = GEO["ring_z_m"] + GEO["lift_on_grass_m"]
W, H = 1280, 800
DRONE_Z = 0.075                         # placeholder airframe centre above the camera (body z)
DRONE_HALF_SPAN = 0.35 + 0.127          # motor radius + prop radius: the shadow's half extent, m


def project(M, X):
    """World point -> pixel (u, v) for the camera M (columns right, forward=image up, -optical axis)."""
    p = M[:3, :3].T @ (np.asarray(X) - M[:3, 3])      # body coords: x right, y forward, z up
    zc = -p[2]                                        # depth along the optical axis
    if zc <= 0:
        return None
    u = K[0, 0] * p[0] / zc + K[0, 2]
    v = K[1, 1] * (-p[1]) / zc + K[1, 2]              # image v grows downward; forward = image up
    return u, v, zc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trajectory", type=Path)
    ap.add_argument("sun", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--at", type=float, nargs=2, default=(30.48, 0.0))
    a = ap.parse_args()
    rows = list(csv.DictReader(a.trajectory.open()))
    suns = json.loads(a.sun.read_text())
    res = []
    for s in suns:
        el, az = math.radians(s["sun_elevation_deg"]), math.radians(s["sun_azimuth_deg"])
        toward_sun = np.array([math.cos(el) * math.sin(az), math.cos(el) * math.cos(az), math.sin(el)])
        frames = []
        for r in rows:
            M = body_to_world(r, a.at)
            centre = M[:3, 3] + M[:3, 2] * DRONE_Z
            out = dict(frame=int(r["frame"]), height_m=float(r["height_m"]))
            for name, z in (("ground", 0.03), ("ring_plane", Z_RING)):
                t = (centre[2] - z) / toward_sun[2]
                X = centre - t * toward_sun                   # shadow centre on that plane
                pr = project(M, X)
                d_payload = float(np.hypot(X[0] - a.at[0], X[1] - a.at[1]))
                q = dict(xy_m=[round(float(X[0]), 3), round(float(X[1]), 3)], dist_to_payload_m=round(d_payload, 3))
                if pr:
                    u, v, zc = pr
                    rad_px = DRONE_HALF_SPAN * K[0, 0] / zc
                    q.update(u=round(u, 1), v=round(v, 1), radius_px=round(rad_px, 1),
                             in_view=bool(-rad_px < u < W + rad_px and -rad_px < v < H + rad_px),
                             centre_in_view=bool(0 <= u < W and 0 <= v < H))
                else:
                    q.update(in_view=False, centre_in_view=False)
                out[name] = q
            # does the shadow touch the payload (ring plane, payload radius ~0.15 m)?
            out["shadow_on_payload"] = bool(out["ring_plane"]["dist_to_payload_m"] < DRONE_HALF_SPAN + 0.15)
            frames.append(out)
        res.append(dict(local_time_edt=s["local_time_edt"], sun_elevation_deg=s["sun_elevation_deg"],
                        sun_azimuth_deg=s["sun_azimuth_deg"],
                        frames_shadow_in_view=sum(f["ground"]["in_view"] for f in frames),
                        frames_shadow_on_payload=sum(f["shadow_on_payload"] for f in frames),
                        min_shadow_dist_to_payload_m=min(f["ring_plane"]["dist_to_payload_m"] for f in frames),
                        frames=frames))
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(res, indent=1))
    print(f"{'time':>16} {'el':>6} {'az':>6}  shadow in view  on payload  closest to payload")
    for e in res:
        print(f"{e['local_time_edt']:>16} {e['sun_elevation_deg']:6.1f} {e['sun_azimuth_deg']:6.1f}  "
              f"{e['frames_shadow_in_view']:>8}/{len(rows):<5} {e['frames_shadow_on_payload']:>6}      "
              f"{e['min_shadow_dist_to_payload_m']:.2f} m")


if __name__ == "__main__":
    main()
