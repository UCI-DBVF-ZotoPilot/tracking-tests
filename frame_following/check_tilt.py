"""CPU checks for tilted-camera support (prompt 06, part 3). No rendering.

    <sim2real>/.venv/Scripts/python.exe frame_following/check_tilt.py [--dryrun DIR] [--dryrun-tilt DIR]

1. Zero tilt, truth: for every pose.json of the rendered 601-frame descent (written before tilt
   support, no camera_attitude fields), truth.from_pose_json equals the old nadir formula bit for bit.
2. Analytic projection with tilt (no distortion): a ground point on the tilted optical axis lands on
   the principal point; nose-up pitch puts the nadir point below the centre; roll right puts it to
   the right; a point at angle a from the axis along image x lands at cx + fx tan(a).
3. --dryrun DIR: pose.json files written by s2r.renderPayloadPoses(..., 'DryRun', true) for
   descent_100fps.csv: the pose fields equal the rendered descent's pose.json text exactly.
4. --dryrun-tilt DIR: DryRun of a tilted CSV: MATLAB's camera_to_m / camera_up equal
   flight_noise.camera_look to 1e-9, and truth from pose.json equals the generator's projection.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from flight_noise import camera_look  # noqa: E402
from s2r.eval.field import camera_pose, project  # noqa: E402
from truth import DIST, K, from_pose_json, ring_centre_px  # noqa: E402

RENDERED = HERE / "renders" / "descent100_full"
POSE_FIELDS = ("frame", "t_s", "camera_from_m", "camera_to_m", "camera_up", "cam_yaw_deg", "height_m",
               "payload_at_m", "payload_yaw_deg", "lift_m", "ring_z_m", "rings", "floor")


def old_truth(p):
    """truth.from_pose_json as it was before tilt support (camera looks at the point below it)."""
    frm = np.asarray(p["camera_from_m"], float)
    R, t = camera_pose(frm, [frm[0], frm[1], 0.0], p["camera_up"])
    uv, ok = project([[p["payload_at_m"][0], p["payload_at_m"][1], p["ring_z_m"] + p["lift_m"]]], R, t, K, DIST,
                     size=(1280, 800), margin=0)
    return uv[0], bool(ok[0])


def check_zero_tilt_truth():
    files = sorted(RENDERED.glob("f*/pose.json"))
    assert len(files) == 601, len(files)
    for f in files:
        p = json.loads(f.read_text())
        a, b = from_pose_json(p, render_scale=False), old_truth(p)     # geometry; the render's 0.3 %
        assert a[1] == b[1] and np.array_equal(a[0], b[0]), f            # magnification is truth.py's
    print(f"[1] zero tilt: truth identical (bitwise) to the nadir formula on {len(files)} rendered poses")


def check_analytic():
    K0 = K.copy()
    cx, cy, fx = K0[0, 2], K0[1, 2], K0[0, 0]
    h = 8.0
    frm = np.array([3.0, -2.0, h])
    for yaw, pitch, roll in ((0, 10, 0), (0, 0, 10), (37, -7, 4), (200, 12, -9)):
        to, up, d = camera_look(frm, yaw, pitch, roll)
        g = frm + d * (h / -d[2])                       # optical axis meets the ground
        R, t = camera_pose(frm, to, up)
        uv, _ = project([g], R, t, K0, np.zeros(5), margin=0)
        assert np.allclose(uv[0], [cx, cy], atol=1e-6), (yaw, pitch, roll, uv)
        assert abs(np.dot(up, d)) < 1e-12 and abs(np.linalg.norm(d) - 1) < 1e-12
    # nose up (pitch +) at yaw 0: the belly, and the camera, turn forward (+y), so the point below the
    # drone lies behind the axis, i.e. towards image-down: v = cy + fy tan(10 deg)
    to, up, d = camera_look(frm, 0, 10, 0)
    assert d[1] > 0
    R, t = camera_pose(frm, to, up)
    uv, _ = project([[frm[0], frm[1], 0.0]], R, t, K0, np.zeros(5), margin=0)
    assert uv[0][1] > cy and abs(uv[0][0] - cx) < 1e-6
    assert abs((uv[0][1] - cy) - K0[1, 1] * math.tan(math.radians(10))) < 1e-6
    # right side down (roll +) at yaw 0 looks left (-x): the point below appears right of centre
    to, up, _ = camera_look(frm, 0, 0, 10)
    R, t = camera_pose(frm, to, up)
    uv, _ = project([[frm[0], frm[1], 0.0]], R, t, K0, np.zeros(5), margin=0)
    assert uv[0][0] > cx and abs(uv[0][0] - cx - fx * math.tan(math.radians(10))) < 1e-6
    # a ground point at angle a from the axis, along the image x (drone right) direction
    to, up, d = camera_look(frm, 30, 5, -6)
    R, t = camera_pose(frm, to, up)
    xcam = R[0]
    a = math.radians(12)
    ray = math.cos(a) * d + math.sin(a) * xcam
    pt = frm + ray * (h / -ray[2])
    uv, _ = project([pt], R, t, K0, np.zeros(5), margin=0)
    assert abs(uv[0][0] - (cx + fx * math.tan(a))) < 1e-6 and abs(uv[0][1] - cy) < 1e-6
    # zero tilt is the old nadir LookAt exactly
    for yaw in (0.0, 0.042, 25.0, 137.5):
        to, up, _ = camera_look(frm, yaw, 0.0, 0.0)
        assert np.array_equal(to, [frm[0], frm[1], 0.0]), to
        assert np.array_equal(up, [math.sin(math.radians(yaw)), math.cos(math.radians(yaw)), 0.0]), up
    print("[2] analytic: on-axis point -> principal point; pitch/roll directions; cx + fx tan(a); zero tilt == nadir")


def field_text(txt, key):
    """The raw JSON text of one top-level field (MATLAB jsonencode writes no spaces)."""
    m = re.search(r'"%s":(\[[^\]]*\]|"[^"]*"|[^,}]*)' % re.escape(key), txt)
    return m.group(1) if m else None


def check_dryrun_zero(d: Path):
    files = sorted(Path(d).glob("f*/pose.json"))
    assert len(files) == 601, len(files)
    for f in files:
        new, old = f.read_text(), (RENDERED / f.parent.name / "pose.json").read_text()
        for k in POSE_FIELDS:
            assert field_text(new, k) == field_text(old, k), (f, k, field_text(new, k), field_text(old, k))
        pn = json.loads(new)
        assert pn["cam_roll_deg"] == 0 and pn["cam_pitch_deg"] == 0 and pn.get("dry_run") is True
        a, b = from_pose_json(pn), from_pose_json(json.loads(old))
        assert np.array_equal(a[0], b[0])
    print(f"[3] DryRun zero tilt: {len(POSE_FIELDS)} pose fields byte-identical to the rendered pose.json, "
          f"truth identical, on {len(files)} frames")


def check_dryrun_tilt(d: Path):
    rows = list(csv.DictReader(open(Path(d) / "trajectory.csv")))
    worst = 0.0
    for r in rows:
        p = json.loads((Path(d) / f"f{int(r['frame']):04d}" / "pose.json").read_text())
        frm = np.array(p["camera_from_m"])
        to, up, _ = camera_look(frm, float(r["cam_yaw_deg"]), float(r["cam_pitch_deg"]), float(r["cam_roll_deg"]))
        worst = max(worst, np.abs(to - p["camera_to_m"]).max(), np.abs(up - p["camera_up"]).max())
        assert p["cam_roll_deg"] == float(r["cam_roll_deg"]) and p["cam_pitch_deg"] == float(r["cam_pitch_deg"])
        uv_json, _ = from_pose_json(p)
        uv_gen, _ = ring_centre_px(frm, up, p["payload_at_m"], p["ring_z_m"] + p["lift_m"], to)
        assert np.allclose(uv_json, uv_gen, atol=1e-6), (uv_json, uv_gen)
    assert worst < 1e-9, worst
    print(f"[4] DryRun tilt: MATLAB LookAt == flight_noise.camera_look (max diff {worst:.1e}) on {len(rows)} frames; "
          "truth from pose.json == generator projection")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dryrun", type=Path)
    ap.add_argument("--dryrun-tilt", type=Path)
    a = ap.parse_args()
    check_zero_tilt_truth()
    check_analytic()
    if a.dryrun:
        check_dryrun_zero(a.dryrun)
    if a.dryrun_tilt:
        check_dryrun_tilt(a.dryrun_tilt)
    print("all checks passed")


if __name__ == "__main__":
    main()
