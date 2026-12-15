"""Ground truth for a rendered frame: where the payload's ring centre lands in the image.

Uses sim2real's own projection (s2r.eval.field.camera_pose / project: PBRT LookAt + the calibrated
K and distortion), the same model its payload scoring uses, so truth and renders agree by
construction.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from paths import intrinsics_file  # noqa: E402
from s2r.eval.field import camera_pose, project  # noqa: E402  (sim2real engine, pip -e)

_cal = json.loads(intrinsics_file().read_text())
K = np.array(_cal["camera_matrix"], float)
DIST = np.array(_cal["dist_coeffs"], float).ravel()
W, H = 1280, 800


def ring_centre_px(camera_from, camera_up, payload_at, ring_z, camera_to=None):
    """Ring centre (distorted px) and whether it is inside the image, for a camera at camera_from
    (x, y, z) looking at camera_to (default: straight down, the point below it) with image-up
    direction camera_up; payload at payload_at (x, y) with its rings ring_z above the soil."""
    frm = np.asarray(camera_from, float)
    to = [frm[0], frm[1], 0.0] if camera_to is None else np.asarray(camera_to, float)
    R, t = camera_pose(frm, to, camera_up)
    uv, ok = project([[payload_at[0], payload_at[1], ring_z]], R, t, K, DIST, size=(W, H), margin=0)
    return uv[0], bool(ok[0])


def from_pose_json(pose: dict):
    """Truth for a frame written by s2r.renderPayloadPoses (pose.json). Uses camera_to_m, so a tilted
    camera (cam_roll_deg / cam_pitch_deg) is scored correctly; for the nadir poses written before
    tilt support camera_to_m is the point straight below, the same as the old default."""
    return ring_centre_px(pose["camera_from_m"], pose["camera_up"], pose["payload_at_m"],
                          pose["ring_z_m"] + pose["lift_m"], pose.get("camera_to_m"))
