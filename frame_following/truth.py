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


# The twin's optics stage magnified renders made before sim2real ab9e40d (2026-12-14) about the image
# centre: ISETCam sized the optical image at the image distance f d/(d - f) for the central scene depth d
# (1 m on the mono camera stage) with f = 914.7 px, against the render's focal length 914.513 px.
LEGACY_F_OPTICS_PX = 914.7
RENDER_F_PX = 914.5130167122192           # Krender of sim2real's 1280x800 distortion map
PIXEL_M = 3e-6


def render_image_scale(pose: dict) -> float:
    """Magnification of the rendered image about its centre relative to the calibrated camera model:
    pose.json's optics_image_scale (written since the fix: 1), 1 for DryRun poses (planned for the
    fixed renderer), else the legacy value: 1.002957 on the mono camera stage."""
    if "optics_image_scale" in pose:
        return float(pose["optics_image_scale"])
    if pose.get("dry_run"):
        return 1.0
    f = LEGACY_F_OPTICS_PX * PIXEL_M
    # mono_camera_stage was not written before 2026-12-12 but was already renderPayloadPoses' default:
    # descent_A7 (no field) shows the same +3.0e-3 scale as the mono-flagged descent100_full
    d = 1.0 if pose.get("mono_camera_stage", True) else pose["height_m"] - pose["ring_z_m"] - pose["lift_m"]
    return LEGACY_F_OPTICS_PX / RENDER_F_PX / (1.0 - f / d)   # non-mono: depth map ~ the ring plane


def to_render_px(uv, pose: dict):
    """Model pixel coordinates (distorted) -> where the render shows them (scaled about the centre)."""
    c0 = np.array([(W - 1) / 2, (H - 1) / 2])
    return c0 + render_image_scale(pose) * (np.asarray(uv, float) - c0)


def from_pose_json(pose: dict, render_scale: bool = True):
    """Truth for a frame written by s2r.renderPayloadPoses (pose.json). Uses camera_to_m, so a tilted
    camera (cam_roll_deg / cam_pitch_deg) is scored correctly; for the nadir poses written before
    tilt support camera_to_m is the point straight below, the same as the old default.
    render_scale (default): where the render shows it (to_render_px); False: the camera model alone."""
    uv, ok = ring_centre_px(pose["camera_from_m"], pose["camera_up"], pose["payload_at_m"],
                            pose["ring_z_m"] + pose["lift_m"], pose.get("camera_to_m"))
    return (to_render_px(uv, pose) if render_scale else uv), ok
