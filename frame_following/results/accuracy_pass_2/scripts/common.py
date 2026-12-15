"""Shared helpers for accuracy pass 2: sequence loading, truth, and the payload's physical ring edges.

Edge table (plan radius r, height z above the payload's bottom face) comes from the payload meshes
(sim2real/assets/payload/meshes, funnel cone profile measured 2026-12-14 from payload_funnel_part2.ply
up-facing triangles; floor = outer casing top under the throat, z 0.3103). Truth (truth.py) is the
payload axis at ring_z_m (0.405) + lift.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
FF = HERE.parents[2]                       # tracking_tests/frame_following
sys.path.insert(0, str(FF))
sys.path.insert(0, str(FF.parent))
import truth  # noqa: E402
from s2r.eval.field import camera_pose  # noqa: E402

K, DIST, W, H = truth.K, truth.DIST, truth.W, truth.H
RENDERS = FF / "renders"
SEQUENCES = ("descent100_full", "descent_A7", "hover_A7", "descent100_A7_0p5s")

# physical edges: name -> (plan radius m, z m above the bottom face). Cone heights from the mesh.
EDGES = {
    "floor_in": (0.010, 0.3103), "floor_out": (0.025, 0.3103), "hole": (0.044, 0.385),
    "b1_in": (0.055, 0.3905), "b1_out": (0.075, 0.4000),
    "b2_in": (0.095, 0.4093), "b2_out": (0.125, 0.4234),
    "code_in": (0.130, 0.4260), "code_out": (0.148, 0.4283),
}


def load_sequence(name: str, stride: int = 1):
    seq = RENDERS / name
    fdirs = sorted(p for p in seq.glob("f[0-9][0-9][0-9][0-9]") if (p / "3_mjpeg.png").is_file())[::stride]
    poses = [json.loads((p / "pose.json").read_text()) for p in fdirs]
    return fdirs, poses


def read(fdir: Path, kind: str = "3_mjpeg.png") -> np.ndarray:
    return cv2.imread(str(fdir / kind), cv2.IMREAD_GRAYSCALE)


RENDER_SCALE = True     # apply truth.to_render_px (the legacy renders' 0.3 % optics magnification)


def cam(pose):
    frm = np.asarray(pose["camera_from_m"], float)
    to = pose.get("camera_to_m", [frm[0], frm[1], 0.0])
    return camera_pose(frm, to, pose["camera_up"])


def project_w(pts_w, pose):
    R, t = cam(pose)
    uv, _ = cv2.projectPoints(np.asarray(pts_w, float).reshape(-1, 3), cv2.Rodrigues(R)[0], t, K, DIST)
    uv = uv.reshape(-1, 2)
    return truth.to_render_px(uv, pose) if RENDER_SCALE else uv


def axis_px(pose, z):
    """Image of the payload axis at height z (m above the bottom face), distorted px."""
    px, py = pose["payload_at_m"]
    return project_w([[px, py, z + pose["lift_m"]]], pose)[0]


def truth_px(pose):
    return axis_px(pose, pose["ring_z_m"])


def edge_ellipse(pose, r, z, n=720):
    """Exact imaged contour of the circle (r, z): returns (centre of the fitted ellipse, a, b, the
    image of the circle's own centre)."""
    px, py = pose["payload_at_m"]
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    zz = z + pose["lift_m"]
    pts = np.c_[px + r * np.cos(th), py + r * np.sin(th), np.full(n, zz)]
    uv = project_w(pts, pose).astype(np.float32)
    (cx, cy), (A, B), _ = cv2.fitEllipse(uv)
    return np.array([cx, cy]), max(A, B) / 2, min(A, B) / 2, axis_px(pose, z)


def predicted_edges(pose):
    return {k: edge_ellipse(pose, r, z) for k, (r, z) in EDGES.items()}


def match_edge(e, pred):
    """Physical edge whose predicted semi-major is closest to ellipse e's (ratio distance)."""
    best = min(pred, key=lambda k: abs(np.log(e.a / pred[k][1])))
    return best, abs(np.log(e.a / pred[best][1]))


def band(h):
    for lo, hi in ((4, 10.1), (3, 4), (2.5, 3), (1.9, 2.5)):    # 10.1: the flight-noise descent starts at 10.05 m
        if lo <= h < hi:
            return f"{lo:g}-{hi:g}".replace("10.1", "10")
    return "other"


BANDS = ("4-10", "3-4", "2.5-3", "1.9-2.5")
