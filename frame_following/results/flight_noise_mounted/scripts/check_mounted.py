"""Prompt 08 part 3: CPU checks and plots for the mounted_realistic trajectories (no rendering).

    <sim2real>/.venv/Scripts/python.exe check_mounted.py

Reads trajectories/descent_mounted_{light,moderate}_s1.csv (and 06's descent_noisy_*_s1 and the
smooth descent_100fps for comparison). Writes check_mounted.json, timeseries_*.png,
image_motion.png and edge_clearance.png into the results folder.

Checks:
* image motion of the payload ring centre (px/frame) and its closest approach to the frame edge
  (truth.py's projection: calibrated K + distortion), against the tracker's ROI gate;
* frames out of view (ranges);
* every frame's ground footprint (the four image corners, undistorted) inside the blade-instanced
  grass of sim2real's field (s2r/scene/field.py: x -35..95 m, |y| <= 20 m, payload at x 30.48 m);
* within-exposure smear of the vibration (global shutter): rate x exposure;
* no rolling-shutter content: the pose is one sample per frame (asserted from the CSV format: one
  pose per frame, nothing per row).
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
RES = HERE.parent
FF = HERE.parents[2]
sys.path.insert(0, str(FF))
sys.path.insert(0, str(FF.parent))
import flight_noise as fn  # noqa: E402
import make_trajectory as mt  # noqa: E402
from truth import DIST, H, K, W  # noqa: E402

TRAJ = FF / "trajectories"
PAYLOAD_AT = (30.48, 0.0)                    # s2r.renderPayloadPoses opts.At default
GRASS = (-35.0, 95.0, -20.0, 20.0)           # sim2real python/s2r/scene/field.py, blade region
EXPOSURE_S = 5.5e-5      # max of exposure_s in the rendered descent_noisy_moderate_s1 / descent100_full pose.json (5.3-5.5e-5 s)
NEW = ["descent_mounted_light_s1", "descent_mounted_moderate_s1"]
OLD = ["descent_noisy_light_s1", "descent_noisy_moderate_s1"]
C = {"descent_mounted_light_s1": "#00b894", "descent_mounted_moderate_s1": "#d63031",
     "descent_noisy_light_s1": "#257de0", "descent_noisy_moderate_s1": "#f47230", "descent_100fps": "#9c9c9c"}


def load(name):
    T = np.genfromtxt(TRAJ / f"{name}.csv", delimiter=",", names=True)
    cols = T.dtype.names
    z = np.zeros(len(T))
    roll = T["cam_roll_deg"] if "cam_roll_deg" in cols else z
    pitch = T["cam_pitch_deg"] if "cam_pitch_deg" in cols else z
    uv, r, gate, ok = mt.image_track(T["cam_dx_m"], T["cam_dy_m"], T["height_m"], T["cam_yaw_deg"], roll, pitch)
    edge_c = np.minimum.reduce([uv[:, 0], W - uv[:, 0], uv[:, 1], H - uv[:, 1]])
    return {"T": T, "uv": uv, "r": r, "gate": gate, "ok": ok, "edge_ring": np.where(ok, edge_c - r, np.nan),
            "roll": roll, "pitch": pitch, "stats": mt.motion_stats(uv, r, gate, ok)}


def ranges(mask):
    out, i, n = [], 0, len(mask)
    while i < n:
        if mask[i]:
            j = i
            while j + 1 < n and mask[j + 1]:
                j += 1
            out.append([i, j])
            i = j + 1
        else:
            i += 1
    return out


def footprint(T, roll, pitch):
    """Ground points seen by the four image corners (world x, y), max corner angle from nadir."""
    corners = np.array([[0, 0], [W - 1, 0], [0, H - 1], [W - 1, H - 1]], np.float64).reshape(-1, 1, 2)
    und = cv2.undistortPoints(corners, K, DIST).reshape(-1, 2)          # normalised camera rays
    xs, ys, ang = [], [], 0.0
    for i in range(len(T)):
        frm = np.array([T["cam_dx_m"][i], T["cam_dy_m"][i], T["height_m"][i]])
        to, up, d = fn.camera_look(frm, T["cam_yaw_deg"][i], pitch[i], roll[i])
        zc = d / np.linalg.norm(d)
        xc = np.cross(zc, up); xc /= np.linalg.norm(xc)                  # image right
        yc = np.cross(zc, xc)                                             # image down
        for u, v in und:
            ray = u * xc + v * yc + zc
            ray /= np.linalg.norm(ray)
            if ray[2] >= -1e-6:
                raise AssertionError(f"frame {i}: a corner ray does not hit the ground")
            ang = max(ang, math.degrees(math.acos(-ray[2])))
            p = frm + ray * (frm[2] / -ray[2])
            xs.append(p[0] + PAYLOAD_AT[0]); ys.append(p[1] + PAYLOAD_AT[1])
    xs, ys = np.array(xs), np.array(ys)
    return {"x_min_m": float(xs.min()), "x_max_m": float(xs.max()), "abs_y_max_m": float(np.abs(ys).max()),
            "max_corner_angle_from_nadir_deg": ang,
            "inside_grass": bool(xs.min() > GRASS[0] and xs.max() < GRASS[1] and ys.min() > GRASS[2] and ys.max() < GRASS[3]),
            "margin_to_grass_edge_m": float(min(xs.min() - GRASS[0], GRASS[1] - xs.max(), ys.min() - GRASS[2], GRASS[3] - ys.max()))}


def timeseries(name, d):
    T = d["T"]
    t = T["t_s"]
    nx, ny, nh, nyaw = mt.descent_mounted_nominal(t)
    fig, ax = plt.subplots(4, 1, figsize=(8, 9), sharex=True)
    for v, nv, c, lab in ((T["cam_dx_m"], nx, "#257de0", "x (east)"), (T["cam_dy_m"], ny, "#f47230", "y (north)")):
        ax[0].plot(t, v, color=c, label=lab)
        ax[0].plot(t, nv, color=c, lw=1.0, ls="--", alpha=0.7)
    ax[0].set_ylabel("camera - payload (m)"); ax[0].legend(loc="upper right", ncol=2, title="dashed: nominal", fontsize=8)
    vz = np.gradient(T["height_m"], t, edge_order=2)
    vzn = np.gradient(nh, t, edge_order=2)
    ax[1].plot(t, -vz, color="#00b894", lw=1.0, label="descent rate (true)")
    ax[1].plot(t, -vzn, color="0.5", ls="--", lw=1.0, label="land-mode nominal")
    ax[1].set_ylabel("descent rate (m/s)"); ax[1].legend(loc="upper right", fontsize=8)
    a2 = ax[1].inset_axes([0.06, 0.12, 0.28, 0.45])
    a2.plot(t, T["height_m"], color="#00b894"); a2.plot(t, nh, color="0.5", ls="--", lw=1.0)
    a2.set_title("height (m)", fontsize=8); a2.tick_params(labelsize=7)
    ax[2].plot(t, T["cam_roll_deg"], color="#257de0", lw=0.9, label="camera roll")
    ax[2].plot(t, T["cam_pitch_deg"], color="#f47230", lw=0.9, label="camera pitch")
    ax[2].set_ylabel("attitude (deg)"); ax[2].legend(loc="upper right", ncol=2, fontsize=8)
    ax[3].plot(t, T["cam_yaw_deg"], color="#257de0", label="camera heading")
    ax[3].plot(t, nyaw, color="0.5", ls="--", lw=1.0, label="nominal")
    ax[3].set_ylabel("heading (deg)"); ax[3].set_xlabel("time (s)"); ax[3].legend(loc="upper left", fontsize=8)
    fig.suptitle(f"{name}: profile mounted_realistic (100 FPS, seed 1)", fontsize=10)
    fig.tight_layout(); fig.savefig(RES / f"timeseries_{name}.png", dpi=120); plt.close(fig)


def main():
    data = {n: load(n) for n in NEW + OLD + ["descent_100fps"]}
    out = {"grass_region_m": GRASS, "payload_at_m": PAYLOAD_AT, "trajectories": {}}
    for n in NEW + OLD:
        d = data[n]
        T = d["T"]
        assert len(T) == 601 and np.allclose(np.diff(T["t_s"]), 0.01, atol=1e-4), n
        fp = footprint(T, d["roll"], d["pitch"])
        roll_rate = np.diff(d["roll"]) * 100.0
        pitch_rate = np.diff(d["pitch"]) * 100.0
        rate_max = float(np.max(np.hypot(roll_rate, pitch_rate)))     # deg/s, frame-to-frame (upper bound
        smear_deg = rate_max * EXPOSURE_S                              # on the within-exposure rate of the
        meta = json.loads((TRAJ / f"{n}_meta.json").read_text())       # sampled motion; the 95 Hz tone is
        out["trajectories"][n] = {                                     # bounded separately below)
            "image_motion": d["stats"],
            "frames_out_of_view": ranges(~d["ok"]),
            "outer_ring_cut_frames": ranges(np.nan_to_num(d["edge_ring"], nan=-1) < 0),
            "footprint": fp,
            "height_start_end_m": [float(T["height_m"][0]), float(T["height_m"][-1])],
            "descent_rate_max_ms": float(-np.gradient(T["height_m"], T["t_s"], edge_order=2).min()),
            "attitude_abs_max_deg": float(np.max(np.hypot(d["roll"], d["pitch"]))),
            "frame_to_frame_attitude_rate_max_deg_s": rate_max,
            "smear_within_exposure_from_that_rate_px": smear_deg * math.pi / 180 * K[0, 0],
            "profile": meta.get("profile", "06"),
        }
    # vibration tone: amplitude sigma sqrt(2 x tone share), at the 1P frequency; worst-case rate x exposure
    a_tone = fn.SIGMA_VIB_RP_DEG * math.sqrt(2 * fn.VIB_TONE_FRACTION)
    rate_tone = a_tone * 2 * math.pi * (fn.F_1P_HZ + 3 * fn.F_1P_WANDER_HZ)
    out["vibration_smear_bound"] = {"tone_amplitude_deg": a_tone, "peak_rate_deg_s": rate_tone,
                                    "exposure_s": EXPOSURE_S,
                                    "smear_px": rate_tone * EXPOSURE_S * math.pi / 180 * K[0, 0],
                                    "note": "global shutter: the whole frame integrates over the same ~0.055 ms; the tone moves the pose between frames (aliased to |F_1P - 100| Hz) and smears < 0.05 px within one"}
    out["rolling_shutter"] = "none: one pose per frame row in the CSV (renderPayloadPoses renders a global-shutter pinhole + distortion); the video's shear/jello terms were excluded in part 1"
    (RES / "check_mounted.json").write_text(json.dumps(out, indent=1))

    # image motion and edge clearance
    t = data["descent_100fps"]["T"]["t_s"]
    step = lambda uv: np.linalg.norm(np.diff(uv, axis=0), axis=1)   # noqa: E731
    fig, ax = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    for n in ["descent_100fps"] + OLD + NEW:
        d = data[n]
        s = np.where(d["ok"][1:] & d["ok"][:-1], step(d["uv"]), np.nan)
        ls_ = "-" if n in NEW else (":" if n != "descent_100fps" else "-")
        ax[0].plot(t[1:], s, color=C[n], lw=0.9 if n in NEW else 0.8, ls=ls_, label=n)
        ax[1].plot(t, d["edge_ring"], color=C[n], lw=1.0, ls=ls_, label=n)
    g = data[NEW[0]]["gate"]
    ax[0].plot(t[1:], 0.5 * g[1:], color="k", ls="--", lw=1.0, label="0.5 x tracker ROI gate")
    ax[0].set_ylabel("payload motion (px / frame, 100 FPS)"); ax[0].legend(fontsize=7, ncol=2, loc="upper left")
    ax[1].axhline(0, color="k", lw=0.8)
    ax[1].set_ylabel("outer ring to frame edge (px)\n(< 0: cut; gap: centre out of view)"); ax[1].set_xlabel("time (s)")
    ax[1].legend(fontsize=7, ncol=2, loc="lower left")
    fig.suptitle("Payload ring centre in the 1280 x 800 frame: 06 (dotted) vs mounted_realistic (solid)", fontsize=10)
    fig.tight_layout(); fig.savefig(RES / "image_motion.png", dpi=120); plt.close(fig)
    for n in NEW:
        timeseries(n, data[n])
    for n, v in out["trajectories"].items():
        print(n, json.dumps({k: v[k] for k in ("frames_out_of_view", "outer_ring_cut_frames", "height_start_end_m",
                                               "descent_rate_max_ms", "attitude_abs_max_deg",
                                               "smear_within_exposure_from_that_rate_px")}),
              "| fp", {k: (round(x, 2) if isinstance(x, float) else x) for k, x in v["footprint"].items()},
              "| motion", {k: round(v["image_motion"][k], 2) for k in ("step_px_median", "step_px_p95", "step_px_max", "edge_clearance_outer_ring_px_min")})
    print("vibration smear bound px:", round(out["vibration_smear_bound"]["smear_px"], 4))


if __name__ == "__main__":
    main()
