"""Prompt 08 part 1: statistics of the reference video's camera motion (derived numbers only).

    <sim2real>/.venv/Scripts/python.exe -I analyse_video.py ../video_motion.csv ../video_analysis.json

Input: video_motion.csv from video_motion.py. Output: video_analysis.json and video_*.png in the
results folder. Phases were chosen by eye from a contact sheet and the motion series (kept under
_untrusted, never committed) and are listed in PHASES with what they show.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import motion_lib as M  # noqa: E402

# (name, first CSV frame, last CSV frame, what it shows, descent?)
PHASES = [
    ("ground_before_takeoff", 1, 21, "on the grass before take-off (static: the estimator's noise floor)", False),
    ("climb", 68, 120,"climbing after take-off (between the dropped-frame failures at 67 and 122)", False),
    ("hover_slow_climb", 254, 362, "near-hover, slow climb, person and kerb in view", False),
    ("descent_all", 446, 712, "descent from the second freeze to just before touchdown (includes a 0.5 s manoeuvre at 512-525)", True),
    ("descent_final", 527, 712, "final steady descent to touchdown (7.5 s)", True),
    ("descent_upper", 527, 642, "first 4.6 s of the final descent: higher up, where attitude (not translation / h) dominates the image motion; used for the attitude comparison", True),
]
FREEZE_MIN = 3


def main():
    src, out_json = Path(sys.argv[1]), Path(sys.argv[2])
    tool = sys.argv[3] if len(sys.argv) > 3 else "unknown"
    res_dir = out_json.parent
    d = M.load_csv(src)
    lab = M.classify(d)
    fr = d["frame"].astype(int)
    fs = M.FPS_VIDEO

    # frame structure
    runs, s = [], 0
    for i in range(1, len(lab) + 1):
        if i == len(lab) or lab[i] != lab[s]:
            runs.append((lab[s], int(fr[s]), int(fr[i - 1])))
            s = i
    single_dup = [r[1] for r in runs if r[0] == "dup" and r[1] == r[2]]
    freezes = [r for r in runs if r[0] == "dup" and r[2] - r[1] + 1 >= FREEZE_MIN]
    ok = lab == "ok"

    # rolling shutter (recorded and excluded)
    t_mag = np.hypot(d["tx_px"], d["ty_px"])
    rs_mag = np.hypot(d["rs_vx_px"], d["rs_vy_px"])
    mv = ok & (t_mag > 1.0)
    # readout fraction: shear velocity vs the frame's translation (a rolling shutter reading rows over
    # a fraction r of the frame time shows v = r * t); x and y fitted together
    tt = np.r_[d["tx_px"][mv], d["ty_px"][mv]]
    vv = np.r_[d["rs_vx_px"][mv], d["rs_vy_px"][mv]]
    slope = float(np.dot(tt, vv) / np.dot(tt, tt))
    corr = float(np.corrcoef(tt, vv)[0, 1])
    d_joint_sim = np.hypot(d["tx_px"] - d["sim_tx_px"], d["ty_px"] - d["sim_ty_px"])
    rs = {
        "model": "x' = a x - b y + tx + vx * yn, y' = b x + a y + ty + vy * yn, yn = (y - cy) / H (row time); (vx, vy) excluded",
        "frames_used": int(mv.sum()),
        "shear_px_full_height_median": float(np.median(rs_mag[mv])),
        "shear_px_full_height_p95": float(np.percentile(rs_mag[mv], 95)),
        "global_translation_px_median": float(np.median(t_mag[mv])),
        "rs_displacement_share_of_motion_rms": float(np.sqrt(np.mean((rs_mag[mv] / 2) ** 2)) / np.sqrt(np.mean(t_mag[mv] ** 2))),
        "rs_vs_translation_slope": slope,
        "rs_vs_translation_corr": corr,
        "readout_fraction_estimate": abs(slope),
        "plain_similarity_bias_px_median": float(np.median(d_joint_sim[mv])),
        "plain_similarity_bias_share_of_translation_rms": float(np.sqrt(np.mean(d_joint_sim[mv] ** 2)) / np.sqrt(np.mean(t_mag[mv] ** 2))),
        "jello_rowband_rms_px_median": float(np.nanmedian(d["jello_px"][mv])),
        "jello_rowband_rms_px_p95": float(np.nanpercentile(d["jello_px"][mv], 95)),
        "jello_on_ground_static_px_median": float(np.nanmedian(d["jello_px"][1:20])),
        "jello_upper_bound_vibration_deg_at_assumed_fx": float(np.degrees(np.nanmedian(d["jello_px"][mv]) / M.FX_VIDEO)),
        "note": ("The shear/stretch terms are as large as the frame's translation (median 10 px over the frame height) "
                 "but uncorrelated with it (corr ~0; R^2 <= 0.1 against translation, scale and rotation, per phase): "
                 "a rolling shutter reading a camera that moves smoothly would give v proportional to t. So they are "
                 "high-frequency vibration seen through the row-by-row readout (jello), random from frame to frame, "
                 "not the frame-to-frame pose: excluded. Static on the ground they vanish (0.0035 px jello). The "
                 "higher-order jello term mixes that vibration with tracking/compression noise: an UPPER BOUND."),
    }

    phases = {}
    for name, a, b, what, desc in PHASES:
        i0, i1 = int(np.where(fr == a)[0][0]), int(np.where(fr == b)[0][0])
        if name == "ground_before_takeoff":
            phases[name] = {"frames": [a, b], "what": what,
                            "motion_px_rms": float(np.sqrt(np.mean(d["tx_px"][i0:i1 + 1] ** 2 + d["ty_px"][i0:i1 + 1] ** 2))),
                            "note": "repeated/identical frames: no information beyond the noise floor"}
            continue
        seg = M.clean(d, lab, i0, i1)
        st = M.segment_stats(seg, fs, descent=desc)
        st.update(frames=[a, b], what=what)
        phases[name] = st

    info = {
        "video": {"id": "Oj3ueBgRUT0", "title": "Drone Cam Looking Down (YouTube, 2017)", "container_fps": fs,
                  "resolution": [M.W_VIDEO, M.H_VIDEO], "frames": int(len(fr) + 1), "duration_s": (len(fr) + 1) / fs,
                  "downloaded_with": tool,
                  "content": ("take-off from grass, climb, near-hover over a lawn (person, kerb), descent and landing; "
                              "the image rotates with the airframe's yaw and tilts with it (kerb sweeps across): a "
                              "hard-mounted (or at most passively damped) camera, not a stabilised gimbal")},
        "frame_structure": {"single_repeated_frames": len(single_dup),
                            "single_repeated_period": "every 5th frame (frame number = 1 mod 5): one frame in five is dropped and the previous one repeated; the next step is double",
                            "freezes": [{"from": r[1], "to": r[2], "frames": r[2] - r[1] + 1} for r in freezes],
                            "failed_estimates": int((lab == "nan").sum()),
                            "consequence": ("the camera recorded 25 fps with 1-in-5 drops (effective 20 fps, irregular); "
                                            "drops are bridged by linear interpolation of the cumulative pose, so content "
                                            f"above ~{M.FIT_MAX_HZ:g} Hz is unreliable: every series is low-passed at "
                                            f"{M.LOWPASS_HZ:g} Hz (4th-order Butterworth, zero phase) and spectral fits stop at {M.FIT_MAX_HZ:g} Hz")},
        "assumptions": {"hfov_deg": M.HFOV_ASSUMED_DEG, "fx_px": M.FX_VIDEO,
                        "fov_note": "unknown camera; angles from px scale as fx_true / fx_assumed (HFOV 70-120 deg -> x1.43 to x0.58)",
                        "lens_distortion": "ignored (similarity fitted on the whole frame)",
                        "stabilisation": "no sign of post-stabilisation (no crop or border motion), not provable",
                        "absolute_height": "unknown: monocular scale; descent quantities are given as hdot/h, time-to-contact and ratios"},
        "rolling_shutter": rs,
        "phases": phases,
    }
    # drop the long series from the JSON; plot them
    js = json.loads(json.dumps(info))
    for p in js["phases"].values():
        p.pop("series", None)
        if "descent" in p:
            p["descent"].pop("series", None)
    out_json.write_text(json.dumps(js, indent=1))

    # --- plots ---
    t = fr / fs
    fig, ax = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    ls = np.where(ok, d["log_s"], 0.0)
    ax[0].plot(t, np.cumsum(np.nan_to_num(ls)), lw=1)
    ax[0].set_ylabel("cumulative ln(scale)\n(+ = closer: descending)")
    ax[1].plot(t, np.degrees(np.cumsum(np.nan_to_num(np.where(ok, d["rot_rad"], 0)))), lw=1)
    ax[1].set_ylabel("cumulative image\nrotation (yaw), deg")
    ax[2].plot(t, np.where(ok, t_mag, np.nan), lw=0.8, label="global translation |t|")
    ax[2].plot(t, np.where(ok, rs_mag, np.nan), lw=0.8, label="rolling-shutter shear |v| (excluded)")
    ax[2].set_ylabel("px / frame"); ax[2].set_yscale("log"); ax[2].legend(fontsize=8)
    ax[3].plot(t, np.where(ok, d["jello_px"], np.nan), lw=0.8)
    ax[3].set_ylabel("jello (row-band\nresidual RMS), px"); ax[3].set_xlabel("video time (s)")
    for a_ in ax:
        for r in freezes:
            a_.axvspan(r[1] / fs, r[2] / fs, color="0.85", lw=0)
        for name, a, b, *_ in PHASES[1:]:
            if name != "descent_all":
                a_.axvspan(a / fs, b / fs, color="C2", alpha=0.08, lw=0)
    ax[0].set_title("Reference video: global-shutter-equivalent camera motion (grey: recorder freezes; green: analysed phases)")
    fig.tight_layout(); fig.savefig(res_dir / "video_timeseries.png", dpi=110); plt.close(fig)

    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
    ax[0].scatter(tt, vv, s=3, alpha=0.4)
    xx = np.linspace(tt.min(), tt.max(), 2)
    ax[0].plot(xx, slope * xx, "r", label=f"slope {slope:.2f} (corr {corr:.2f})")
    ax[0].set_xlabel("global translation component (px/frame)"); ax[0].set_ylabel("rolling-shutter term (px over frame height)")
    ax[0].legend(); ax[0].set_title("RS shear/stretch follows the motion: readout, not pose")
    ax[1].hist(d["jello_px"][mv], bins=60, alpha=0.7)
    ax[1].axvline(rs["jello_on_ground_static_px_median"], color="k", ls="--", label="static on ground")
    ax[1].set_xlabel("jello: row-band residual RMS (px)"); ax[1].legend(); ax[1].set_title("intra-frame wobble (excluded)")
    fig.tight_layout(); fig.savefig(res_dir / "video_rolling_shutter.png", dpi=110); plt.close(fig)

    de = info["phases"]["descent_final"]["descent"]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
    ts = np.array(de["series"]["t_s"])
    ax[0].plot(ts, -np.array(de["series"]["hdot_over_h"]), lw=1, label=f"measured -hdot/h ({M.LOWPASS_HZ:g} Hz low-pass)")
    ax[0].plot(ts, -np.array(de["series"]["trend"]), "r", lw=1.5, label=f"tau-linear trend (tau slope {de['tau_slope']:.2f})")
    ax[0].set_xlabel("time in final descent (s)"); ax[0].set_ylabel("descent rate / height (1/s)"); ax[0].legend(fontsize=8)
    ax[0].set_title("Final descent: relative descent rate")
    ratio = np.array(de["series"]["hdot_over_h"]) / np.array(de["series"]["trend"])
    ax[1].plot(ts, ratio, lw=1)
    ax[1].axhline(1, color="k", lw=0.5)
    ax[1].set_xlabel("time in final descent (s)"); ax[1].set_ylabel("descent speed / trend")
    ax[1].set_title(f"speed variation: CV {de['speed_cv_about_tau_trend']:.2f} (>0.3 Hz: {de['speed_cv_hp0p3hz']:.2f})")
    fig.tight_layout(); fig.savefig(res_dir / "video_descent.png", dpi=110); plt.close(fig)
    print(json.dumps({k: v for k, v in rs.items() if k != "note"}, indent=1))
    for name, p in js["phases"].items():
        print(name, {k: p[k] for k in p if k not in ("psd", "what")})


if __name__ == "__main__":
    main()
