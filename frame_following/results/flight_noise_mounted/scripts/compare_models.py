"""Prompt 08 part 2/3: push the noise models through the video's measurement and compare.

    <sim2real>/.venv/Scripts/python.exe compare_models.py [--profiles 06 mounted_realistic] [--seeds 8]

For each profile and wind level, simulate the hard-mounted descent (601 frames, 100 FPS) for several
seeds, sample every 4th frame (25 fps), compute the ground's per-frame similarity with the video's
assumed intrinsics (motion_lib.model_video_motion: pinhole, global shutter) and the same
segment_stats as the video. Writes model_stats.json and psd_compare_*.png to the results folder.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy import signal  # noqa: E402

HERE = Path(__file__).resolve().parent
RES = HERE.parent
FF = HERE.parents[2]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(FF))
import motion_lib as M  # noqa: E402
import flight_noise as fn  # noqa: E402
import make_trajectory as mt  # noqa: E402

NOMINAL = {"06": mt.descent_nominal}
SCALARS = [("image_angle_jitter_hp0p5_rms_deg", "image angle jitter > 0.5 Hz, RMS per axis (deg)"),
           ("image_angle_rate_rms_deg_s", "image angular rate RMS (deg/s)"),
           ("jitter_to_mean_motion_ratio", "jitter / mean image motion (FOV-free)"),
           ("intermittency_image_rate.kurtosis", "kurtosis of the image rate (3 = Gaussian)"),
           ("intermittency_image_rate.top10pct_window_var_share", "variance share of the top 10 % of 1 s windows (0.1 = steady)"),
           ("yaw_rate_rms_about_mean_deg_s", "yaw rate RMS about its mean (deg/s)"),
           ("yaw_wander_detrended_std_deg", "yaw wander, detrended std (deg)"),
           ("image_rate_psd_slope_0p5_5hz", "image-rate PSD log-log slope 0.5-5 Hz"),
           ("image_rate_psd_broken_fit.corner_hz", "image-rate PSD corner (Hz)"),
           ("image_rate_psd_broken_fit.slope_below", "image-rate PSD slope below the corner"),
           ("image_rate_psd_broken_fit.slope_above", "image-rate PSD slope above the corner (to 5 Hz)"),
           ("yaw_rate_psd_slope_0p5_5hz", "yaw-rate PSD slope 0.5-5 Hz"),
           ("descent.tau_slope", "time-to-contact slope (-1 constant speed, 0 exponential)"),
           ("descent.speed_cv_about_tau_trend", "descent speed CV about the trend"),
           ("descent.speed_cv_hp0p3hz", "descent speed CV above 0.3 Hz"),
           ("descent.speed_ratio_psd_peak_hz", "descent speed variation, PSD peak (Hz)")]


def get(d, key):
    for k in key.split("."):
        d = d[k]
    return np.mean(d) if isinstance(d, list) else d


def model_runs(profile, wind, seeds):
    nominal = NOMINAL[profile]
    runs = []
    for s in seeds:
        kw = {} if profile == "06" else {"profile": profile}
        fl = fn.simulate(nominal, 601, wind=wind, mount="hard", seed=s, **kw)
        mv = M.model_video_motion(fl.true["dx"], fl.true["dy"], fl.true["h"], fl.camera["yaw"],
                                  fl.camera["roll"], fl.camera["pitch"])
        st = M.segment_stats(mv, M.FPS_VIDEO, descent=True)
        st["cam_100fps"] = {"roll": fl.camera["roll"], "pitch": fl.camera["pitch"], "yaw": fl.camera["yaw"], "h": fl.true["h"]}
        runs.append(st)
    return runs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--profiles", nargs="+", default=["06"])
    ap.add_argument("--winds", nargs="+", default=["light", "moderate"])
    ap.add_argument("--seeds", type=int, default=8)
    a = ap.parse_args()
    if "mounted_realistic" in a.profiles:
        NOMINAL["mounted_realistic"] = mt.descent_mounted_nominal
    video = json.loads((RES / "video_analysis.json").read_text())["phases"]
    vref = {"descent_upper": video["descent_upper"], "descent_final": video["descent_final"], "hover_slow_climb": video["hover_slow_climb"]}
    seeds = list(range(1, a.seeds + 1))
    out = {"seeds": seeds, "method": "hard mount, descent, 601 frames at 100 FPS -> every 4th frame -> motion_lib.segment_stats (same as the video)",
           "video": {k: {key: get(v, key) for key, _ in SCALARS if not (key.startswith("descent.") and "descent" not in v)} for k, v in vref.items()},
           "models": {}}
    runs_all = {}
    for p in a.profiles:
        for w in a.winds:
            runs = model_runs(p, w, seeds)
            runs_all[(p, w)] = runs
            out["models"][f"{p}_{w}"] = {key: {"mean": float(np.mean([get(r, key) for r in runs])),
                                               "min": float(np.min([get(r, key) for r in runs])),
                                               "max": float(np.max([get(r, key) for r in runs]))} for key, _ in SCALARS}
    out["labels"] = dict(SCALARS)
    (RES / "model_stats.json").write_text(json.dumps(out, indent=1))

    # table to stdout (copied into the report by hand is NOT allowed: report.md reads model_stats.json)
    cols = ["video descent_upper", "video descent_final"] + [f"{p} {w}" for p in a.profiles for w in a.winds]
    print("| quantity | " + " | ".join(cols) + " |")
    print("|---|" + "---|" * len(cols))
    for key, lab in SCALARS:
        row = [out["video"]["descent_upper"].get(key), out["video"]["descent_final"].get(key)]
        row += [out["models"][f"{p}_{w}"][key]["mean"] for p in a.profiles for w in a.winds]
        print(f"| {lab} | " + " | ".join("-" if v is None else f"{v:.3g}" for v in row) + " |")

    # PSD plots against the video
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.4))
    for name, ls_ in (("descent_upper", "-"), ("hover_slow_climb", ":")):
        v = video[name]["psd"]
        axs[0].loglog(v["f_hz"][1:], v["image_rate_rad2s2_hz"][1:], "k" + ls_, lw=2, label=f"video {name}")
        axs[1].loglog(v["f_hz"][1:], v["yaw_rate_rad2s2_hz"][1:], "k" + ls_, lw=2, label=f"video {name}")
    vd = video["descent_upper"]["descent"]["speed_ratio_psd"]
    axs[2].loglog(vd["f_hz"][1:], vd["p_1_hz"][1:], "k", lw=2, label="video descent_upper")
    for i, ((p, w), runs) in enumerate(runs_all.items()):
        f = np.array(runs[0]["psd"]["f_hz"])
        c = f"C{i}"
        axs[0].loglog(f[1:], np.mean([r["psd"]["image_rate_rad2s2_hz"] for r in runs], 0)[1:], c, label=f"{p} {w}")
        axs[1].loglog(f[1:], np.mean([r["psd"]["yaw_rate_rad2s2_hz"] for r in runs], 0)[1:], c, label=f"{p} {w}")
        fd = np.array(runs[0]["descent"]["speed_ratio_psd"]["f_hz"])
        axs[2].loglog(fd[1:], np.mean([r["descent"]["speed_ratio_psd"]["p_1_hz"] for r in runs], 0)[1:], c, label=f"{p} {w}")
    for ax_, t in zip(axs, ("image angular rate (rad^2/s^2/Hz)", "yaw rate (rad^2/s^2/Hz)", "descent speed / trend - 1 (1/Hz)")):
        ax_.set_title(t); ax_.set_xlabel("Hz"); ax_.axvline(M.FIT_MAX_HZ, color="0.6", ls="--", lw=0.8)
        ax_.set_xlim(0.15, 12.5); ax_.legend(fontsize=7)
    fig.suptitle(f"Same measurement on the video and on the models (25 fps, HFOV {M.HFOV_ASSUMED_DEG:g} deg assumed; mean of {len(seeds)} seeds; right of the dashed line: dropped frames)")
    fig.tight_layout()
    fig.savefig(RES / ("psd_compare_" + "_vs_".join(a.profiles) + ".png"), dpi=110)
    plt.close(fig)

    # camera attitude PSD at the full 100 FPS (what the render samples), models only
    fig, ax = plt.subplots(figsize=(7.5, 4.4))
    for i, ((p, w), runs) in enumerate(runs_all.items()):
        ps = []
        for r in runs:
            for k in ("roll", "pitch"):
                f, pp = signal.welch(np.radians(r["cam_100fps"][k]), fs=100.0, nperseg=256, detrend="linear")
                ps.append(pp)
        ax.loglog(f[1:], np.mean(ps, 0)[1:], f"C{i}", label=f"{p} {w}")
    ax.set_xlabel("Hz"); ax.set_ylabel("camera roll/pitch PSD (rad^2/Hz)"); ax.legend(fontsize=8)
    ax.set_title("Camera attitude at 100 FPS (global shutter samples; 1P tone aliased)")
    fig.tight_layout()
    fig.savefig(RES / ("psd_attitude_100fps_" + "_vs_".join(a.profiles) + ".png"), dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    main()
