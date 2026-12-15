"""Plots and statistics for the prompt-06 flight-noise trajectories (CPU only, no rendering).

    <sim2real>/.venv/Scripts/python.exe frame_following/results/flight_noise/plot_flight_noise.py

Reads the CSVs written by ``make_trajectory.py defaults`` (trajectories/*_noisy_*), the smooth
``descent_100fps.csv``, and runs two long hovers through flight_noise for the spectra and the
validation numbers. Writes PNGs, stats.json and summary.md next to this script.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.signal import welch  # noqa: E402

OUT = Path(__file__).resolve().parent
FF = OUT.parents[1]
sys.path.insert(0, str(FF))
sys.path.insert(0, str(FF.parent))
import flight_noise as fn  # noqa: E402
import make_trajectory as mt  # noqa: E402

TRAJ = FF / "trajectories"
C1, C2, C3, GREY, INK, INK2 = "#257de0", "#f47230", "#00b894", "#9c9c9c", "#191919", "#666666"
NAMES = ["descent_noisy_light_s1", "descent_noisy_moderate_s1", "descent_noisy_moderate_s1_gimbal",
         "ascent_noisy_light_s1", "ascent_noisy_moderate_s1"]
plt.rcParams.update({"font.size": 9, "axes.edgecolor": GREY, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6,
                     "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 1.4,
                     "legend.frameon": False})


def load(name):
    T = np.genfromtxt(TRAJ / f"{name}.csv", delimiter=",", names=True)
    cols = T.dtype.names
    z = np.zeros(len(T))
    roll = T["cam_roll_deg"] if "cam_roll_deg" in cols else z
    pitch = T["cam_pitch_deg"] if "cam_pitch_deg" in cols else z
    uv, r, gate, ok = mt.image_track(T["cam_dx_m"], T["cam_dy_m"], T["height_m"], T["cam_yaw_deg"], roll, pitch)
    return T, uv, mt.motion_stats(uv, r, gate, ok), gate


def timeseries(name, T):
    kind = "descent_noisy" if name.startswith("descent") else "ascent_noisy"
    t = T["t_s"]
    nx, ny, nh, nyaw = mt.NOISY[kind](t)
    fig, ax = plt.subplots(3, 1, figsize=(7.5, 7.2), sharex=True)
    for v, nv, c, lab in ((T["cam_dx_m"], nx, C1, "x (east)"), (T["cam_dy_m"], ny, C2, "y (north)")):
        ax[0].plot(t, v, color=c, label=f"{lab}")
        ax[0].plot(t, nv, color=c, lw=1.0, ls="--", alpha=0.7)
    ax[0].set_ylabel("camera - payload (m)")
    ax[0].legend(loc="upper right", ncol=2, title="dashed: nominal", title_fontsize=8)
    a2 = ax[0].inset_axes([0.06, 0.08, 0.3, 0.42])
    a2.plot(t, T["height_m"], color=C3); a2.plot(t, nh, color=GREY, ls="--", lw=1.0)
    a2.set_title("height (m)", fontsize=8); a2.tick_params(labelsize=7)
    ax[1].plot(t, T["cam_roll_deg"], color=C1, label="camera roll")
    ax[1].plot(t, T["cam_pitch_deg"], color=C2, label="camera pitch")
    if "gimbal" in name:
        ax[1].plot(t, T["drone_roll_deg"], color=C1, lw=1.0, ls="--", label="drone roll")
        ax[1].plot(t, T["drone_pitch_deg"], color=C2, lw=1.0, ls="--", label="drone pitch")
    ax[1].set_ylabel("attitude (deg)")
    ax[1].legend(loc="upper right", ncol=2)
    ax[2].plot(t, T["cam_yaw_deg"], color=C1, label="camera heading")
    ax[2].plot(t, nyaw, color=GREY, ls="--", lw=1.0, label="nominal")
    ax[2].set_ylabel("heading (deg)"); ax[2].set_xlabel("time (s)")
    ax[2].legend(loc="upper left")
    fig.suptitle(f"{name}: position, attitude and heading (100 FPS, seed 1)", color=INK, fontsize=10)
    fig.tight_layout()
    fig.savefig(OUT / f"timeseries_{name}.png", dpi=130)
    plt.close(fig)


def long_hover(wind, seconds=300.0, h=5.0, mount="hard"):
    nom = lambda t: (np.zeros_like(np.asarray(t, float)), np.zeros_like(np.asarray(t, float)),  # noqa: E731
                     np.full_like(np.asarray(t, float), h), np.zeros_like(np.asarray(t, float)))
    return fn.simulate(nom, int(seconds * fn.FPS) + 1, wind=wind, mount=mount, seed=11)


def psd_rad(x, fs):
    f, p = welch(x - np.mean(x), fs=fs, nperseg=8192)
    return 2 * math.pi * f[1:], p[1:] / (2 * math.pi)       # one-sided, per rad/s


def spectra(hovers):
    fig, ax = plt.subplots(1, 3, figsize=(10, 3.4), sharey=True)
    for k, (key, lab, kind) in enumerate((("gu", "u (along wind)", "u"), ("gv", "v (across)", "v"),
                                          ("gw", "w (vertical)", "w"))):
        for (wind, fl), c in zip(hovers.items(), (C1, C2)):
            w, p = psd_rad(fl.wind[key], fn.FPS)
            ax[k].loglog(w, p, color=c, lw=1.0, label=f"model, {wind}")
            sig = {"u": fl.wind["sigma_u"][0], "v": fl.wind["sigma_u"][0], "w": 0.1 * fl.info["w20_ms"]}[kind]
            (su, sv, sw), (lu, lv, lw), um = fn.mil_low_altitude(5.0, fl.info["w20_ms"])
            L = {"u": lu, "v": lv, "w": lw}[kind]
            ref = [fn.dryden_psd(x, sig, L, fl.wind["v_taylor"][0], kind) for x in w]
            ax[k].loglog(w, ref, color=INK, lw=1.0, ls="--", label="MIL-F-8785C Dryden" if c == C1 else None)
        ax[k].set_title(lab, fontsize=9); ax[k].set_xlabel("frequency (rad/s)")
        ax[k].set_xlim(0.03, 300)
    ax[0].set_ylabel("PSD ((m/s)^2 per rad/s)")
    ax[0].legend(loc="lower left", fontsize=8)
    fig.suptitle("Gusts at 5 m, 300 s hover: model vs the Dryden spectra it implements", fontsize=10, color=INK)
    fig.tight_layout(); fig.savefig(OUT / "psd_gusts.png", dpi=130); plt.close(fig)

    fig, ax = plt.subplots(1, 2, figsize=(9, 3.4), sharey=True)
    out = {}
    for a, (wind, fl) in zip(ax, hovers.items()):
        w, p = psd_rad(np.radians(fl.true["drone_roll"]), fn.FPS)
        a.loglog(w, p, color=C1, lw=1.0, label="model: drone roll (all causes)")
        sc = fn.LEVEL_SCALE[wind]
        ref = [fn.att_dist_psd(x, math.radians(fn.SIGMA_ATT_LIGHT_DEG * sc), fn.OMEGA_ATT_DIST, fn.ZETA_ATT_DIST)
               for x in w]
        a.loglog(w, ref, color=INK, ls="--", lw=1.0,
                 label="attitude disturbance fitted to IRIS+ flight\n(sigma 2.17 deg, rate RMS 5.15 deg/s) x level")
        band = (w >= 0.3) & (w <= 30)
        rate = math.degrees(math.sqrt(np.trapezoid(p[band] * w[band] ** 2, w[band])))
        out[wind] = rate
        a.set_title(f"{wind}: roll-rate RMS 0.3-30 rad/s = {rate:.2f} deg/s", fontsize=9)
        a.set_xlabel("frequency (rad/s)"); a.set_xlim(0.03, 300)
    ax[0].set_ylabel("PSD (rad^2 per rad/s)")
    ax[0].legend(loc="lower left", fontsize=7.5)
    fig.suptitle("Drone roll at 5 m, 300 s hover (Juhasz et al. 2017 flight: 5.15 deg/s pitch-rate RMS, 0.3-30 rad/s)",
                 fontsize=9.5, color=INK)
    fig.tight_layout(); fig.savefig(OUT / "psd_attitude.png", dpi=130); plt.close(fig)
    return out


def motion_plot(data, smooth):
    fig, ax = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    t = smooth[0]["t_s"][1:]
    step = lambda uv: np.linalg.norm(np.diff(uv, axis=0), axis=1)  # noqa: E731
    ax[0].plot(t, step(smooth[1]), color=GREY, lw=1.2, label="smooth descent_100fps")
    for name, c, lab in (("descent_noisy_light_s1", C1, "light, hard mount"),
                         ("descent_noisy_moderate_s1", C2, "moderate, hard mount"),
                         ("descent_noisy_moderate_s1_gimbal", C3, "moderate, gimbal")):
        ax[0].plot(t, step(data[name][1]), color=c, lw=0.9, label=lab)
    ax[0].plot(t, 0.5 * smooth[3][1:], color=INK, ls="--", lw=1.0, label="0.5 x tracker ROI gate")
    ax[0].set_ylabel("payload motion (px/frame)"); ax[0].set_title("descent 10 -> 2 m", fontsize=9)
    ax[0].legend(loc="upper left", ncol=2, fontsize=8)
    for name, c, lab in (("ascent_noisy_light_s1", C1, "light, hard mount"),
                         ("ascent_noisy_moderate_s1", C2, "moderate, hard mount")):
        ax[1].plot(t, step(data[name][1]), color=c, lw=0.9, label=lab)
    ax[1].plot(t, 0.5 * data["ascent_noisy_light_s1"][3][1:], color=INK, ls="--", lw=1.0, label="0.5 x tracker ROI gate")
    ax[1].set_ylabel("payload motion (px/frame)"); ax[1].set_xlabel("time (s)")
    ax[1].set_title("ascent (go-around) 2 -> 10 m", fontsize=9)
    ax[1].legend(loc="upper right", fontsize=8)
    fig.suptitle("Image-plane motion of the payload's ring centre between consecutive 100 FPS frames", fontsize=10, color=INK)
    fig.tight_layout(); fig.savefig(OUT / "image_motion.png", dpi=130); plt.close(fig)

    fig, ax = plt.subplots(figsize=(6.5, 4.2))
    ax.add_patch(plt.Rectangle((0, 0), 1280, 800, fill=False, ec=GREY))
    ax.plot(*smooth[1].T, color=GREY, lw=1.2, label="smooth descent")
    for name, c in (("descent_noisy_light_s1", C1), ("descent_noisy_moderate_s1", C2),
                    ("descent_noisy_moderate_s1_gimbal", C3), ("ascent_noisy_moderate_s1", "#6a4ce2")):
        ax.plot(*data[name][1].T, color=c, lw=0.9, label=name.replace("_s1", ""))
    ax.set_xlim(-20, 1300); ax.set_ylim(820, -20); ax.set_aspect("equal")
    ax.set_xlabel("u (px)"); ax.set_ylabel("v (px)")
    ax.legend(loc="lower left", fontsize=7)
    ax.set_title("Payload ring-centre path in the 1280 x 800 frame", fontsize=10, color=INK)
    fig.tight_layout(); fig.savefig(OUT / "image_paths.png", dpi=130); plt.close(fig)


def main():
    data = {n: load(n) for n in NAMES}
    smooth = load("descent_100fps")
    for n in NAMES:
        timeseries(n, data[n][0])
    motion_plot(data, smooth)
    hovers = {w: long_hover(w) for w in ("light", "moderate")}
    rates = spectra(hovers)
    val = {}
    for w, fl in hovers.items():
        (su, sv, sw), (lu, lv, lw), um = fn.mil_low_altitude(5.0, fl.info["w20_ms"])
        val[w] = {"gust_sigma_m_s": {"u": float(np.std(fl.wind["gu"])), "v": float(np.std(fl.wind["gv"])),
                                     "w": float(np.std(fl.wind["gw"]))},
                  "mil_sigma_m_s": {"u": su, "v": sv, "w": sw}, "mil_L_m": {"u": lu, "v": lv, "w": lw},
                  "mean_wind_5m_m_s": um,
                  "hover_pos_sigma_m": {"x": float(np.std(fl.true["dx"])), "y": float(np.std(fl.true["dy"])),
                                        "h": float(np.std(fl.true["h"] - 5.0))},
                  "roll_mean_deg": float(np.mean(fl.true["drone_roll"])), "pitch_mean_deg": float(np.mean(fl.true["drone_pitch"])),
                  "roll_sigma_deg": float(np.std(fl.true["drone_roll"])), "pitch_sigma_deg": float(np.std(fl.true["drone_pitch"])),
                  "roll_rate_rms_0p3_30_deg_s": rates[w]}
    gim = long_hover("moderate", seconds=60.0, mount="gimbal")
    val["moderate_gimbal_cam_sigma_deg"] = {"roll": float(np.std(gim.camera["roll"])), "pitch": float(np.std(gim.camera["pitch"]))}
    stats = {"smooth_descent_100fps": smooth[2], **{n: data[n][2] for n in NAMES}, "validation_hover_5m_300s": val}
    (OUT / "stats.json").write_text(json.dumps(stats, indent=1))
    rows = [("descent_100fps (smooth, current)", smooth[2])] + [(n, data[n][2]) for n in NAMES]
    lines = ["# Flight-noise trajectories: image-plane motion (generated by plot_flight_noise.py)", "",
             "Ring centre projected with sim2real's model (truth.py: calibrated K + distortion) for each 100 FPS frame.",
             "Edge clearance: the outermost ring's (0.148 m) distance from the nearest frame edge (negative: "
             "the ring is cut or gone). 'Out of view': the ring centre is outside the frame by the pinhole model; "
             "there the distortion polynomial folds the projection back towards the frame, so px/frame and the "
             "paths in image_paths.png are not meaningful for those frames.", "",
             "| trajectory | px/frame median | p95 | max (frame) | steps > 0.5 x ROI gate | offset from centre max (px) | outer-ring edge clearance min (px, frame) | out of view |",
             "|---|---|---|---|---|---|---|---|"]
    for n, s in rows:
        lines.append(f"| {n} | {s['step_px_median']:.2f} | {s['step_px_p95']:.2f} | {s['step_px_max']:.2f} ({s['step_px_max_frame']}) | "
                     f"{s['steps_over_half_gate']} | {s['centre_offset_px_max']:.0f} | "
                     f"{s['edge_clearance_outer_ring_px_min']:.0f} ({s['edge_clearance_min_frame']}) | {s['frames_out_of_view']} |")
    lines += ["", "## Validation (300 s hover at 5 m, seed 11, hard mount)", "",
              "| wind | gust sigma u/v/w model (m/s) | MIL sigma u/v/w (m/s) | mean wind (m/s) | hover sigma x/y/h (m) | mean roll/pitch (deg) | roll/pitch sigma (deg) | roll-rate RMS 0.3-30 rad/s (deg/s) |",
              "|---|---|---|---|---|---|---|---|"]
    for w in ("light", "moderate"):
        v = val[w]
        g, m, p = v["gust_sigma_m_s"], v["mil_sigma_m_s"], v["hover_pos_sigma_m"]
        lines.append(f"| {w} | {g['u']:.2f} / {g['v']:.2f} / {g['w']:.2f} | {m['u']:.2f} / {m['v']:.2f} / {m['w']:.2f} | "
                     f"{v['mean_wind_5m_m_s']:.1f} | {p['x']:.2f} / {p['y']:.2f} / {p['h']:.3f} | "
                     f"{v['roll_mean_deg']:.1f} / {v['pitch_mean_deg']:.1f} | {v['roll_sigma_deg']:.2f} / {v['pitch_sigma_deg']:.2f} | "
                     f"{v['roll_rate_rms_0p3_30_deg_s']:.2f} |")
    gm = val["moderate_gimbal_cam_sigma_deg"]
    lines += ["", f"Gimbal, moderate, 60 s hover: camera roll / pitch sigma {gm['roll']:.4f} / {gm['pitch']:.4f} deg.",
              "", "Literature for comparison: stock IRIS+ (ArduPilot Loiter) 3-sigma position error 3.85 / 3.13 ft "
              "(sigma 0.39 / 0.32 m) and stock Stabilize 3-sigma attitude error 6.66 / 6.35 deg (sigma 2.2 / 2.1 deg) "
              "in 2-3 kt wind with injected CETI turbulence (Berrios et al. 2017, Tables 8 and 13); pitch-rate RMS "
              "5.15 deg/s (Juhasz et al. 2017, Table 2).", "",
              "Plots: timeseries_<name>.png, image_motion.png, image_paths.png, psd_gusts.png, psd_attitude.png."]
    (OUT / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
