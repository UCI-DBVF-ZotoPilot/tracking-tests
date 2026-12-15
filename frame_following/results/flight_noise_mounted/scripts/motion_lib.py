"""Shared analysis for prompt 08: clean a per-frame motion series, turn it into dimensionless and
angular quantities, and push a model trajectory through the same measurement (so the video and the
models are compared with one pipeline).

Conventions: per-frame motion (tx, ty) px of the image centre, rot rad, log_s = ln(scale) (> 0: the
ground grows = descending). Angles from px use an ASSUMED focal length FX_VIDEO (see the report).
"""
from __future__ import annotations

import math

import numpy as np
from scipy import signal

FPS_VIDEO = 25.0
W_VIDEO, H_VIDEO = 1280, 720
HFOV_ASSUMED_DEG = 90.0                      # ASSUMPTION: unknown camera; range 70-120 deg in the report
FX_VIDEO = (W_VIDEO / 2) / math.tan(math.radians(HFOV_ASSUMED_DEG / 2))
LOWPASS_HZ = 8.0                             # anti-alias margin below the 12.5 Hz Nyquist; fits stop at 5 Hz
FIT_MAX_HZ = 5.0                             # 1-in-5 dropped frames (bridged by interpolation) blur > 5 Hz
KEYS = ("tx_px", "ty_px", "rot_rad", "log_s")


def load_csv(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    return {k: d[k] for k in d.dtype.names}


def classify(d, eps_px=0.08):
    """Per frame: 'ok', 'dup' (repeated frame: no motion), 'nan' (estimate failed)."""
    m = np.hypot(d["tx_px"], d["ty_px"])
    lab = np.where(np.isnan(m), "nan", "ok").astype(object)
    dup = (m < eps_px) & (np.abs(d["log_s"]) < 2e-4) & (np.abs(d["rot_rad"]) < 2e-4)
    lab[dup] = "dup"
    return lab


def clean(d, lab, i0, i1):
    """Motion series for frames i0..i1 (inclusive, CSV row index) on the 25 fps grid.
    An isolated repeated frame followed by a double step (the recorder dropped a frame) gets half of
    the next step, and so does the next frame: the cumulative pose is linearly interpolated across the
    drop. Single failed estimates are interpolated the same way. Returns dict of arrays + n_fixed."""
    out = {k: d[k][i0:i1 + 1].astype(float).copy() for k in KEYS}
    L = lab[i0:i1 + 1]
    n = len(L)
    fixed = 0
    j = 0
    while j < n:
        if L[j] == "ok":
            j += 1
            continue
        e = j
        while e + 1 < n and L[e + 1] != "ok":
            e += 1
        if j == 0 or e == n - 1 or e - j + 1 > 2:
            raise ValueError(f"segment {i0}-{i1}: unbridgeable run of {list(L[j:e + 1])} at row {i0 + j}")
        if e == j and L[j] == "dup":           # dropped frame: the next step is double; split it
            for k in KEYS:
                out[k][j] = out[k][j + 1] = out[k][j + 1] / 2
        else:                                  # failed estimate(s), or a drop whose double step failed:
            for k in KEYS:                     # interpolate the per-frame motion from the neighbours
                out[k][j:e + 1] = np.interp(np.arange(j, e + 1), [j - 1, e + 1], [out[k][j - 1], out[k][e + 1]])
        fixed += e - j + 1
        j = e + 1
    out["n_fixed"] = fixed
    return out


def lowpass(x, fs=FPS_VIDEO, fc=LOWPASS_HZ):
    b, a = signal.butter(4, fc / (fs / 2))
    return signal.filtfilt(b, a, x, padlen=min(len(x) - 1, 3 * max(len(a), len(b))))


def psd(x, fs, nperseg=None):
    x = np.asarray(x, float)
    nperseg = nperseg or min(len(x), 128)
    f, p = signal.welch(x - x.mean(), fs=fs, nperseg=nperseg, detrend="linear")
    return f, p


def broken_power_law(f, p, fmin, fmax):
    """Fit log p = two straight lines in log f meeting at fc (grid search); returns (fc, slope_lo, slope_hi)."""
    sel = (f >= fmin) & (f <= fmax) & (p > 0)
    lf, lp = np.log10(f[sel]), np.log10(p[sel])
    best = None
    for lc in np.linspace(lf[2], lf[-3], 60):
        X = np.c_[np.ones_like(lf), np.minimum(lf - lc, 0), np.maximum(lf - lc, 0)]
        c, res, *_ = np.linalg.lstsq(X, lp, rcond=None)
        r = float(np.sum((X @ c - lp) ** 2))
        if best is None or r < best[0]:
            best = (r, 10 ** lc, c[1], c[2])
    return {"corner_hz": best[1], "slope_below": best[2], "slope_above": best[3]}


def loglog_slope(f, p, fmin, fmax):
    sel = (f >= fmin) & (f <= fmax) & (p > 0)
    return float(np.polyfit(np.log10(f[sel]), np.log10(p[sel]), 1)[0])


def highpass_angle(rate_per_frame, fs, fc=0.5):
    """Cumulative angle (rad) from per-frame increments, high-passed at fc (separates attitude jitter
    from slow translation drift and the mean path)."""
    ang = np.cumsum(rate_per_frame)
    b, a = signal.butter(2, fc / (fs / 2), "high")
    return signal.filtfilt(b, a, ang, padlen=min(len(ang) - 1, 9))


def intermittency(x, fs, win_s=1.0):
    """Kurtosis (3 = Gaussian) and the share of the variance in the top 10 % of 1 s windows."""
    x = np.asarray(x, float) - np.mean(x)
    k = float(np.mean(x ** 4) / np.mean(x ** 2) ** 2)
    w = max(int(win_s * fs), 2)
    v = np.array([np.mean(x[i:i + w] ** 2) for i in range(0, len(x) - w + 1, max(w // 4, 1))])
    top = np.sort(v)[::-1][:max(1, int(math.ceil(0.1 * len(v))))]
    return {"kurtosis": k, "top10pct_window_var_share": float(top.sum() / v.sum())}   # 0.1 = steady


def segment_stats(s, fs, fx=FX_VIDEO, descent=False):
    """Dimensionless and angular statistics of one cleaned segment."""
    tx, ty, rot, ls = (lowpass(s[k], fs) for k in KEYS)
    out = {"frames": int(len(tx)), "duration_s": len(tx) / fs, "dropped_frames_interpolated": int(s.get("n_fixed", 0))}
    # angular jitter: image-plane angle increments (rad/frame) -> high-passed angle
    ax, ay = highpass_angle(tx / fx, fs), highpass_angle(ty / fx, fs)
    yaw = np.cumsum(rot)
    out["image_angle_jitter_hp0p5_rms_deg"] = [float(np.degrees(np.std(ax))), float(np.degrees(np.std(ay)))]
    rate = np.hypot(tx, ty) / fx * fs
    out["image_angle_rate_rms_deg_s"] = float(np.degrees(np.sqrt(np.mean((np.r_[tx, ty] / fx * fs) ** 2))))
    out["image_motion_mean_px_per_frame_at_fx"] = float(np.mean(np.hypot(tx, ty)))
    # jitter to mean motion (FOV-free): RMS of per-frame motion about its 1 s moving mean / mean |motion|
    k = int(fs)
    mv = np.c_[np.convolve(tx, np.ones(k) / k, "same"), np.convolve(ty, np.ones(k) / k, "same")]
    resid = np.c_[tx, ty] - mv
    out["jitter_to_mean_motion_ratio"] = float(np.sqrt(np.mean(np.sum(resid[k:-k] ** 2, 1))) / np.mean(np.hypot(mv[k:-k, 0], mv[k:-k, 1])))
    out["intermittency_image_rate"] = intermittency(resid[:, 0] / fx * fs, fs)
    out["yaw_rate_mean_deg_s"] = float(np.degrees(np.mean(rot) * fs))
    out["yaw_rate_rms_about_mean_deg_s"] = float(np.degrees(np.std(rot) * fs))
    t = np.arange(len(yaw)) / fs
    out["yaw_wander_detrended_std_deg"] = float(np.degrees(np.std(yaw - np.polyval(np.polyfit(t, yaw, 1), t))))
    f, pa = psd(np.r_[ax], fs)
    _, pb = psd(np.r_[ay], fs)
    pang = (pa + pb) / 2
    _, pr = psd(np.r_[tx / fx * fs], fs)
    _, pr2 = psd(np.r_[ty / fx * fs], fs)
    prate = (pr + pr2) / 2
    _, pyaw = psd(rot * fs, fs)
    out["psd"] = {"f_hz": f.tolist(), "image_angle_rad2_hz": pang.tolist(), "image_rate_rad2s2_hz": prate.tolist(),
                  "yaw_rate_rad2s2_hz": pyaw.tolist()}
    out["image_rate_psd_slope_0p5_5hz"] = loglog_slope(f, prate, 0.5, FIT_MAX_HZ)
    out["image_rate_psd_broken_fit"] = broken_power_law(f, prate, 0.2, FIT_MAX_HZ)
    out["yaw_rate_psd_slope_0p5_5hz"] = loglog_slope(f, pyaw, 0.5, FIT_MAX_HZ)
    if descent:
        hdot_h = -ls * fs                         # (1/h) dh/dt, 1/s: negative while descending
        tt = np.arange(len(hdot_h)) / fs
        tau = -1.0 / hdot_h                       # time to contact, s
        ok = np.isfinite(tau) & (tau > 0)
        c = np.polyfit(tt[ok], tau[ok], 1)
        out["descent"] = {"hdot_over_h_mean_1_s": float(np.mean(hdot_h)),
                          "tau_slope": float(c[0]), "tau_at_start_s": float(c[1]),
                          "note": "tau = h / |hdot| (time to contact). Constant descent speed gives tau_slope = -1; exponential (constant hdot/h) gives 0."}
        # descent-speed variation about the trend (FOV- and scale-free): hdot / hdot_trend
        trend = -1.0 / np.polyval(c, tt)
        ratio = hdot_h / trend
        r = ratio[k:-k]
        out["descent"]["speed_cv_about_tau_trend"] = float(np.std(r))
        b, a = signal.butter(2, 0.3 / (fs / 2), "high")
        rhp = signal.filtfilt(b, a, ratio, padlen=min(len(ratio) - 1, 9))[k:-k]
        out["descent"]["speed_cv_hp0p3hz"] = float(np.std(rhp))
        fr, prr = psd(ratio - 1, fs)
        out["descent"]["speed_ratio_psd"] = {"f_hz": fr.tolist(), "p_1_hz": prr.tolist()}
        sel = (fr > 0.15) & (fr < FIT_MAX_HZ)
        out["descent"]["speed_ratio_psd_peak_hz"] = float(fr[sel][np.argmax(prr[sel])])
        out["descent"]["series"] = {"t_s": tt.tolist(), "hdot_over_h": hdot_h.tolist(), "trend": trend.tolist()}
    out["series"] = {"angle_hp_x_rad": ax.tolist(), "angle_hp_y_rad": ay.tolist(), "yaw_rad": (yaw - yaw[0]).tolist()}
    return out


# --- push a model trajectory through the same measurement ----------------------------------------
def model_video_motion(dx, dy, h, yaw_deg, roll_deg, pitch_deg, fx=FX_VIDEO, step=4, n_grid=9):
    """Per-frame (tx, ty, rot, log_s) a nadir-ish camera with this pose would show of flat ground,
    sampled every `step` model frames (100 FPS / 4 = the video's 25 fps), through the same joint
    similarity fit as video_motion.py (pinhole, no rolling shutter, video intrinsics)."""
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
    from flight_noise import camera_look
    cx, cy = (W_VIDEO - 1) / 2, (H_VIDEO - 1) / 2
    gu, gv = np.meshgrid(np.linspace(100, W_VIDEO - 100, n_grid), np.linspace(80, H_VIDEO - 80, n_grid))
    pix = np.c_[gu.ravel(), gv.ravel()]
    idx = np.arange(0, len(dx), step)

    def basis(i):
        frm = np.array([dx[i], dy[i], h[i]])
        to, up, d = camera_look(frm, yaw_deg[i], pitch_deg[i], roll_deg[i])
        z = d / np.linalg.norm(d)
        x = np.cross(z, up); x /= np.linalg.norm(x)        # image right
        y = np.cross(z, x)                                    # image down
        return frm, np.c_[x, y, z]

    def project(frm, R, P):
        c = (P - frm) @ R
        return np.c_[fx * c[:, 0] / c[:, 2] + cx, fx * c[:, 1] / c[:, 2] + cy]

    rows = []
    frm0, R0 = basis(idx[0])
    for a, b in zip(idx[:-1], idx[1:]):
        frmA, RA = basis(a)
        frmB, RB = basis(b)
        rays = np.c_[(pix[:, 0] - cx) / fx, (pix[:, 1] - cy) / fx, np.ones(len(pix))] @ RA.T
        P = frmA + rays * (-frmA[2] / rays[:, 2])[:, None]    # ground points (z = 0) seen in frame A
        p0, p1 = pix, project(frmB, RB, P)
        x, y = p0[:, 0] - cx, p0[:, 1] - cy
        n = len(x)
        A = np.zeros((2 * n, 4))
        A[:n, 0], A[:n, 1], A[:n, 2] = x, -y, 1
        A[n:, 0], A[n:, 1], A[n:, 3] = y, x, 1
        sol, *_ = np.linalg.lstsq(A, np.r_[p1[:, 0] - cx, p1[:, 1] - cy], rcond=None)
        aa, bb, tx, ty = sol
        rows.append((tx, ty, math.atan2(bb, aa), math.log(math.hypot(aa, bb))))
    r = np.array(rows)
    return {"tx_px": r[:, 0], "ty_px": r[:, 1], "rot_rad": r[:, 2], "log_s": r[:, 3], "n_fixed": 0}
