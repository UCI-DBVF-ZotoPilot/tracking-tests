"""Long-run attitude jitter of the two profiles (600 s hovers at 6 m, light wind, seeds 3 and 4).

    <sim2real>/.venv/Scripts/python.exe long_run_check.py      -> ../long_run_check.json

Shows that mounted_realistic keeps 06's long-run attitude variance (the burst envelope has
E[env^2] = 1): the lower mean of 6 s windows in model_stats.json is intermittency (most windows are
calmer, a few are louder), not a smaller long-run level.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from scipy import signal

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
import flight_noise as fn  # noqa: E402


def z(t):
    return np.zeros_like(np.asarray(t, float))


def hover(t):
    return z(t), z(t), z(t) + 6.0, z(t)


def main():
    b, a = signal.butter(2, 0.5 / 50, "high")
    out = {"setup": "hover at 6 m, light wind, hard mount, 600 s x seeds 3 and 4, 100 FPS camera attitude"}
    for prof in ("06", "mounted_realistic"):
        res = []
        for s in (3, 4):
            kw = {} if prof == "06" else {"profile": prof}
            fl = fn.simulate(hover, 60001, wind="light", seed=s, **kw)
            r = signal.filtfilt(b, a, fl.camera["roll"])
            p = signal.filtfilt(b, a, fl.camera["pitch"])
            w = r[:len(r) // 600 * 600].reshape(-1, 600)
            res.append([np.std(r), np.std(p), float(np.median(np.std(w, axis=1))), float(np.percentile(np.std(w, axis=1), 95)),
                        np.std(fl.camera["roll"]), np.std(np.diff(fl.camera["roll"]) * 100)])
        m = np.mean(res, 0)
        out[prof] = {"hp0p5_roll_std_deg": m[0], "hp0p5_pitch_std_deg": m[1], "hp0p5_roll_6s_window_std_median_deg": m[2],
                     "hp0p5_roll_6s_window_std_p95_deg": m[3], "roll_std_deg": m[4], "roll_frame_rate_std_deg_s": m[5]}
    (HERE.parent / "long_run_check.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
