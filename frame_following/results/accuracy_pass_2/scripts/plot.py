"""error_vs_height.png: tracker centre error vs height on descent100_full, before and after fix 1, plus the
geometric (ring-height parallax) part from diag_descent100_full_f1.json.

    python plot.py
"""
from __future__ import annotations

import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

import common as C  # noqa: E402


def main():
    d = C.HERE.parent / "data"
    b = json.loads((d / "eval_f0_baseline.json").read_text())["sequences"]["descent100_full"]["tracker"]["errors"]
    a = json.loads((d / "eval_f1_subpix.json").read_text())["sequences"]["descent100_full"]["tracker"]["errors"]
    _, poses = C.load_sequence("descent100_full")
    h = np.array([p["height_m"] for p in poses])
    rows = json.loads((d / "diag_descent100_full_f1.json").read_text())
    geo = [np.hypot(*(np.median([r["pred"][e["edge"]]["c"] for e in r["ells"] if e["match"] < 0.08] or [r["truth"]], axis=0)
                      - r["truth"])) for r in rows]
    fig, ax = plt.subplots(figsize=(9, 4.2), dpi=110)
    ax.plot(h, b, ".", ms=3, color="#9aa3ad", label="before (threshold contours)")
    ax.plot(h, a, ".", ms=3, color="#1f6fb2", label="after fix 1 (sub-pixel refit)")
    ax.plot(h, geo, "x", ms=2.5, color="#d1495b", alpha=0.6, label="ring-height parallax part (median of the exact centres of the edges found)")
    ax.invert_xaxis()
    ax.set_xlabel("height m (descent: left to right)")
    ax.set_ylabel("centre error px")
    ax.set_ylim(0, 0.7)
    ax.grid(alpha=0.3)
    ax.legend(frameon=False, fontsize=8, loc="upper right")
    ax.set_title("descent100_full, 601 frames, tracker (= per-frame)", fontsize=10)
    fig.tight_layout()
    fig.savefig(C.HERE.parent / "error_vs_height.png")
    print("->", C.HERE.parent / "error_vs_height.png")


if __name__ == "__main__":
    main()
