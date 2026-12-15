"""Before/after markdown tables from data/eval_<before>.json and data/eval_<after>.json.

    python tables.py f0_baseline f1_subpix
"""
from __future__ import annotations

import json
import sys

import common as C


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    b, a = (json.loads((C.HERE.parent / "data" / f"eval_{t}.json").read_text())["sequences"] for t in sys.argv[1:3])
    print("| sequence | height m | frames | tracker before: median / p95 / max px | after | per-frame after | "
          "tracker ms before (median / max) | after | IDs correct before / after |")
    print("|---|---|---|---|---|---|---|---|---|")
    for s in C.SEQUENCES:
        for band in ("all",) + C.BANDS:
            if band not in b[s]["tracker"]:
                continue
            x, y, pf = b[s]["tracker"][band], a[s]["tracker"][band], a[s].get("per_frame", {}).get(band)
            ids = f"{b[s]['tracker']['id_accepted'] - b[s]['tracker']['id_wrong']} / " \
                  f"{a[s]['tracker']['id_accepted'] - a[s]['tracker']['id_wrong']}" if band == "all" else ""
            f = lambda d: f"{d['med']:.3f} / {d['p95']:.3f} / {d['max']:.3f}"  # noqa: E731
            print(f"| {s if band == 'all' else ''} | {band} | {x['n']} | {f(x)} | **{f(y)}** | {f(pf) if pf else '-'} | "
                  f"{x['ms_med']:.1f} / {x['ms_max']:.1f} | {y['ms_med']:.1f} / {y['ms_max']:.1f} | {ids} |")


if __name__ == "__main__":
    main()
