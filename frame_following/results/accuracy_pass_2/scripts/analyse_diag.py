"""Summarise diag_<seq>.json: error decomposition (geometry vs edge localisation), per-edge residuals,
pixel-phase correlation, and ring-set changes.

    python analyse_diag.py descent100_full
"""
from __future__ import annotations

import json
import sys
from collections import defaultdict

import numpy as np

import common as C


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    seq = sys.argv[1]
    rows = [r for r in json.loads((C.HERE / ".." / "data" / f"diag_{seq}.json").read_text()) if "err" in r]
    err = np.array([r["err"] for r in rows])
    geo = np.array([np.median([r["pred"][e["edge"]]["c"] for e in r["ells"]], axis=0) - r["truth"] for r in rows])
    h = np.array([r["h"] for r in rows])
    print(f"{seq}: {len(rows)} frames. |err| median {np.median(np.hypot(*err.T)):.3f}")
    print(f"  mean err vector {err.mean(0).round(3)}, sd {err.std(0).round(3)}")
    print(f"  geometry part (median of exact edge-ellipse centres - truth): |geo| median {np.median(np.hypot(*geo.T)):.3f},"
          f" mean {geo.mean(0).round(3)}")
    loc = err - geo
    print(f"  localisation part: |loc| median {np.median(np.hypot(*loc.T)):.3f}, mean {loc.mean(0).round(3)}")
    # per edge x polarity residuals
    res = defaultdict(list)
    allres = []
    for r in rows:
        for e in r["ells"]:
            res[(e["edge"], e["pol"])].append(e["res"] + [e["da"], e["match"]])
            allres.append(e["res"])
    print("  per-edge residual vs its exact ellipse (mean dx, dy | mean da | n | median log-a match):")
    for k in sorted(res, key=lambda k: C.EDGES[k[0]][0]):
        v = np.array(res[k])
        print(f"    {k[0]:9s} pol {k[1]:+d}: ({v[:, 0].mean():+.3f}, {v[:, 1].mean():+.3f}) | da {v[:, 2].mean():+.2f} | n {len(v)} | {np.median(v[:, 3]):.3f}")
    allres = np.array(allres)
    print(f"  all ellipses mean residual {allres.mean(0).round(3)} (a global pixel-convention offset would show here)")
    # pixel phase
    fr = np.array([r["frac"] for r in rows])
    for i, ax in enumerate("xy"):
        c = np.corrcoef(np.cos(2 * np.pi * fr[:, i]), err[:, i])[0, 1]
        s = np.corrcoef(np.sin(2 * np.pi * fr[:, i]), err[:, i])[0, 1]
        cl = np.corrcoef(np.cos(2 * np.pi * fr[:, i]), loc[:, i])[0, 1]
        sl = np.corrcoef(np.sin(2 * np.pi * fr[:, i]), loc[:, i])[0, 1]
        print(f"  pixel phase {ax}: corr(err, cos/sin 2pi frac) {c:+.2f}/{s:+.2f}; on localisation part {cl:+.2f}/{sl:+.2f}")
    # ring-set changes
    sets = [tuple(sorted(f"{e['edge']}{'+' if e['pol'] > 0 else '-'}" for e in r["ells"])) for r in rows]
    changes = [i for i in range(1, len(sets)) if sets[i] != sets[i - 1]]
    jumps = np.hypot(*np.diff(err, axis=0).T)
    if len(changes):
        jc = jumps[np.array(changes) - 1]
        mask = np.ones(len(jumps), bool)
        mask[np.array(changes) - 1] = False
        print(f"  ring-set changes: {len(changes)}; |d err| at a change median {np.median(jc):.3f} vs no change {np.median(jumps[mask]):.3f}")
    for b in C.BANDS:
        m = np.array([C.band(x) == b for x in h])
        if m.any():
            print(f"  band {b}: n {m.sum()} |err| med {np.median(np.hypot(*err[m].T)):.3f} |geo| med {np.median(np.hypot(*geo[m].T)):.3f}"
                  f" |loc| med {np.median(np.hypot(*loc[m].T)):.3f}")


if __name__ == "__main__":
    main()
