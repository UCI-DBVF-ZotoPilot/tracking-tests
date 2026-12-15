"""Research pass 3 prototype (no package change): drop the b2_out label when the 5 mm black gap between
b2_out (r 12.5 cm) and code_in (13.0 cm) images narrower than GAP px, so the band-b2 midline is not built
on an outer edge that blur pulls towards the bright code band. Monkeypatches rings.label_edges, then runs
eval_cfg's sequences with label_rings + attitude.

    python proto_gap.py --gap 2.0 --tag gap2
"""
from __future__ import annotations

import argparse
import json
import sys
from dataclasses import replace
from pathlib import Path

import cv2

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "accuracy_pass_2" / "scripts"))
import common as C  # noqa: E402
import evaluate as E  # noqa: E402
from payload_vision import DetectorConfig, rings  # noqa: E402

SEQS = C.SEQUENCES + ("descent_noisy_moderate_s1",)


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    cv2.setNumThreads(1)
    ap = argparse.ArgumentParser()
    ap.add_argument("--gap", type=float, required=True)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--seqs", default=",".join(SEQS))
    a = ap.parse_args()
    orig = rings.label_edges

    def patched(ells_u, pol, f_px, geom, cfg=DetectorConfig(), depth_prior_m=None):
        labs = orig(ells_u, pol, f_px, geom, cfg, depth_prior_m)
        if any(labs):
            d = rings.plane_depth(tuple(ells_u), labs, f_px, geom)
            if d is not None:
                gap_px = f_px * (geom.edge("code_in").r_m - geom.edge("b2_out").r_m) / d
                if gap_px < a.gap:
                    labs = [None if n == "b2_out" else n for n in labs]
        return labs

    rings.label_edges = patched           # payload_vision.detect calls rings.label_edges at call time
    cfg = replace(DetectorConfig(), label_rings=True)
    res = {"tag": a.tag, "gap_px": a.gap, "sequences": {}}
    for s in a.seqs.split(","):
        r = E.run_seq(s, cfg, False, labelled=True, attitude=True)["tracker"]
        res["sequences"][s] = r
        print(f"{a.tag} {s:26s} all {r['all']} ID {r['id_accepted']} wrong {r['id_wrong']} {r.get('methods', '')}")
        for b in C.BANDS:
            if b in r:
                print(f"      {b:8s} {r[b]}")
    (HERE.parent / "data" / f"eval_{a.tag}.json").write_text(json.dumps(res, indent=1, default=str))


if __name__ == "__main__":
    main()
