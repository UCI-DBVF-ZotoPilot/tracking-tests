"""validation_07 Part 2: re-run accuracy_pass_2's evaluate.run_seq (shipped Tracker) on the four nadir
sequences + descent_noisy_moderate_s1 with given DetectorConfig overrides; writes data/eval_<tag>.json.

    python eval_cfg.py --tag lab_min3 --labelled --attitude --set label_min_sizes_no_prior=3

--attitude passes gravity_cam from pose.json on every frame (nadir frames: (0, 0, 1)-like, unchanged
outputs to 1e-4 px per tilt_result.md).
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
from payload_vision import DetectorConfig  # noqa: E402

SEQS = C.SEQUENCES + ("descent_noisy_moderate_s1",)


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    cv2.setNumThreads(1)
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--seqs", default=",".join(SEQS))
    ap.add_argument("--labelled", action="store_true")
    ap.add_argument("--attitude", action="store_true")
    a = ap.parse_args()
    cfg = replace(DetectorConfig(), **({"label_rings": True} if a.labelled else {}), **E.parse_set(a.set))
    res = {"tag": a.tag, "set": a.set, "labelled": a.labelled, "attitude": a.attitude, "sequences": {}}
    for s in a.seqs.split(","):
        r = E.run_seq(s, cfg, False, labelled=a.labelled, attitude=a.attitude)["tracker"]
        res["sequences"][s] = r
        print(f"{a.tag} {s:26s} all {r['all']} ID {r['id_accepted']} wrong {r['id_wrong']} {r.get('methods', '')}")
        for b in C.BANDS:
            if b in r:
                print(f"      {b:8s} {r[b]}")
    p = HERE.parent / "data" / f"eval_{a.tag}.json"
    p.write_text(json.dumps(res, indent=1, default=str))
    print("->", p)


if __name__ == "__main__":
    main()
