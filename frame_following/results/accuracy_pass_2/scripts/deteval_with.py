"""Run detector_eval/run_eval.py with DetectorConfig overrides (e.g. the pre-fix baseline), by swapping
the default config of payload_vision's detect() and Tracker before the eval imports them.

    python deteval_with.py subpixel_edges=False -- --out <dir> --reps 1
"""
from __future__ import annotations

import runpy
import sys
from dataclasses import replace

import payload_vision.config as pc
from payload_vision import DetectorConfig
from payload_vision.tracker import Tracker

args = sys.argv[1:]
cut = args.index("--") if "--" in args else len(args)
over = {}
for it in args[:cut]:
    k, v = it.split("=", 1)
    cur = getattr(DetectorConfig(), k)
    over[k] = (v.lower() in ("1", "true")) if isinstance(cur, bool) else type(cur)(v)
cfg = replace(DetectorConfig(), **over)
D = sys.modules["payload_vision.detect"]
D.detect.__defaults__ = (cfg,)
Tracker.__init__.__defaults__ = (cfg,) + Tracker.__init__.__defaults__[1:]
print("DetectorConfig overrides:", over)
from pathlib import Path  # noqa: E402

run_eval = Path(__file__).resolve().parents[4] / "detector_eval" / "run_eval.py"
sys.argv = [str(run_eval)] + args[cut + 1:]
sys.path.insert(0, str(run_eval.parent))
runpy.run_path(str(run_eval), run_name="__main__")
