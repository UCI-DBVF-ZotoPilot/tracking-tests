# Ring labelling: result (2026-12-14)

Implemented in payload_vision 8a5e7ec (`DetectorConfig.label_rings`, off by default), after the render
geometry fix (sim2real 62205bc, truth tracking_tests 1bc6db5). Plan: `labelling_plan.md`.

**Update:** the 4 m limit is lifted (user, 2026-12-14): `label_max_depth_m` now defaults to no limit, so
the labelled centre is used at every height; labelling itself stays off by default. The re-run with the
new default (`data/eval_lab_default.json`) reproduces the "no limit" column exactly, IDs 712/712 correct.

Tracker on the four sequences, median / p95 / max px against the corrected truth
(`python scripts/evaluate.py --tag lab_4m --labelled`, `... --tag lab_nolimit --labelled --set label_max_depth_m=100`):

| sequence | `centre` (eval_f1_scaled) | `centre_labelled`, 4 m limit (lab_4m) | no limit (lab_nolimit) |
|---|---|---|---|
| descent100_full | 0.127 / 0.514 / 0.601 | 0.075 / 0.511 / 0.601 | 0.054 / 0.253 / 0.553 |
| ... 4-10 m | 0.143 / 0.518 / 0.601 | 0.143 / 0.518 / 0.601 | 0.070 / 0.265 / 0.553 |
| ... 3-4 m | 0.075 / 0.122 / 0.144 | 0.028 / 0.061 / 0.072 | 0.029 / 0.057 / 0.072 |
| ... 2.5-3 m | 0.235 / 0.333 / 0.352 | 0.031 / 0.053 / 0.063 | 0.031 / 0.053 / 0.063 |
| ... 1.9-2.5 m | 0.285 / 0.559 / 0.563 | 0.032 / 0.102 / 0.302 | 0.032 / 0.102 / 0.302 |
| descent_A7 | 0.134 / 0.471 / 0.589 | 0.074 / 0.471 / 0.589 | 0.056 / 0.227 / 0.266 |
| hover_A7 (5 m) | 0.054 / 0.093 / 0.106 | 0.054 / 0.093 / 0.106 | 0.040 / 0.067 / 0.084 |
| descent100_A7_0p5s | 0.467 / 0.590 / 0.608 | 0.467 / 0.590 / 0.608 | 0.146 / 0.354 / 0.536 |

- IDs correct on every frame in every run. detector_eval with defaults: identical to fix 1 except timings.
- ROI time, descent100_full median / max: 2.1 / 8.2 ms -> 2.7 / 8.7 ms with labelling.
- Methods used (no limit, descent100_full): pair 394, inner 204, none 3.
- The 4 m limit was the first default, chosen when the far-range numbers were still measured against the
  magnified truth. Without it every sequence and band is better, so it was lifted.
- Open: above ~4 m usually only inner edges are labelled ("inner"), keeping their ~0.1 px bias; the
  1.9-2.5 m max (0.302 px) is one frame.
