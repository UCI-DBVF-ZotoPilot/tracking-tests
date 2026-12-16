# Frame following: descent100_full

601 frames, t 0.00-6.00 s, height 10.0 -> 2.0 m, 128 spp, rings `0.055:0.075,0.095:0.125,0.130:0.148@k7`, true ID k = 7. A found centre more than 10 px from truth counts as wrong.

| run | found / frames | wrong | centre error median / max px | modes | ms median (ROI) | ID frames accepted (wrong) | vote final | vote right from frame | longest gap |
|---|---|---|---|---|---|---|---|---|---|
| tracker | 601 / 601 | 0 | 0.25 / 0.56 | {'full': 1, 'roi': 600} | 2.0 (2.0) | 601 (0) | 7 | 0 | 0 |
| tracker_cv | 601 / 601 | 0 | 0.24 / 0.56 | {'full': 1, 'roi': 600} | 1.8 (1.8) | 601 (0) | 7 | 0 | 0 |
| per_frame | 601 / 601 | 0 | 0.25 / 0.56 | {'full': 601} | 158.8 (None) | 601 (0) | 7 | 0 | 0 |


Rendered: every frame a full pbrt render (no keyframe reprojection; sim2real speed-up steps 1-3 only),
194.9 min for 601 frames (19.5 s/frame, RTX 5080 Laptop, PBRT_MAX_SAMPLES 327680). The 601-frame
sheet from `run_tracking.py` (72 MB) stays local in `renders/descent100_full/contact_sheet_all601.png`.

Tracker fix (payload_vision 6960e90). The first run, with the shipped tracker, drifted from the
full-frame answer below ~3.6 m (13 frames over 1 px, worst 1.81 px at 2.49 m), where the ROI starts
being downscaled. Two causes: the downscaled crop was not a multiple of the factor, so the map back to
frame pixels was off by w / (w // s) (a bug), and downscaling 40-80 px rings costs precision. With the
fix the tracker equals per-frame detection on every height band:

| height m | frames | tracker before (median / 95%) | tracker now | per_frame | tracker ms now (median / max) |
|---|---|---|---|---|---|
| 10 - 4 | 450 | 0.29 / 0.44 | 0.29 / 0.44 | 0.29 / 0.44 | 1.0 / 2.6 |
| 4 - 3 | 75 | 0.29 / 0.60 | 0.20 / 0.27 | 0.20 / 0.27 | 2.6 / 3.1 |
| 3 - 2.5 | 38 | 0.34 / 0.72 | 0.21 / 0.28 | 0.21 / 0.28 | 3.4 / 3.6 |
| 2.5 - 2 | 38 | 0.83 / 1.66 | 0.13 / 0.30 | 0.11 / 0.31 | 5.0 / 8.1 |

(ms: laptop CPU, tracker only, excluding the first full-frame acquisition.)

![error vs height](error_vs_height.png)

![every 30th frame and the tracker's worst (green: true centre)](contact_sheet.png)
