# Frame following: descent100_full

601 frames, t 0.00-6.00 s, height 10.0 -> 2.0 m, 128 spp, rings `0.055:0.075,0.095:0.125,0.130:0.148@k7`, true ID k = 7. A found centre more than 10 px from truth counts as wrong.

| run | found / frames | wrong | centre error median / max px | modes | ms median (ROI) | ID frames accepted (wrong) | vote final | vote right from frame | longest gap |
|---|---|---|---|---|---|---|---|---|---|
| tracker | 601 / 601 | 0 | 0.3 / 1.81 | {'full': 1, 'roi': 600} | 1.6 (1.6) | 601 (0) | 7 | 0 | 0 |
| tracker_cv | 601 / 601 | 0 | 0.3 / 1.9 | {'full': 1, 'roi': 600} | 1.6 (1.6) | 601 (0) | 7 | 0 | 0 |
| per_frame | 601 / 601 | 0 | 0.25 / 0.56 | {'full': 601} | 130.2 (None) | 601 (0) | 7 | 0 | 0 |


Rendered: every frame a full pbrt render (no keyframe reprojection; sim2real speed-up steps 1-3 only),
194.9 min for 601 frames (19.5 s/frame, RTX 5080 Laptop, PBRT_MAX_SAMPLES 327680). The 72 MB
601-frame sheet from `run_tracking.py` stays local in `renders/descent100_full/contact_sheet_all601.png`.

Centre error by height (median / 95th percentile, px):

| height m | frames | tracker | per_frame |
|---|---|---|---|
| 10 - 7 | 225 | 0.32 / 0.45 | 0.32 / 0.45 |
| 7 - 4 | 225 | 0.22 / 0.39 | 0.22 / 0.39 |
| 4 - 3 | 75 | 0.29 / 0.62 | 0.20 / 0.27 |
| 3 - 2.5 | 38 | 0.34 / 1.55 | 0.21 / 0.30 |
| 2.5 - 2 | 38 | 0.83 / 1.67 | 0.11 / 0.31 |

Above 3.6 m the tracker (ROI mode) and per-frame detection agree frame for frame. Below ~3.6 m, as
the payload grows, the ROI path drifts from the full-frame answer (13 frames over 1 px, worst
1.81 px at 2.49 m), while full-frame detection on the same images stays under 0.31 px. ID 7 on
every frame in every run; nothing lost.

![error vs height](error_vs_height.png)

![every 30th frame and the tracker's worst (green: true centre)](contact_sheet.png)
