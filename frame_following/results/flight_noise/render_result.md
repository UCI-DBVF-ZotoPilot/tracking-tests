# Flight-noise renders: smoke + moderate descent (2026-12-14/15)

Approved by the user: render plan steps 0 and 1 only ("Yes, smoke + descent"). Steps 2-5 are not run.
Renderer: sim2real 62205bc (optics fix; pose.json `optics_image_scale` = 1 on every frame), truth
tracking_tests 1bc6db5, payload_vision d9c7303. Render frames are not versioned (`renders/` is ignored);
logs `renders_descent_noisy_moderate_s1_smoke3_20261214_231704.log`, `renders_descent_noisy_moderate_s1_20261214_231946.log`.

## Render

| | smoke3 (frames 0, 28, 600) | descent_noisy_moderate_s1 (601 frames) |
|---|---|---|
| device | `--gpu` on every [render] line, gpucheck in every [timing] | same (601/601) |
| PBRT_MAX_SAMPLES | 327680 (282240 queue slots, lint 4.76 GiB) | same |
| GPU peak | 3494-3500 MiB | 3500 MiB max |
| pbrt per frame | 15.9 / 15.7 s at 18-21 deg roll, 12.8 s at 2 m | mean 14.7 s, max 15.9 s (nadir descent100_full: ~13.3 s) |
| wall per frame | ~21.5 s | 20.1 s (23:20:22 -> 02:41:13, 3 h 21 min) |
| host gate | OK (10.1 GiB commit free) | OK throughout |
| System log since boot (nvlddmkm, WHEA, Kernel-Power, BugCheck) | 0 events before | 0 events after |

First launch refused by the host gate before pbrt: the plan's command omitted the `PBRT_MAX_SAMPLES=327680`
that descent100_full had set (est. 8.50 GiB at the default cap). Fixed by setting it; see the failure log.

## Smoke: truth on tilted pixels

`check_smoke_edges.py` matches every detected ellipse to its own physical edge's projection (mesh heights):
worst detected - predicted centre offset **0.24 px** (frames at 18.0/21.0 deg roll, 9.7-10 m; and 2 m at
9 deg roll, -12.9 deg pitch). Truth and the tilted camera pose agree with the renders. `smoke3_edges.png`:
predicted edges green, detected red, truth cross.

Tracker (run_tracking.py, 3 frames): 3/3 found, errors 0.21 / 0.46 / 1.00 px, ID 7 accepted on all 3.
The 1.0 px at 2 m is not a truth error: off nadir the edges' centres (cone heights 0.31-0.43 m) image at
different points (f0600: b1/b2 edges 0.9-1.2 px from truth, floor ~4.4 px), and Detection.centre is their median.

## Moderate descent: lock loss and re-acquisition (`track_noisy.py`)

Visibility from truth: outer ring (code_out edge) fully in view 0-245 and 362-600; ring centre out of the
image 258-353 (96 frames, as predicted by the generator).

| | labelling off (shipped) | labelling on (`label_rings`, calibrated camera) |
|---|---|---|
| found | 494 / 601, wrong 0 | 494 / 601, wrong 0 |
| last found / lost at | 249 / 250 (ring cut since 246; centre still 6 px inside the top edge) | same |
| re-acquired | 357, full-frame search, 0.59 px (centre back in view at 354; ring still cut until 362) | 357, 0.73 px |
| gap | 107 frames (1.07 s), 0 detections while the centre was out of view | same |
| ring cut, centre in view (20 frames) | 9 found, median 0.37 px | 9 found |
| ID | 490 accepted, 0 wrong | same |
| error, all found | 0.279 / 0.662 / 0.987 px (median / p95 / max) | 0.387 / 0.851 / 0.987 |

Error by height (median / p95 / max px):

| height | n | off | on | labelling method |
|---|---|---|---|---|
| 4-10 m | 333 | 0.256 / 0.440 / 0.622 | 0.423 / 0.853 / 0.963 | inner 128, pair 73, none 132 |
| 3-4 m | 80 | 0.210 / 0.312 / 0.326 | same | none 80 |
| 2.5-3 m | 38 | 0.400 / 0.513 / 0.598 | same | none 38 |
| 1.9-2.5 m | 43 | 0.676 / 0.897 / 0.987 | same | none 43 |

Findings:
- No false locks: the tracker drops out cleanly 4 frames after the ring starts leaving the image and
  re-acquires 3 frames after the centre returns, with the correct ID.
- Tilt costs accuracy at low height: 0.68 px median at 2 m vs 0.03-0.3 px on the nadir sequences. Cause:
  cone parallax (smoke check above), not truth.
- Ring labelling is worse on tilted frames and should stay off for tilted cameras until fixed:
  `rings.labelled_centre` moves each edge to z_ref along the line through the principal point, which is the
  image of the payload axis only for a nadir camera. Below 4 m the shift guard (`label_max_shift_px` 0.75)
  rejects every frame, so "on" falls back to `centre`; above 4 m the labels pass and add bias. Fix: use the
  vanishing point of the vertical (from the camera attitude) instead of the principal point.
