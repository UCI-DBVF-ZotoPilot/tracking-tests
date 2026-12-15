# Ring labelling with a tilted camera (2026-12-15)

payload_vision 69c137d (`gravity_cam`: tilt-aware `centre_labelled`) and 972a314 (with an attitude the
Tracker drops a depth prior that labels nothing). Request: the flight-noise result
(`../flight_noise/render_result.md`, tracking_tests b10c455) found `centre_labelled` worse than `centre` on the
tilted moderate descent. CPU only; no renders.

## What was wrong

1. `rings.labelled_centre` moved every labelled edge toward the principal point, the image of the payload axis
   only for a nadir camera. Now, with the gravity direction in camera coordinates, every labelled ellipse is
   back-projected onto its own level plane (exact 3D circle centre, including the shift of a tilted circle's
   ellipse centre), moved up the vertical to the 0.405 m plane and projected. With gravity (0, 0, 1) this is
   the nadir formula. The vanishing-point version proposed in the flight-noise note (scratch test) gave the
   same accuracy above 4 m (0.090 vs 0.092 px median); the back-projection is exact for nearby, steep views.
2. The 0.75 px shift guard compared with `centre`, which under tilt sits ~1 px from the axis at 2 m. With an
   attitude it compares with `centre` minus the model's own offset (median ellipse centre - axis point).
3. Below 4 m the flight-noise "on" run labelled nothing, but not because of the guard: at f357 (5.1 m) the ring
   re-entered the image with two ring sizes; they were mislabelled (depth 7.2 vs 4.7 m), and the tracker kept
   that prior for good, rejecting every later frame. With an attitude it now drops a prior that labels nothing.
   Without an attitude it is kept as before (requested: no-attitude outputs unchanged), although the rule
   changed nothing on the four nadir sequences either.

## Results (tracker, median / p95 / max px; `scripts/evaluate.py`, data/eval_<tag>.json)

Moderate descent (`descent_noisy_moderate_s1`, 601 frames, 494 found in every run, IDs 490 accepted / 0 wrong):

| height | labelling off (`noisy_off`) | on, no attitude (`noisy_lab`) | on, `gravity_cam` (`noisy_lab_att`) |
|---|---|---|---|
| all | 0.279 / 0.662 / 0.987 | 0.387 / 0.850 / 0.987 | **0.049 / 0.229 / 0.987** |
| 4-10 m (333) | 0.256 / 0.440 / 0.622 | 0.423 / 0.853 / 0.963 | 0.067 / 0.215 / 0.713 |
| 3-4 m (80) | 0.210 / 0.312 / 0.326 | same as off | 0.032 / 0.069 / 0.085 |
| 2.5-3 m (38) | 0.400 / 0.513 / 0.598 | same as off | 0.033 / 0.306 / 0.319 |
| 1.9-2.5 m (43) | 0.676 / 0.896 / 0.987 | same as off | 0.024 / 0.053 / 0.987 |

The 0.68 px at 2 m was the cone geometry, as the flight-noise note said: with the attitude it is 0.024 px.

Four nadir sequences, `centre_labelled` (gravity from pose.json, i.e. (0, 0, 1)):

| sequence | no attitude (`lab_noatt_recheck` = `lab_default`) | `gravity_cam` (`lab_att`) |
|---|---|---|
| descent100_full | 0.054 / 0.253 / 0.553 | 0.054 / 0.253 / 0.553 |
| descent_A7 | 0.056 / 0.227 / 0.266 | 0.056 / 0.227 / 0.266 |
| hover_A7 | 0.040 / 0.067 / 0.084 | 0.040 / 0.067 / 0.084 |
| descent100_A7_0p5s | 0.146 / 0.354 / 0.536 | 0.146 / 0.354 / 0.536 |

- No attitude: every field of `eval_lab_noatt_recheck.json` (errors per frame, methods, IDs) equals
  `eval_lab_default.json` except timings.
- With the attitude: per-frame errors differ by <= 1e-4 px, same frames found, IDs all correct (712/712).
- Cost (sequential runs, ROI median): +0.3-0.4 ms (descent100_full 2.6 -> 3.1 ms, hover_A7 3.2 -> 3.5 ms).

## Still open

- f357-358 (ring re-entering, two sizes): mislabelled, 0.68-0.71 px (centre 0.59-0.62). Not caught by the
  guard; the prior drop limits it to two frames. Requiring 3+ ring sizes for a prior-less labelling fixed the
  4-10 m max (0.713 -> 0.622) in a scratch test; not implemented.
- f599 (1.97 m): no labels, falls back to `centre` (0.987 px).
- 2.8-3.0 m (f520-535): 0.25-0.32 px, about `centre`'s error there; not investigated.
- Dropping a prior that labels nothing could also apply without an attitude (no change on the nadir runs).
- The truth for these renders has no magnification term (optics_image_scale 1, sim2real 62205bc).
