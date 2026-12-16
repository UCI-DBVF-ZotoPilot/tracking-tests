# Accuracy pass 2: where the last 0.25 px went, what the literature offers, and how far to trust the renders

Date 2026-12-14. Prompt: `sim2real/docs/prompts/05-accuracy-pass-papers-and-trust-metric.md`. CPU only: no
render and no GPU job was started. Everything here re-uses the frames already rendered in
`frame_following/renders/` and `sim2real/work/renders/`.

## Plain-language summary (forwardable)

- **What was fixed.** Most of the remaining error on the 100 FPS descent had one systematic cause. The detector traced each painted ring edge with a brightness threshold. The sun lights one side
  of the payload's funnel more than the other, so on the bright side the white bands looked fatter.
  That pulled the inner and outer ring edges about 0.2-0.4 px apart in opposite directions. The detector
  now re-traces each ring at its point of steepest brightness change, which does not move with
  brightness. On the 601-frame descent the centre error dropped from 0.25 to 0.15 px (median), 0.43 to
  0.25 px (95th percentile) and 0.56 to 0.34 px (worst). That is 1.6 mm at 10 m and 0.3 mm at 2 m. The
  ID was still right on every frame. It costs about 0.4-0.7 ms more per tracked frame on the laptop.
- **What is left (~0.15 px).** It is not noise. Two things remain:
  - The painted rings sit at different heights on the funnel, so off-centre views see them slightly
    shifted against each other (parallax).
  - The outer ring edges still read 0.2-0.5 px off, because they are thin and border bright grass.
  - Removing both needs the detector to know which physical ring each ellipse is (ring labelling). That
    is a design decision, so it was prototyped here, not shipped.
- **How far can we trust these renders?** **A trust score of 0.66 out of 1, and an error bound per height.** This
  measures robustness, not proven realism: there is no real footage yet.
  - The renders say the centre is found to 0.19-0.29 px (95th percentile) at every height.
  - Moving each uncertain camera and material input across its plausible range moves that figure to
    at most **1.2 px at 4-10 m (8.5 mm at 7 m, 12 mm at 10 m)** and **0.4-0.55 px (≈1 mm) below 4 m**.
  - Detection never broke inside those ranges, and no wrong ID was ever produced.
  - Two inputs matter most:
    - **the near-infrared reflectance of the black plastic**: if it is ~22 % rather than the assumed
      5 %, the 9-10 m error reaches ~1 px;
    - **lens sharpness at range** (NIR focus): twice the modelled blur adds ~0.27 px at 4-10 m.
  - Four things could not be tested without rendering or capturing: render noise, the sky's
    brightness distribution, the drone's own shadow on the payload, and the sensor's spectral response.
    They are scored as "unknown".

## Part 1: where the accuracy was lost

Scripts: `scripts/diag.py` (per frame: every ellipse in the group, matched to its physical edge, against
the exact projection of that edge), `scripts/analyse_diag.py`, `scripts/proto_subpix.py`.

Each physical ring edge (plan radius r, height z on the funnel cone, measured from
`sim2real/assets/payload/meshes/payload_funnel_part2.ply`) was projected exactly: 720 points through the
calibrated K and distortion, then an ellipse fit. That splits each frame's error into two parts:
- **geometry**: where the exact ellipses of the edges found lie against truth;
- **localisation**: where each detected ellipse lies against its own exact ellipse.

| lead (prompt) | finding on the 601-frame descent (before fix 1) | verdict |
|---|---|---|
| Edge localisation (threshold contours) | **Dominant.** Inner band edges were fitted (+0.17, +0.11) px off their exact ellipses and outer edges (-0.38, -0.16) to (-0.55, -0.20) px, consistently across 601 frames. On the hover at nadir (geometry ≈ 0) the whole 0.32 px error is this. Cause: sun shading on the cone. The sun-facing NW wall is brighter, and a threshold at local mean + 0.5 sd places a brighter edge further out. | **Fixed (fix 1).** |
| Perspective bias of the circle's centre (eccentricity) | ≤ 0.10 px for every edge on every frame (max 0.098). | Negligible near nadir; not corrected. |
| Ring-height parallax (not in the prompt's list) | The painted edges sit at z = 0.39-0.43 m on the cone, and the floor ring at 0.31 m. Off nadir each edge's centre is up to 2.0 px from the axis point at the truth height. The median of the group then depends on which edges were found: **this is the "wave"**. Geometry part of the error: median 0.11 px at 4-10 m, 0.33-0.35 px below 3 m. | **Found, not fixed** (needs ring labelling: see below). |
| Lens distortion | The fit in distorted px vs refit in undistorted px: median 0.27 vs 0.25 px, max 2.20 vs 2.30 px (detector_eval, 214 poses). | Negligible (k1 0.04, small marker). |
| Pixel phase | Correlation of the error with cos/sin(2π · fractional true centre): \|r\| ≤ 0.05 in x and y on 601 frames. | None. |
| MJPEG | Sensor DN without MJPEG vs the measured table: p95 changes ≤ 0.04 px (perturbation sweep, `mjpeg` rows). | Negligible. |
| Ring set changing with height | 83 ring-set changes in 601 frames. The frame-to-frame error jump is 0.093 px at a change vs 0.074 px without. The set changes are what make the parallax part jump (red crosses in the plot). | Explained by the parallax row. |

![error vs height](error_vs_height.png)

## Fix 1: sub-pixel gradient-maximum refit (payload_vision 5830a6b)

Each group ellipse is refit on edge points found as the gradient maximum along its normals:
- 96 angles;
- ± clip(0.25 b, 0.75, 2) px;
- 0.25 px steps;
- a parabolic peak;
- the sign set by the edge's polarity;
- samples below 0.3 x the median peak dropped (code-sector gaps).

All ellipses of the group are sampled in one `cv2.remap`. A refit is rejected if its centre or axes move
further than the search window allows: points move at most `half`, so the ellipse can move at most
~half + 0.5 px. Without that check, one payload+shadow blob contour grew from 79 to 121 px, became the
tracker's "largest ring" and gave a 0.60 px outlier at 2 m.

`decode_id` still unwraps on the threshold-contour fits, kept in the new optional field
`Detection.ellipses_contour`. Its no-code ceilings were measured on those. The refit had tipped the
reference-ellipse choice on one plain-ring pose (payload_grass 7 m, 0.97 m off nadir: a 17.6 → 7.0 px)
and raised that pose's null margin from 0.20 to 1.95, against an accept threshold of 2.0. With the
contour fits, every ID score equals the pre-fix value. This is an additive field and is reversible. If
the decoder's ceilings are re-measured on refined ellipses, it can go.

Tests: `tests/test_payload_vision.py`, 20 passed.
- `test_subpixel_edges_remove_shading_bias`: synthetic shaded annuli. The threshold edges are off by
  > 0.1 px; the refit is < 0.06 px. It fails without the fix.
- `test_decoder_input_unchanged_by_subpixel_refit`: decoder scores are identical with the refit on and
  off, on an ID pose and on the plain-ring pose above.

### Before / after on the four sequences

Tracker as shipped (ROI after a full-frame acquisition). "Per-frame" is a full-frame `detect` on every
frame. ms: laptop, one thread (`cv2.setNumThreads(1)`), tracker only. On `descent_A7`, the 3 lower bands
are 0.15 s apart, so the tracker re-acquires at full frame (~165 ms). Source:
`data/eval_f0_baseline.json`, `data/eval_f1_subpix.json` (`scripts/evaluate.py`, `scripts/tables.py`).

| sequence | height m | frames | tracker before: median / p95 / max px | after | per-frame after | tracker ms before (median / max) | after | IDs correct before / after |
|---|---|---|---|---|---|---|---|---|
| descent100_full | all | 601 | 0.245 / 0.429 / 0.561 | **0.151 / 0.255 / 0.342** | 0.151 / 0.255 / 0.342 | 2.2 / 9.1 | 2.8 / 11.0 | 601 / 601 |
|  | 4-10 | 451 | 0.289 / 0.438 / 0.561 | **0.156 / 0.253 / 0.318** | 0.156 / 0.253 / 0.318 | 1.8 / 3.4 | 2.4 / 4.5 |  |
|  | 3-4 | 75 | 0.201 / 0.270 / 0.339 | **0.130 / 0.189 / 0.289** | 0.130 / 0.189 / 0.289 | 3.9 / 5.7 | 4.5 / 5.7 |  |
|  | 2.5-3 | 37 | 0.210 / 0.286 / 0.363 | **0.192 / 0.292 / 0.342** | 0.192 / 0.292 / 0.342 | 5.0 / 5.5 | 5.7 / 7.0 |  |
|  | 1.9-2.5 | 38 | 0.130 / 0.298 / 0.341 | **0.111 / 0.271 / 0.304** | 0.109 / 0.271 / 0.304 | 6.7 / 9.1 | 7.8 / 11.0 |  |
| descent_A7 | all | 40 | 0.249 / 0.408 / 0.458 | **0.138 / 0.230 / 0.295** | 0.138 / 0.230 / 0.295 | 1.5 / 1.6 | 1.9 / 2.5 | 40 / 40 |
|  | 4-10 | 30 | 0.292 / 0.412 / 0.458 | **0.137 / 0.236 / 0.295** | 0.137 / 0.236 / 0.295 | 1.5 / 1.6 | 1.9 / 2.5 |  |
|  | 3-4 | 5 | 0.217 / 0.247 / 0.252 | **0.143 / 0.147 / 0.148** | 0.143 / 0.147 / 0.148 | 168.8 / 170.2 | 165.8 / 167.5 |  |
|  | 2.5-3 | 2 | 0.219 / 0.252 / 0.256 | **0.196 / 0.205 / 0.206** | 0.196 / 0.205 / 0.206 | 166.0 / 168.4 | 170.1 / 171.5 |  |
|  | 1.9-2.5 | 3 | 0.070 / 0.108 / 0.112 | **0.053 / 0.108 / 0.114** | 0.053 / 0.108 / 0.114 | 162.9 / 164.8 | 164.2 / 165.2 |  |
| hover_A7 | all | 20 | 0.320 / 0.370 / 0.413 | **0.107 / 0.166 / 0.191** | 0.107 / 0.166 / 0.191 | 2.4 / 3.6 | 2.9 / 3.8 | 20 / 20 |
|  | 4-10 | 20 | 0.320 / 0.370 / 0.413 | **0.107 / 0.166 / 0.191** | 0.107 / 0.166 / 0.191 | 2.4 / 3.6 | 2.9 / 3.8 |  |
| descent100_A7_0p5s | all | 51 | 0.276 / 0.368 / 0.433 | **0.100 / 0.216 / 0.279** | 0.100 / 0.216 / 0.279 | 1.3 / 1.4 | 1.8 / 2.0 | 51 / 51 |
|  | 4-10 | 51 | 0.276 / 0.368 / 0.433 | **0.100 / 0.216 / 0.279** | 0.100 / 0.216 / 0.279 | 1.3 / 1.4 | 1.8 / 2.0 |  |

`detector_eval` (static renders, `scripts/deteval_with.py`; reports in `data/deteval_after_fix1.json`):

| set | centre median / max px before | after | IDs |
|---|---|---|---|
| payload_id_A5 | 0.43 / 1.19 | 0.32 / 1.28 | 18/18, unchanged |
| payload_id_A7 | 0.42 / 1.36 | 0.31 / 1.41 | 19/19, unchanged |
| payload_id_A9 | 0.40 / 1.11 | 0.27 / 0.80 | 18/18, unchanged |
| payload_grass (null set, plain rings) | 0.67 / 2.04 | 0.62 / 2.20 | 0/66 false IDs; max null margin 1.00, unchanged |
| payload_idx_extremes | 0.26 / 1.62 | 0.12 / 1.59 | 76/78, unchanged |
| payload_shadow_A9 | 0.16 / 0.80 | 0.08 / 0.87 | 8/8, unchanged |

The worst single pose got slightly worse (2.04 → 2.20 px, payload_grass far off nadir, where parallax
dominates).

**Cost for the 100 FPS budget.** ROI frames take +0.4 to +0.7 ms at the median (descent100_full
2.2 → 2.8 ms; 7.8 ms median and 11.0 ms max at 2 m, up from 6.7 / 9.1). Full frame is unchanged
(~160 ms). With the Orin Nano at 4-6x slower, the Python ROI path at 2 m would be ~30-50 ms at the median (up
to ~65 ms worst). That was already over the 10 ms budget at 2 m before this fix (6.7 ms x 4-6). The C++ port (README) remains the plan; the refit is
vectorised and ports to a single `remap` + `fitEllipse` per ring.

## Found but not fixed

1. **Ring-height parallax** (geometry part: median 0.11 px at 4-10 m, ~0.35 px below 3 m).
   `scripts/proto_parallax.py` corrects each ellipse to the truth height:
   `u_ref = pp + (u_e - pp) · D_e / (D_e + z_e - z_ref)`, with `D_e = f r / a` from the ring's own size.
   - On the exact projected ellipses it is right to ≤ 0.03 px.
   - On real fits, with labels from truth (an upper bound for labelling), it made things **worse**:
     median 0.151 → 0.258 px. The parallax had been partly cancelling the outer-edge localisation bias
     (item 2).
   - Dropping the rim and floor edges instead, without correction, helps low down: p95 at 2.5-3 m
     0.29 → 0.20 px, at 1.9-2.5 m 0.27 → 0.15 px. It hurts at altitude: max at 4-10 m 0.32 → 0.49 px,
     because only 2-3 edges are left.
   - **Both need the detector to label rings by size ratio** (README next step 1, also needed for
     range). That puts the payload's ring table inside the detector: a design decision for you.
2. **Outer band edges still read -0.2 to -0.5 px** (b1_out -0.20, b2_out -0.41, code_out -0.46 px
   along x), while inner edges are ~0 after the refit. Each outer edge is a narrow black strip next to a
   bright surface (the rim's 0.7 cm black lip, then NIR-bright grass), so two blurred edges overlap
   within ~1 px at 10 m. A 1-D gradient peak cannot separate them. Candidates from the literature:
   - partial-area-effect edges (Trujillo-Pino 2013), built for closely spaced edges;
   - fitting the dual conic to the gradients directly (Ouellet & Hébert 2009);
   - a band-midline centre (both edges of a band averaged), as WhyCon does with a filled segment.

   None was tried, for time. Ranked next steps:
   1. the dual-conic refit (drop-in for fix 1);
   2. band pairing (needs labels).
3. **The ROI timing at 2 m** (7.8 ms median here) is the budget risk, not the refit.

## Part 2: literature

See `sources.md`. Ideas adopted:
- the gradient-maximum sub-pixel edge (Devernay / IPOL 2017; CCTag's gradient-based refinement): fix 1;
- the detector-level sim-to-real gap (Elmquist, Serban & Negrut 2022; Chen & Negrut 2024 IPD): the
  basis of the trust metric;
- the component ablation (Elmquist et al. 2022): the perturbation harness.

Ideas checked and not needed:
- eccentricity corrections (Liebold & Maas 2024; Wang et al. 2019; arXiv:2403.04583): ≤ 0.1 px here;
- the coplanar concentric-circle constraint: our rings are not coplanar;
- hyper-accurate ellipse fits: point noise is not the limit.

## Part 3: trust metric

### What it measures, and what it can't

There is no real footage, so the gap between sim and real can't be measured. What can be measured is
how much the detector's result moves when each input we are unsure of moves across its plausible range.

This follows the literature in `sources.md`:
- judge a camera simulator by the **task algorithm's output** (centre error, detection, ID,
  continuity), not by pixel similarity (Elmquist, Serban & Negrut 2022; Chen & Negrut 2024);
- vary **one camera-model component at a time** (Elmquist et al. 2022).

The inputs and their status come from `sim2real/docs/sensor/PIPELINE_AUDIT.md`. So the metric is
**robustness and internal consistency, weighted by how unverified each input is**. It is not validated
realism. A real capture can still differ in ways no listed gap covers.

### Method

`scripts/perturb.py` takes each frame's `2_sensor_dn.png`, inverts the measured tone curve to the
linear signal, applies one gap at one level, re-applies the tone curve and the camera's measured MJPEG
table, and re-runs the shipped tracker on all 601 frames. It also runs per-frame detection on every
10th frame and the ID decoder on every 5th found frame.
- Re-encoding the unperturbed sensor image reproduces `3_mjpeg.png` bit for bit.
- Every gap's identity level reproduces the evaluation (median / p95 0.152 / 0.255 px).
- **All gaps except `tilt` are image-space approximations, labelled as such.** `tilt` is exact: a
  camera rotation is a homography (Lanczos resampling).
- `exposure` and `fullwell` were cross-checked against the **physically correct camera-stage
  renders** in `sim2real/work/renders/payload_idx_extremes` (AE target 50-240 DN, analog gain ×4-×30,
  at 2 and 10 m, re-detected with the fixed detector):
  - The image-space exposure approximation is **optimistic** for over-exposure: it cannot re-clip what
    the render already clipped. The physical renders lose one ID at AE 220 (A7 at 10 m, margin 1.9) and
    fail at AE 240. The exposure margin below uses the physical result.
  - Noise agrees: gain ×4 (the plausible full-well range) moves the max error from 0.11 to 0.17 px.
    Gain ×30 moves it to 0.53 px, with IDs all correct.

| gap (audit row) | status → weight c | what was varied (plausible range in bold) | p95 change in range, worst band | failure | margin |
|---|---|---|---|---|---|
| PSF / NIR focus (2, 3) | MISSING / extrapolated → 1.0 | blur σ × **1-2**, 3, 4, 6 | +0.27 px (4-10 m) at ×2 | ×4: 58 frames lost, IDs 78/109 | 2.0 (×4) |
| black / white paint NIR contrast (4, 5) | APPROXIMATE → 0.6 | payload black raised toward white by β **0-0.2**, 0.4, 0.6, 0.8 (β 0.2 ≈ black 22 %) | **+0.89 px (4-10 m) at β 0.2**: the 2-ellipse group at 9-10 m follows the rim edge | β 0.2: p95 1.10 px (accuracy). β 0.6: 50 frames lost | 1.0 (β 0.2) |
| exposure / AE outdoors (1, 9) | MISSING → 1.0 | signal × 0.25-**0.7-1.5**-3 (image); AE target 50-240 DN (physical) | +0.09 px (3-4 m) | physical: AE 220 rejects 1 ID at 10 m; AE 240 fails | 1.37 (AE 220, physical) |
| full well / conversion gain (6) | PLACEHOLDER → 1.0 | shot noise as full well / **1-4**, 8, 16, 32 | +0.02 px | none | ≥ 2.5 |
| vignetting (11) | MISSING → 1.0 | falloff **0-0.4** at the corner, 0.6 | +0.03 px | none | ≥ 1.5 |
| MJPEG quality | MEASURED → 0.1 | measured table, none, **q90, q50**, q30, q15 | +0.03 px | none | ≥ 1.7 |
| shadow darkness (7) | APPROXIMATE → 0.6 | payload signal below its median × **1-0.5**, 0.3 (crude) | +0.15 px (3-4 m) | none | ≥ 1.7 |
| camera tilt (8) | not modelled → 1.0 | rotation **0-10°**, 15° (exact) | +0.22 px (1.9-2.5 m) | none | ≥ 1.5 |
| render noise (10), sky distribution (7), drone shadow (13), QE shape | untestable here → 1.0 / 0.6 | needs a render or capture | - | - | - |

"Failure" means any of: a lost tracker frame, a per-frame miss, a wrong ID, < 90 % of decoded frames
accepted, or p95 > 1 px. Margin = severity of the first failing level / severity of the plausible
extreme. Severity is |log level| for multiplicative gaps and |level − nominal| otherwise. "≥" means no
failure up to the largest level tested.

### Definitions

- **Uncertainty bound per height band b:**
  `[p95_sim(b) − RSS_g d⁻_g(b),  p95_sim(b) + sqrt(Σ_g d⁺_g(b)² + 0.086²)]`.
  - d±_g(b) is the largest rise or fall of the tracker's centre-error p95 in band b over the levels
    inside gap g's plausible range.
  - 0.086 px is the calibration RMS (MEASURED).
  - RSS treats the gaps as independent; the linear sum is given as a pessimistic alternative.
- **Trust score:** `T = 1 − mean_g (c_g · s_g)` over the 12 gaps.
  - c_g is the status weight: MEASURED 0.1, CITED 0.3, APPROXIMATE 0.6, PLACEHOLDER / MISSING /
    not modelled 1.0.
  - `s_g = min(1, max_b d⁺_g(b) / 0.5 px + 1[failure inside the plausible range] + 0.5 · 1[a failure seen at margin < 2])`.
  - Untestable gaps get s = 0.5 ("unknown").
  - T = 1 would mean every input is measured and the detector is insensitive to all of them. T = 0
    would mean every input is unverified and each could break the result.

### Value (`trust.json`)

**T = 0.655.**

| height m | sim p95 px | real-camera p95 bound px (RSS) | pessimistic (linear sum) px | bound in mm (band middle) |
|---|---|---|---|---|
| 4-10 | 0.253 | 0.23 - 1.19 | 1.58 | 1.7 - 8.5 |
| 3-4 | 0.189 | 0.16 - 0.42 | 0.74 | 0.5 - 1.4 |
| 2.5-3 | 0.292 | 0.17 - 0.47 | 0.65 | 0.4 - 1.2 |
| 1.9-2.5 | 0.271 | 0.13 - 0.55 | 0.83 | 0.2 - 1.1 |

Contributions to 1 − T (c·s):

| gap | exposure | contrast | psf | render noise | drone shadow | tilt | sky | QE | shadow | vignette | fullwell | mjpeg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| c·s | 0.68 | 0.60 | 0.54 | 0.50 | 0.50 | 0.44 | 0.30 | 0.30 | 0.18 | 0.07 | 0.04 | 0.005 |

Reliability: inside every plausible range, the tracker never lost a frame and **no wrong ID was
produced at any level of any gap**, even far outside the ranges. Detection and ID first fail at:
- blur ×4;
- β 0.6 (black ≈ 40 %);
- physical AE 220-240 DN at 10 m.

The 4-10 m bound is wide because of one mechanism. At 9-10 m the group often holds only two ellipses
(the rim and the hole), so the median is a mean, and the rim edge depends on the thin black lip between
the white code and NIR-bright grass. Requiring ≥ 3 ellipses, or dropping the rim edge once rings are
labelled, would shrink it. Both are detector design changes.

## What would raise the trust most

Ranked by how much of 1 − T each closes, and how cheaply.

1. **Outdoor capture of the printed payload and a grey card with the B0332, in sun over grass**
   (audit rows 1, 4, 5, 6, 9).
   - It measures:
     - the black plastic's and the paint's NIR reflectance, the largest bound term (+0.89 px at
       9-10 m);
     - the exposure the AE settles at in full sun (the physical failure is at AE 220-240);
     - the electron scale.
   - Add frames with an 850/940 nm LED for the NIR reflectance alone.
   - Closes contrast + exposure + fullwell: their status weight drops to MEASURED (0.1), so T 0.655 → 0.750.
   - **~2 h on site plus ~2 h analysis**; capture scripts exist (`s2r.measure.*`, prompt 02).
2. **Slanted edge at 3, 5 and 10 m outdoors, and under 850/940 nm light** (rows 2, 3). It replaces
   the extrapolated PSF and the unknown NIR focus shift, the second-largest bound term (+0.27 px at
   ×2 blur).
   - T → 0.791 together with item 1.
   - **~1-2 h capture, ~1 h fitting** (the `edge_sharpness` fit exists).
3. **A short real hover/descent clip over the payload, 2-10 m**, with height from the tape and the
   flight log. This is the only item that turns this robustness score into a measured sim-to-real gap
   (Chen & Negrut's IPD):
   - run the same tracker on real frames;
   - compare its error spread per height band with these bounds.
   - **~half a day** including setup; no new code.

Cheapest render-only item, for when you allow rendering: **re-render 4 frames of `descent100_full`
at 512 spp** (2 at 10 m, 2 at 2 m; ~80 s each on the GPU, ~6 min with start-up). That closes the
render-noise gap (row 10). Expected effect on T: 0.655 → 0.692 alone (0.828 with items 1 and 2), plus confirmation that 128 spp isn't biasing
the edges.

## Files

- `scripts/common.py`: sequence loading, truth, the payload's edge table (radius, height) from the mesh.
- `scripts/diag.py`, `scripts/analyse_diag.py`: per-edge error decomposition.
- `scripts/proto_subpix.py`: the prototype of fix 1 (before it went into payload_vision).
- `scripts/proto_parallax.py`: the parallax-correction prototype (not shipped).
- `scripts/evaluate.py`, `scripts/tables.py`, `scripts/plot.py`: before/after on the four sequences.
- `scripts/deteval_with.py`: runs `detector_eval/run_eval.py` with DetectorConfig overrides (baseline).
- `scripts/perturb.py`: **the perturbation harness** (any sequence: `python perturb.py <sequence>`).
- `scripts/trust.py`: **the trust computation** → `trust.json`.
- `data/`: eval, diag and perturbation outputs (JSON) and logs.
