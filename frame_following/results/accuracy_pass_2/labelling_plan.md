# Ring labelling in payload_vision: plan (2026-12-14)

> **Update, same day (implemented).** Section 4's "6.5 mm higher" was not a height: the twin's optics stage
> magnified every render by 0.3 % (sim2real ab9e40d fixes it; tracking_tests 0275a8d puts the legacy scale
> into the truth). With it, the band edges sit at the mesh heights (within 0.6 mm), so the shipped geometry
> uses the mesh, not mesh + 6.5 mm. The numbers in sections 2 and 3 were measured against the old truth
> and are superseded by `labelling_result.md`.

Status: **plan only, nothing in payload_vision changed.** Approve the design choices in section 5 before
implementation. Numbers below are from existing `descent100_full`, `descent_A7`, `hover_A7` and
`descent100_A7_0p5s` renders (CPU only, no rendering). Scripts: `scripts/label_feasibility.py`,
`scripts/fit_edge_heights.py`. Raw tables: `data/labelling_*.md`.

## 1. Why labelling

After fix 1 (sub-pixel refit, payload_vision 5830a6b), the detector's centre is the median of every ring
edge's ellipse centre. Two systematic errors are left, and both need to know *which physical edge* each
ellipse is:

* **Ring-height parallax.** Edges sit between z 0.39 and 0.43 m on the funnel cone. Off nadir, each edge's
  centre lies on the image of the payload axis at its own height. The median picks a different mix of
  heights as rings come and go, which is the "wave" in `error_vs_height.png`.
* **Outer/inner edge bias.** Inner (dark→bright) edges and outer (bright→dark) edges of a white band
  still read up to 0.2-0.5 px apart, in opposite directions. The midline of a band, the mean of its
  two edges, cancels this.

## 2. What the experiment measured

Estimators, all computed from the same tracker detections:
* `median`: today's centre.
* `pair_par`: band midlines, each corrected for its height to the truth plane, then the median over bands.
  It needs both edges of at least one band.
* `hybrid`: `pair_par` when a band pair is labelled, otherwise today's centre.

Each estimator is tested with oracle labels (matched to the projected truth edges) and with a real
labeller.

Centre error p95 / max px, every frame. "prior labeller" = section 3's labeller with a 5 % noisy height
prior; edge heights = mesh + 6.5 mm (section 4).

| sequence, height band | today (`median`) | `hybrid`, oracle labels | `hybrid`, prior labeller |
|---|---|---|---|
| descent100_full, all | 0.255 / 0.342 | 0.230 / 0.318 | 0.249 / 0.318 |
| ... 4-10 m | 0.253 / 0.318 | 0.236 / 0.318 | 0.253 / 0.318 |
| ... 3-4 m | 0.189 / 0.289 | 0.144 / 0.167 | 0.172 / 0.187 |
| ... 2.5-3 m | 0.292 / 0.342 | 0.096 / 0.112 | 0.096 / 0.112 |
| ... 1.9-2.5 m | 0.271 / 0.304 | 0.189 / 0.214 | 0.189 / 0.195 |
| descent_A7, all | 0.230 / 0.295 | 0.204 / 0.295 | 0.230 / 0.295 |
| hover_A7 (5 m) | 0.166 / 0.191 | 0.116 / 0.120 | 0.166 / 0.191 (no pair labelled) |
| descent100_A7_0p5s (≥ 4 m) | 0.216 / 0.279 | 0.216 / 0.279 | 0.216 / 0.279 |

* Below 4 m the prior labeller matches the oracle almost exactly. The worst band, 2.5-3 m, drops from
  0.29 to 0.10 px p95.
* **The labeller never made a frame worse** (max 0.318 vs today's 0.342; the fallback carries every
  frame it cannot label).
* Above 4 m it gains nothing yet: the oracle finds band pairs in about half of those frames and on the
  hover (0.166 → 0.116 px p95), but the real labeller does not. This is the next labeller improvement:
  it mislabels 189 of 2518 ellipses, nearly all at ≥ 3 m.
* **With the raw mesh heights the labelled estimator is worse than today** (descent100_full p95 0.398,
  2.5-3 m 0.47 px). This also explains why the accuracy-pass-2 parallax prototype, which used the mesh
  heights, made things worse.

## 3. The labeller that works

Size alone is ambiguous. The radii 12.5 / 13 / 14.8 cm and 7.5 / 9.5 cm give similar ratios, and the
refit yields two near-identical ellipses per edge (the two contours of one threshold blob). A
pure size-ratio labeller agrees with the oracle on 62 % of ellipses (stride 5). Even with steps 1-3 below but no height prior, agreement is only 71 % (all frames). It mislabels
whole groups at 2-4 m, which gives 1.3-1.8 px errors: much worse than not labelling.

What fixes it, in order of effect:
1. **Merge near-duplicates first:** ellipses whose a differ by < 1.5 % share one label.
2. **Edge polarity:** whether the image gets brighter going outward across the ellipse. It is sampled
   ±1.5 px along the normal. It separates rising edges (floor_in, b1_in, b2_in) from falling edges
   (b1_out, b2_out, code_out) on all 66 band edges checked (descent100_full, every 30th frame; the code edges, being sectored, are not used for polarity). The detector's existing `Ellipse.polarity`
   field does **not** do this: it is the blob's polarity and is mixed for both edge types.
3. **One edge per cluster, in size order, then refit the scale from all labelled clusters.**
4. **A coarse height prior** (±15 % gate; tested with a 5 % 1-sd noisy prior) rejects the wrong
   anchor hypothesis. The prior can come from the tracker's previous frame, or from the flight
   controller's altitude/rangefinder.

## 4. A geometry finding to resolve first

The effective ring-edge heights in the renders are **6.5 ± 0.4 mm higher** than the mesh says, for every
band edge. This was fitted per edge over all frames (`fit_edge_heights.py`), with the same offset on
`descent100_full` and `descent_A7`:

| edge | mesh z − 0.405 (mm) | rendered (mm) | offset |
|---|---|---|---|
| b1_in | −14.5 | −8.0 ± 0.1 | +6.5 |
| b1_out | −5.0 | +1.7 ± 0.1 | +6.7 |
| b2_in | +4.3 | +10.5 ± 0.1 | +6.2 |
| b2_out | +18.4 | +24.7 ± 0.5 | +6.3 |

I re-read the mesh: the top-surface heights at those radii match the table to 1 mm. The paint is a
planar top-down texture with no offset. So the 6.5 mm sits in a convention between the renderer and the
truth/projection model: camera origin vs lens, the lift, or `height_m`. Parallax correction is only as good
as these heights, so the shipped table must use measured (or calibrated) heights, not the mesh. The
experiment above uses mesh + 6.5 mm. With the raw mesh heights, the labelled estimators get worse
(`data/labelling_prior_dz0_*.md`). On the real camera the same issue appears as the lens's
entrance-pupil position: it needs a one-off calibration (section 6, step 0).

## 5. Design decisions for you

1. **Output: keep `Detection.centre` meaning "best payload-axis point", or add a new field?**
   Recommended: add `centre_labelled` (plus the labels and the height plane it refers to) and keep
   `centre` unchanged until the real-camera data agree. The tracker switches by a config flag. This adds
   to the detector's interface (new optional fields only).
2. **Reference plane.** `pair_par` corrects every band to one plane (today z_ref = ring_z 0.405 m). The
   autopilot needs a 3-D point, so `Detection` should state which plane its centre refers to.
   Recommended: keep 0.405 m.
3. **Height prior source.** (a) tracker-internal: the previous frame's scale, with the cold start using
   size ratios only; or (b) an altitude argument passed into `Tracker.update`. Recommended: (a) first, so
   the interface stays image-only, with (b) as an optional argument.
4. **Far range (≥ 4 m):** pairs are rarely both found. The hybrid falls back to today's centre there.
   Recommended: accept that, since 4-10 m error is already within the 0.25 px p95.
5. **Payload change (optional, not needed for this plan):** a wider gap between b2_out (12.5) and
   code_in (13 cm) would make the size labelling less ambiguous. It is noted only; this plan works with
   the current payload.

## 6. Implementation steps (after approval)

0. Resolve the 6.5 mm offset: read the renderer's camera/lift convention (read only; prompt 06's session
   owns that code). Then decide whether the table or the truth changes. ~1 h.
1. `payload_vision/geometry.py`: an edge table (r, z, polarity), loaded from the payload geometry JSON so
   that it isn't duplicated. Unit test: round-trip with `common.EDGES`.
2. `label.py`: duplicate merge, polarity sampler, hypothesis labeller with an optional prior. Unit tests on
   synthetic rings with known labels, including the code_in/b2_out confusion case and a wrong-prior case.
3. `detect.py` / `types.py`: optional `labels`, `centre_labelled`, `centre_plane_z`; behind
   `DetectorConfig.label_rings=False` by default.
4. `track.py`: carry the scale prior between frames; fall back to `centre` on any labelling failure
   (no pair, or the prior gate rejects all hypotheses).
5. Regression: pytest, `detector_eval` (IDs unchanged, null set unchanged), the four sequences with
   before/after tables, and ROI timing. This is a separate commit, per the fix-1 rules.
6. The perturbation sweep (`perturb.py`) re-run with labelling on, since the bias it removes is the one
   the contrast gap amplifies.

Estimated effort: 1-1.5 days including the tests. Expected gain (from the oracle and prior-labeller
rows): descent100_full p95 0.255 → 0.249 px overall, 0.29 → 0.10 px at 2.5-3 m, and max 0.342 → 0.318 px with the prior labeller as tested. If the far-range labelling reaches the oracle, all-height p95 → 0.230 and hover p95 0.166 → 0.116 px.

## 7. Risks

* Labelling errors cost far more than they save: one wrong anchor moves the centre by 1-2 px. The
  prior gate and the fallback are essential, and the regression must report the max, not only the p95.
* The heights are only as good as their calibration (section 4). On the real camera they must be
  measured.
* Polarity is sampled ±1.5 px from the edge: under strong blur (psf ×4, which already breaks detection)
  it may fail. Mitigation: unlabelled clusters are ignored, not guessed.
* CPU cost: polarity sampling adds one remap of n_ellipses × 48 points, ≈ 0.1 ms (not yet timed).
