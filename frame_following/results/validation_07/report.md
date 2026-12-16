# Validation 07: is the faster pipeline as accurate, and what to render tonight

Prompt: `sim2real/docs/prompts/07-validation-and-research-passes.md` (Parts 1 and 2), run 2026-12-15 03:30-05:00
while the user slept. Every number below names its source file under `data/` or a script under `scripts/`.

## Summary (plain language, can be forwarded)

* **The current pipeline is as accurate as the original one, and 2.5 times faster.** Ten poses
  from 10 m down to 2 m (four of them tilted 8-18 degrees) were rendered three ways: with the original code
  (git 5f185b2 (was e76f256 before the 2026-12-15 history cleanup), 61 wavelengths per ray), with today's code (16 wavelengths per ray), and as a 1024-sample
  reference. The camera noise was held fixed (same exposure, same six noise seeds), so the only difference
  was the render itself. The payload centre found by the detector moved by **0.000 px on average and at
  most 0.031 px** between today's render and the reference. For the original render the figures were
  -0.004 and 0.012 px. Both are smaller than the frame-to-frame spread from camera noise
  (0.01-0.08 px). ID 7 was read on every frame of every set.
* **The original setup's real error was elsewhere:** its renders were magnified by 0.3 %, which moved the
  centre by up to 0.36 px at 10 m (0.540 px against truth vs 0.185 px against the pure camera model). This
  was fixed on 12-14. The current pipeline no longer has it.
* **Speed:** pbrt went from 40.4 s to 14.6 s per frame (2.8x) and the whole frame from 54 s to 21.6 s
  (2.5x). All of the gain comes from carrying 16 instead of 61 wavelengths per ray. No speed-up
  cost accuracy, with one exception: 64 samples per pixel would save another 4 s per frame,
  but it moved the labelled centre by up to 0.20 px, so it was rejected.
* **Tonight's render:** keep today's settings (K16 build, 128 spp, `PBRT_MAX_SAMPLES=327680`). That measured
  13.4-14.6 s of pbrt per frame, 3.5 GiB VRAM peak and 5.0 GiB host commit for pbrt. Larger queue caps
  (3, 2 or 1 pass) were measured: **none is faster** (13.0-13.4 s), and they cost up to 7.2 GiB VRAM and 8.0 GiB host
  commit. The 14-15 GiB VRAM target cannot be reached usefully: one pass already fits the whole
  1344x840 film in 7.2 GiB. The time goes into ~7.3 s of fixed start-up per pbrt call plus ray work.
  The number of passes is not the limit.
* **Detector (Part 2):** three labelling fixes kept (payload_vision 5ff8c2c, d56f114, 2f4567a). On the noisy
  tilted flight, the worst labelled frame dropped from 0.987 px to 0.622 px and the 2.5-3 m p95 from
  0.306 px to 0.046 px. No sequence got worse by more than 0.03 px on any frame.
* **Trust score** (same formula as before): **0.655 → 0.725**. Render noise is now measured (it barely matters)
  and tilt is modelled; the blur (PSF) input got more sensitive. The biggest open inputs are still the lens blur and exposure
  on the real camera.

## What was done (commits, all local, nothing pushed)

| repo | commit | change |
|---|---|---|
| payload_vision | 5ff8c2c | no prior-less ring labels from fewer than 3 ring sizes (`label_min_sizes_no_prior=3`) |
| payload_vision | d56f114 | fall back to the next ring sizes as depth anchors (`label_anchor_clusters=3`) |
| payload_vision | 2f4567a | drop an edge blurred into the code band (`label_merged_gap_px=2.0`) |
| sim2real | 1be2301 | opt-in K16 memory model in the lint + build guard in renderLocal |
| tracking_tests | the commit that adds this file (hash in sim2real docs/overnight-20261215.md) | this folder: scripts, data, report |

## Part 1: validation set and the three renders

**Poses** (`data/val10.csv`, `data/val_sources.json`): f0000-f0005 are nadir rows of descent100_full
(heights 10, 8, 6, 4, 2.93, 2.0 m). f0006-f0009 are tilted rows of `trajectories/descent_noisy_moderate_s1.csv`
(10.05, 3.99, 3.00, 1.95 m; roll 8-18 deg, pitch -7 to -13 deg; read only).

**Sets** (`renders/validation_07/`, not tracked; scripts `val_render_main.m`, `val_render_orig.m`,
`run_val.ps1`):

* **a**: the original setup, a `git worktree` of sim2real at 5f185b2 (`build_nir_s2r`, 61 wavelengths per ray,
  original camera stage incl. its 0.3 % magnification), nadir poses only. The original code has no attitude
  inputs, so the tilted poses were rendered as **a'**: today's code with the original render settings
  (61-wavelength build, non-mono path).
* **b**: the current pipeline (K16 build, mono, 128 spp), all 10 poses.
* **c**: the reference, the current pipeline at 1024 spp, all 10 poses.

All 43 payload renders had `--gpu` on their `[render]` line (`data/part1_tables.md`).

### Time, VRAM and host memory (`data/timing.json`, `scripts/val_tables.py`)

| set | λ/ray | pbrt s/frame (mean, max) | gates s | wall s/frame (median) | VRAM peak MiB (lint est GiB) | pbrt host commit peak GiB |
|---|---|---|---|---|---|---|
| a original | 61 | 40.4, 41.4 | 4.5 | 54.1 | 6166 (4.76) | 7.79 |
| a' original settings, tilted | 61 | 41.1, 42.2 | 3.2 | 53.9 | 6164 (4.76) | 7.76 |
| b current | 16 | 14.6, 15.4 | 3.0 | 21.6 | 3500 (3.54) | 5.03 |
| c reference 1024 spp | 16 | 63.3, 65.9 | 2.6 | 67.5 | 3500 (3.54) | 5.03 |

VRAM peaks are nvidia-smi peaks logged by renderLocal (`data/vram_log_main_20261215.csv`,
`data/vram_log_orig_20261215.csv`). Host figures come from a 1 s sampler of pbrt's private bytes and system
commit (`data/logs/hostmem_*.csv`), matched to each pbrt run by time. The lowest commit free during a run
was 2.5 GiB (61-wavelength build) and 5.4 GiB (K16), with one exception: **0.98 GiB** at 03:38:41, when CPU jobs
ran next to a render (logged in the failure log; the gate only checks at launch).

**Where the time went (b, per frame, 21.6 s wall):** pbrt 14.6 s, of which about 7.3 s is fixed per
call (scene parse, BVH, textures, GPU set-up: from the fit 7.35 s + 0.0547 s per spp across 64 / 128 / 1024 spp,
residuals ≤ 0.27 s). The safety gates take 3.0 s (lint 0-3 s with its cache, host check 0.5, GPU check 1.0,
sampler stop 0.5). Measured by `scripts/val_overhead.m` (`data/overhead.json`): piWrite 0.43 s, camera stage
0.6 s, MJPEG 0.37 s, piRead 0.02-0.19 s. The remaining ~2.6 s was not timed separately (EXR read, the KeepExr copy, pose write, MATLAB loop). **The 2.8x pbrt speed-up is all from 61 → 16 wavelengths per ray** (same spp, same queue cap). The
gates are 1.5 s shorter (4.5 → 3.0 s); the cause was not isolated.

### Accuracy against the reference

**As rendered** (`data/part1.json`, one sensor-noise draw per frame; detector = payload_vision HEAD, full search):

| pose | h m | roll/pitch | a: err (vs camera model) / lab / ID | a': err / lab / ID | b: err / lab / ID | c: err / lab / ID |
|---|---|---|---|---|---|---|
| f0000 | 10.00 | 0/0 | 0.540 (0.185) / 0.226 / 7 | - | 0.327 / 0.036 / 7 | 0.373 / 0.076 / 7 |
| f0001 | 8.00 | 0/0 | 0.337 (0.223) / 0.245 / 7 | - | 0.259 / 0.259 / 7 | 0.273 / 0.273 / 7 |
| f0002 | 6.00 | 0/0 | 0.113 (0.151) / 0.018 / 7 | - | 0.199 / 0.042 / 7 | 0.136 / 0.020 / 7 |
| f0003 | 4.00 | 0/0 | 0.035 (0.126) / 0.009 / 7 | - | 0.021 / 0.050 / 7 | 0.048 / 0.040 / 7 |
| f0004 | 2.93 | 0/0 | 0.156 (0.173) / 0.033 / 7 | - | 0.046 / 0.033 / 7 | 0.025 / 0.016 / 7 |
| f0005 | 2.00 | 0/0 | 0.261 (0.031) / 0.052 / 7 | - | 0.243 / 0.012 / 7 | 0.265 / 0.020 / 7 |
| f0006 | 10.05 | 18.0/-6.8 | - | 0.175 / 0.029 / 7 | 0.360 / 0.163 / 7 | 0.159 / 0.029 / 7 |
| f0007 | 3.99 | 14.4/-9.2 | - | 0.210 / 0.054 / 7 | 0.204 / 0.048 / 7 | 0.172 / 0.028 / 7 |
| f0008 | 3.00 | 8.1/-12.1 | - | 0.320 / 0.015 / 7 | 0.330 / 0.021 / 7 | 0.314 / 0.030 / 7 |
| f0009 | 1.95 | 9.0/-12.9 | - | 0.987 / 0.012 / 7 | 0.992 / 0.008 / 7 | 0.989 / 0.025 / 7 |

`err` is the centre error vs truth in px with labelling off, and `lab` with `label_rings` on (plus gravity on tilted
poses). On set a, err is measured against today's truth; in brackets, against the pure camera model, which is
what the original code's own magnified image should be compared with. The labelling-off error at f0009 is 0.99 px for
every set, so it is a property of the pose, not of the render (the labelled centre fixes it: 0.008-0.025 px).

Single noise draws scatter by several hundredths of a px, so a single frame cannot separate render from noise
(for example, f0006 b 0.360 vs c 0.159). Hence:

**Render only, sensor noise held fixed** (`scripts/val_noise.m`, `scripts/val_analyze.py noise`,
`data/noise_scores.json`). Every set's EXR was put through the *current* camera stage with the reference's
exposure and seeds 1-6, and centre errors were paired with c's on the same seed:

| set vs c | frames | mean Δerr px | mean abs Δerr | max Δerr | mean Δlab | max Δlab | ID |
|---|---|---|---|---|---|---|---|
| a original render (61 λ) | 6 | -0.004 | 0.012 | +0.012 | -0.004 | +0.006 | 7 on 36/36 |
| a' original settings, tilted (61 λ) | 4 | +0.013 | 0.014 | +0.047 | -0.017 | +0.044 | 7 on 24/24 |
| **b current (16 λ, 128 spp)** | 10 | **-0.000** | 0.013 | **+0.031** | -0.006 | +0.024 | 7 on 60/60 |
| b at 64 spp | 10 | +0.009 | 0.017 | +0.088 | +0.032 | **+0.202** | 7 on 60/60 |

The spread over the six seeds within one frame (sd) is 0.002-0.078 px (`noise_scores.json` summary). So the
16-wavelength render is as accurate as the 61-wavelength one within that spread. Per pose and set, labelling off:

| pose | a | a' | b | b 64 spp | c | (mean err over 6 seeds, px; sd in data) |
|---|---|---|---|---|---|---|
| f0000 | 0.333 | - | 0.342 | 0.345 | 0.350 | |
| f0001 | 0.272 | - | 0.272 | 0.253 | 0.263 | |
| f0002 | 0.150 | - | 0.157 | 0.159 | 0.154 | |
| f0003 | 0.042 | - | 0.035 | 0.028 | 0.031 | |
| f0004 | 0.109 | - | 0.085 | 0.123 | 0.136 | |
| f0005 | 0.251 | - | 0.246 | 0.255 | 0.247 | |
| f0006 | - | 0.239 | 0.223 | 0.281 | 0.193 | |
| f0007 | - | 0.187 | 0.197 | 0.193 | 0.181 | |
| f0008 | - | 0.322 | 0.317 | 0.313 | 0.323 | |
| f0009 | - | 0.993 | 0.994 | 1.011 | 0.992 | |

**Pixels** (`data/part1_tables.md`, `val_analyze.py`: QE-weighted mono signal from each EXR, 0.6 px blur like the
optics, compared with c; c's own Monte Carlo noise removed as var(b−c)/9). The mean signal differs by less than
0.2 % everywhere (frame, payload disc, painted bands). The per-pixel Monte Carlo noise left at 128 spp is
**1.4-2.2 times the sensor noise** at the same DN. It is the same for 61 and 16 wavelengths per ray (the a and b
rows agree within 0.15 DN), so K16 adds no pixel noise. It hardly reaches the centre (≤ 0.03 px above), because
the ellipse fits average many pixels. It does make the rendered frames grainier than the real camera at pixel
level; see open items.

**Optics scale** (`accuracy_pass_2/scripts/check_render_scale.py`'s band-edge fit, run on these sets by
`scripts/val_scale.py` → `data/scale_check.json`). Every b, c and a' pose records `optics_image_scale = 1`; the a poses
predate the field, so truth gives them the legacy 1.002957 (`data/part1.json`). The radial scale k of detected
band-edge centres vs exact predictions is +0.22e-3 for b (41 edges) and -0.06e-3 for c (35 edges): inside the check's
±0.5e-3 pass band. a' gives +0.73e-3 from only 21 edges on 4 poses. For a, the fit is **inconclusive**: -12.4e-3
with the render scale, -9.5e-3 without, from 20 edges on 6 poses. The difference between the two (2.9e-3) is the
legacy scale, but the absolute k is not the +3e-3 the magnification predicts. With six poses and a free common
shift, the fit cannot separate scale from shift. For a, the per-frame errors are the better evidence: against
today's truth vs the pure camera model, 0.540 vs 0.185 px at 10 m (first table).

### Answers

1. **Is the current pipeline at least as accurate?** Yes. Render-only differences against the 1024 spp reference
   are 0.000 px mean and +0.031 px worst for today's pipeline, against -0.004 / +0.012 px for the original render.
   Both are inside the 0.01-0.08 px seed-to-seed spread. With the magnification fix, today's frames are
   *more* accurate than the original's as rendered (up to 0.36 px better at 10 m).
2. **How much faster?** pbrt 2.8x (40.4 → 14.6 s), wall 2.5x (54.1 → 21.6 s). VRAM went from 6.0 to 3.4 GiB and
   pbrt host commit from 7.8 to 5.0 GiB.
3. **Where did the time go?** Mostly into the per-ray spectral work, which the 16-wavelength build cuts. What is
   left per frame: ~7.3 s fixed pbrt start-up, ~7.3 s ray work, 3 s gates and ~4 s of MATLAB and Python stages.
4. **Did any speed-up cost accuracy?** K16 did not (above). The queue cap does not change the image. 64 spp would
   save 4 s per frame but moved the labelled centre by up to 0.20 px, so it was not adopted.

## Part 2: research passes (hypothesis → source check → small test → keep/drop)

Evaluation: `scripts/eval_cfg.py` runs the tracker (`frame_following/evaluate.run_seq`) on the four nadir
sequences plus descent_noisy_moderate_s1, labelled with attitude unless noted (`data/eval_<tag>.json`). Labelling-off
defaults are unchanged by every pass (`data/eval_off_default.json`: descent100_full med/p95/max 0.127/0.514/0.601,
noisy 0.279/0.662/0.987, 490 IDs, 0 wrong).

| # | lead | hypothesis and check | result | decision |
|---|---|---|---|---|
| 1 | ≥ 3 ring sizes before prior-less labelling | With only two size clusters, the depth hypotheses alias (two sizes fit two depths), and a wrong label set passes the guards. Seen on noisy 4-10 m frames with only two size clusters; one-frame diagnosis with `diag_frame.py`. | noisy 4-10 m max 0.713 → 0.622 px; all nadir sequences identical (`eval_lab_min0` vs `eval_lab_min3`) | **kept**, payload_vision 5ff8c2c, test `test_two_sizes_without_prior_are_not_labelled` (fails before) |
| 2 | frame-599 fallback | At 1.95 m, a spurious largest ellipse (shadow/blob) became the only depth anchor, so no hypothesis survived and labels were lost. Anchoring on the next one or two size clusters as a fallback, accepted only with ≥ 3 labels, recovers them. | noisy f599 0.987 → 0.017 px; descent100_full f576 0.302 → 0.045, f590 0.261 → 0.037; 1.9-2.5 m p95 0.102 → 0.062 (descent100_full), 0.053 → 0.047 (noisy); nothing worse (`eval_lab_anchor3`) | **kept**, d56f114, test `test_spurious_largest_ellipse_does_not_block_labels` |
| 3 | 2.8-3.0 m frames | Between 2.5 and 3 m, the outer edge of ring b2 blurs into the code band's edge (gap < 2 px), and the merged edge gets b2_out's label with a biased radius. Drop an edge whose next edge outward is a code-band edge closer than `label_merged_gap_px`. Thresholds 1.5, 2.0 and 2.5 px tested. | 2.0 px: noisy 2.5-3 m p95 0.306 → 0.046, max 0.319 → 0.053, overall p95 0.227 → 0.198; 3 frames worse by ≤ 0.031 px. 1.5 px: no change; 2.5 px: slightly worse at 1.9-2.5 m (`eval_gap*.json`) | **kept at 2.0 px**, 2f4567a, test `test_edge_merged_with_code_band_is_not_labelled`; 1.5 and 2.5 **dropped** |
| 4 | outer-ring edge bias (dual conic / partial area) | A dual-conic or partial-area edge fit would remove the blur bias of the outer edges at range. | not attempted for lack of time: the fit change touches every detection, so it needs its own full detector_eval (IDs, null margins), and the night's time went to passes 1-3. The residual labelled 4-10 m p95 is 0.215 px (noisy) and 0.264 px (descent100_full); whether outer-edge bias causes it was not measured | **dropped tonight**, carried as an open lead |
| 5 | trust metric update | refresh the inputs for the post-fix baseline and tilt data | see below | **done**, `scripts/trust_v2.py` |
| 6 | larger PBRT_MAX_SAMPLES / fewer passes | fewer, bigger passes amortise the per-pass cost | 4 / 3 / 2 / 1 passes: 13.4 / 13.1 / 13.0 / 13.3 s (spread 2 s within each); VRAM 3.4 → 7.1 GiB | **dropped** (no measurable gain, more VRAM and host commit) |
| 7 | lint over-estimates K16 builds | the default lint sizes queues at 225 B per film band, so K16 is over-estimated, and the host gate (est + 4 GiB) refuses frames it could run | opt-in K16 model, recalibrated after the cap sweep showed the first fit under-estimated at 2 and 1 passes: est 3.88 / 4.30 / 5.14 / 7.67 GiB vs measured 3.42 / 3.69 / 4.86 / 7.05 GiB | **kept, opt-in** (env `S2R_LINT_LAMBDA_PER_RAY=16`, default off); renderLocal refuses it with a non-K16 exe (condition tested on 5 cases in MATLAB; the K16 path ran in every K16 batch) |
| 8 | piRead once per sequence | re-reading the scene per frame costs seconds | piRead 0.02-0.19 s per frame (`val_overhead.m`) | **dropped** (< 1 % of a frame) |
| 9 | 64 spp | halve the ray work | −4.0 s/frame, but labelled centre up to +0.20 px | **dropped** |

Judgement calls (no one to ask tonight):
* The K16 lint model stays **opt-in**. Turning it on by default would change the safety gate's default
  behaviour, which the prompt forbids without an explicit opt-in.
* The 14-15 GiB VRAM target was not chased. A 1344x840 film never needs more than one pass (7.2 GiB), and more
  slots bought nothing. Raising VRAM use would only have reduced host-commit headroom, which is tonight's real limit.
* The original-code worktree has no attitude input, so a' (original settings in today's code) stands in for
  "original" on tilted poses.

## Trust metric

`scripts/trust_v2.py` → `trust_v2.json`: the formula and constants of `accuracy_pass_2/scripts/trust.py` are unchanged,
and the inputs are refreshed. (1) The perturbation sweep was re-run on the corrected truth
(`data/perturb_descent100_full_postfix_20261215.json`, 44 levels, `data/log_perturb_postfix.txt`). (2) The simulated
p95 per height band comes from today's defaults (`data/eval_off_default.json`, labelling off, like the sweep's tracker).
(3) **render_noise is now MEASURED** from Part 1 (`data/render_noise.json`: largest render-only shift +0.031 px).
(4) **tilt moves from "not modelled" to APPROXIMATE**: tilted poses are now rendered and the detector takes gravity,
but the attitude distribution is still a model, not flight data.

**T = 0.655 → 0.725.** By gap (ΔT = −Δu / 12):

| gap | u before → after | ΔT | why |
|---|---|---|---|
| contrast | 0.600 → 0.089 | +0.043 | with the corrected truth, β = 0.2 no longer fails: p95 rise 0.89 → 0.07 px (cause not isolated) |
| render_noise | 0.500 → 0.006 | +0.041 | measured: status weight 1.0 → 0.1, sensitivity 0.5 → 0.06 |
| tilt | 0.435 → 0.186 | +0.021 | status weight 1.0 → 0.6; p95 rise 0.22 → 0.15 px |
| psf | 0.539 → 1.000 | −0.038 | first failure now at a smaller blur (margin 2.0 → 1.58 < 2 adds 0.5); p95 rise 0.27 → 0.31 px |
| fullwell, vignette, mjpeg, shadow, exposure | 0.968 → 0.915 total | +0.004 | small shifts |

Simulated p95 vs the bound on the real p95 (labelling off, px; RSS of all gaps + calibration RMS):

| height m | sim p95 before → after | real p95 bound before → after |
|---|---|---|
| 4-10 | 0.253 → 0.518 | 0.23-1.19 → 0.47-0.85 |
| 3-4 | 0.189 → 0.122 | 0.16-0.42 → 0.11-0.40 |
| 2.5-3 | 0.292 → 0.333 | 0.17-0.47 → 0.05-0.50 |
| 1.9-2.5 | 0.271 → 0.559 | 0.13-0.55 → 0.00-0.65 |

The 4-10 m sim p95 doubled because the corrected truth exposes the far-range bias that the old +6.5 mm workaround
hid (12-14). With labelling on, today's 4-10 m p95 is 0.264 px (`data/eval_lab_gap2.json`). The sweep ran with labelling
off, though, so these bounds apply to the labelling-off tracker. The largest remaining terms are psf (u 1.0) and
exposure (0.68): both are physics inputs not yet measured on the real camera, which more renders cannot remove.

## Recommended configuration for tonight's final render

| setting | value |
|---|---|
| build | `build_nir_k16` (current config default) |
| spp | 128 |
| `PBRT_MAX_SAMPLES` | 327680 (4 passes x 282240 slots) |
| `S2R_LINT_LAMBDA_PER_RAY` | 16 (optional; lowers the lint estimate 4.76 → 3.88 GiB, so the host gate needs 7.9 instead of 8.8 GiB commit free) |
| measured s/frame | pbrt 13.4-14.6 s, wall ~20-21.6 s |
| measured VRAM peak | 3500 MiB (nvidia-smi) |
| measured host | pbrt 5.0 GiB commit; plus ~1-1.5 GiB for MATLAB; gate needs est + 4 GiB free |
| run beside it | nothing that allocates > 0.5 GiB (see the 0.98 GiB event) |

For a 601-frame sequence that is ≈ 3.6 h at 21.6 s per frame.

## Open items (not done tonight)

* The default (61-band) lint model **under-estimates the 61-wavelength build**: 4.76 GiB estimated vs 6.02 GiB measured
  (`vram_log_orig_20261215.csv`). The 61 build is no longer the default, but anyone re-running it relies on the 3 GiB
  reserve and renderLocal's 1.25x check.
* Monte Carlo pixel noise at 128 spp is 1.4-2.2x the sensor noise (pixel realism, not centre accuracy).
* The fixed ~7.3 s per pbrt call is now half of pbrt's time. Rendering several camera poses per pbrt launch would be
  the next big speed lever, but it needs a pbrt change.
* Outer-ring edge bias (pass 4) and the 4-10 m labelled p95 of 0.21-0.26 px.
* The worktree `%USERPROFILE%\projects\dbvf_studies\sim2real_orig_e76f256` (see the end of the overnight doc for its state).

## Files

* `scripts/`: `run_val.ps1` (batch launcher + host sampler), `val_render_main.m`, `val_render_orig.m`, `val_noise.m`,
  `val_overhead.m`, `val_analyze.py`, `val_tables.py`, `eval_cfg.py`, `diag_frame.py`, `diag_tracker.py`,
  `proto_gap.py`, `trust_v2.py`, `val_scale.py` (`val_mono.m` superseded by `val_noise.m`)
* `data/`: pose CSVs, `part1.json`, `part1_tables.md`, `timing.json`, `speed.json`, `noise_scores.json`, `render_noise.json`,
  `overhead.json`, `scale_check.json`, `eval_*.json`, `vram_log_*.csv`, perturb sweep JSON and log, `logs/` (render, sampler, regression)
* No new external sources were used, so there is no sources.md.
