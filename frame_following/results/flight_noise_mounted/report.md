# Prompt 08: a more realistic noisy descent for the hard-mounted downward camera

2026-12-15, overnight, CPU only. Nothing was rendered or pushed. The reference video and its frames are only
under `dbvf_studies\_untrusted\ytdl\` and are not versioned.

## Summary (forwardable)

- **How accurate was 06?** Its **amplitudes were about right, but its shape was wrong in four places.**
  - The reference video and 06 were put through one measurement: per-frame global camera motion of flat
    ground at 25 fps, with the same assumed field of view.
  - 06's light-wind attitude jitter above 0.5 Hz was 0.80° RMS per axis, against 0.95-1.04° in the video's
    descent. Its image angular rate was 7.5 °/s against 12.7 °/s (in the video's upper descent).
  - Wrong shape 1, spectrum: 06's image-rate spectrum fell as f^-2 from 0.4 Hz (log-log slope −2.0). The
    video's is flat up to a 3-3.4 Hz corner (slope −1.1), so 06 had too little 1-3 Hz attitude content.
  - Wrong shape 2, bursts: 06 was perfectly Gaussian (kurtosis 3.2). The video is bursty (kurtosis 4.4-9.5).
  - Wrong shape 3, descent: 06 descended at constant speed (time-to-contact slope −0.96, where −1 means
    constant speed). The video decelerates (−0.3 to −0.7). 06's speed variation was a third to half of the
    video's (CV 0.06 against 0.16-0.19).
  - Wrong shape 4, yaw: 06's yaw rate was about half the video's (1.6 against 2.7-3.2 °/s).
  - 06's hard-mount vibration (0.05°) is consistent with the video. Its moderate-wind level brackets the
    video.
- **New profile `mounted_realistic`** (`flight_noise.py`, `make_trajectory.py descent_mounted`):
  - a land-mode descent, 10 → 2 m in 6 s, slowing from 1.73 to 1.0 m/s, in the PX4/ArduPilot taper style;
  - PX4's default vertical cascade flown on estimated height and climb rate, so the descent surges
    (speed CV 0.10);
  - an added closed-loop attitude band near the 20 rad/s attitude crossover, with gust-scale bursts
    (spectrum slope −1.5, kurtosis 4.4);
  - slow yaw wander (2.0 °/s);
  - the same Dryden gusts, drag and vibration as 06.
- **Rolling-shutter effects are kept out.** In the video, the intra-frame shear (median 10 px over the frame
  height) is as large as the frame-to-frame motion but uncorrelated with it. It is propeller-band vibration
  seen through the row readout. It was fitted separately and excluded. The new trajectories hold one
  global-shutter pose per frame. Vibration smears less than 0.03 px within the 0.055 ms exposure.
- **06 is untouched.** All 15 files of the five 06 trajectories regenerate byte-identically.
- **Tonight's render:** `descent_mounted_light_s1`, 601 frames.
  - The payload is in view on every frame. Its outer ring stays at least 175 px from the edge, the image
    moves at most 4.6 px/frame, and no step exceeds half the ROI gate.
  - The footprint stays inside the grass, with a 13.7 m margin.
  - The DryRun and the truth checks pass.
  - At prompt 07's K16 settings it takes about **3 h 36 min**. The command is in `render_plan.md`.
- **Moderate wind:** `descent_mounted_moderate_s1` is out of view on frames 248-326 (06's moderate:
  258-353). It is generated and checked, not planned.

## Part 1: the reference video (one extreme example)

**Download.** youtube-dl 2021.12.17 (PyPI, its own venv) failed on YouTube with "The page needs to be
reloaded." yt-dlp 2026.12.12 (PyPI, its own venv) worked. It fetched only the video-only 720p stream
(format 136, 9.1 MiB, no audio, so no ffmpeg was needed) and its info.json, into the new empty
`_untrusted\ytdl\video\`. Analysis scripts ran from `results/flight_noise_mounted/scripts/` with
`python -I` and took the path as an argument. A 16-frame contact sheet for my own inspection is in
`_untrusted\ytdl\frames\`. Nothing else was downloaded.

**What the video is.** "Drone Cam Looking Down" (2017, 33 s, 1280x720, 25 fps):
- take-off from a lawn, a climb, a near-hover with a person and a kerb in view, then a descent and
  landing;
- the image rotates with the airframe's yaw and the kerb sweeps through the frame as the drone tilts, so
  the camera is hard-mounted (or at most passively damped), not a stabilised gimbal;
- the camera FOV is unknown. **Assumed HFOV 90° (fx 640 px)**. Angles scale by ×0.58 to ×1.43 for
  HFOV 120-70°.

**Recording defects found** (`video_analysis.json` → `frame_structure`):
- One frame in five is dropped and the previous one repeated (126 times), so the next step is double.
- There are freezes of 88 frames (164-251), 41 frames (404-444) and four short ones.
- 38 estimates failed, at the double steps of the fast climb and in the defocused last metre.
- Drops inside an analysed segment are bridged by interpolating the cumulative pose. Every series is
  low-passed at 8 Hz, and spectral fits stop at 5 Hz.

**Method** (`scripts/video_motion.py`):
- Shi-Tomasi features and pyramidal LK with a forward-backward check, then RANSAC `estimateAffine2D`
  inliers.
- One least-squares fit of a **global similarity plus explicit rolling-shutter terms**:
  x' = a x − b y + t_x + v_x y_n, and likewise for y', where y_n is the row time.
- The similarity (a, b, t_x, t_y) is kept. The shear/stretch (v_x, v_y) and the higher-order row-band
  residual ("jello") are recorded and excluded.

**Rolling shutter: how much, and why it is excluded** (`video_rolling_shutter.png`):
- The RS shear is a median 10.1 px over the frame height (p95 35 px). The global translation is 9.6 px per
  frame.
- The shear is uncorrelated with the translation, scale and rotation (correlation −0.03; per-phase
  R² ≤ 0.1). A smoothly moving camera read row by row would give v proportional to t.
- So the shear is high-frequency vibration seen through the readout, random from frame to frame. It
  vanishes on the ground (jello 0.0035 px).
- RS made up 31 % of the RMS image displacement. A plain similarity fit would have been biased by 1.3 px
  median (12 % of the translation RMS).
- The residual jello (0.75 px median) is an upper bound on vibration within one readout: 0.067° at the
  assumed fx. That is consistent with 06's 0.05°.

**Physical quantities** (phases chosen by eye and listed in `analyse_video.py`; `video_timeseries.png`,
`video_descent.png`):

| phase | frames | jitter > 0.5 Hz (deg, x / y) | image rate RMS (deg/s) | rate-PSD corner / slope 0.5-5 Hz | kurtosis | yaw rate RMS (deg/s) |
|---|---|---|---|---|---|---|
| hover, slow climb | 254-362 (4.4 s) | 3.44 / 1.32 | 25.6 | 3.1 Hz / −1.6 | 11.4 | 3.0 |
| descent, upper part | 527-642 (4.6 s) | 1.05 / 0.85 | 12.7 | 3.4 Hz / −1.1 | 4.4 | 3.2 |
| final descent to touchdown | 527-712 (7.4 s) | 1.01 / 1.07 | 22.7 | 3.1 Hz / −1.0 | 9.5 | 2.7 |

Descent (dimensionless, because the absolute height is unknown):
- The relative descent rate ḣ/h averages −0.20/s (upper part) and −0.42/s (to touchdown).
- The time-to-contact slope is −0.30 (upper) and −0.69 (final). The final fit is pulled by the last 1.5 s,
  where ḣ/h grows without bound as h → 0. This is a decelerating descent, not a constant-speed one.
- The speed varies about its trend with CV 0.16-0.19 (0.12-0.13 above 0.3 Hz), with a spectral peak at
  0.2-0.4 Hz.
- Above ~2 Hz the speed-ratio spectrum flattens at a level that is probably scale-estimation noise. It is
  not interpreted.

**Limits of the video.**
- It is one flight of an unknown, probably light, airframe at low altitude, in unknown wind, filmed with an
  unknown lens.
- 25 fps with drops limits it to about 5 Hz. Image motion near touchdown includes translation/h.
- It is used for shapes (slopes, corners, ratios, intermittency, the descent profile), not for amplitudes.
  The new model was **not** fitted to it.
- One exception is recorded below: the burst parameter.

## Part 2: how accurate was prompt 06?

Both models were put through the video's own measurement (`scripts/compare_models.py`):
- hard-mounted descent, 601 frames at 100 FPS;
- every 4th frame (25 fps), with the same intrinsics, the same joint fit (global shutter) and the same
  statistics;
- 8 seeds per row, and the table gives the mean.

Video columns are single flights. Full table: `model_compare_table.md`, data `model_stats.json`, spectra
`psd_compare_06_vs_mounted_realistic.png`.

| quantity | video upper descent | video final descent | 06 light | 06 moderate | **new light** | new moderate |
|---|---|---|---|---|---|---|
| jitter > 0.5 Hz, RMS per axis (deg) | 0.95 | 1.04 | 0.80 | 1.63 | 0.66 | 1.33 |
| image angular rate RMS (deg/s) | 12.7 | 22.7 | 7.5 | 15.2 | 6.8 | 13.7 |
| image-rate PSD slope 0.5-5 Hz | −1.12 | −1.01 | −1.98 | −2.11 | **−1.52** | −1.67 |
| image-rate PSD corner (Hz) | 3.4 | 3.1 | 3.1 | 2.2 | 3.0 | 2.4 |
| kurtosis of the image rate (3 = Gaussian) | 4.4 | 9.5 | 3.2 | 3.2 | **4.4** | 4.3 |
| yaw rate RMS (deg/s) | 3.2 | 2.7 | 1.6 | 3.6 | **2.0** | 3.9 |
| yaw wander, detrended std (deg) | 1.6 | 1.3 | 0.8 | 1.8 | 1.0 | 1.9 |
| time-to-contact slope (−1: constant speed) | −0.30 | −0.69 | −0.96 | −1.04 | **−0.60** | −0.68 |
| descent speed CV about the trend | 0.16 | 0.19 | 0.06 | 0.15 | **0.10** | 0.16 |
| descent speed CV above 0.3 Hz | 0.13 | 0.12 | 0.04 | 0.10 | 0.06 | 0.10 |

What 06 got right:
- MIL gust intensities, which were validated in 06.
- The IRIS+ attitude amplitude and rate RMS (cited flight data).
- The yaw-rate spectral shape.
- The vibration amplitude (consistent with the video's jello bound).
- The overall jitter level, which is within 2x of the extreme example. Moderate wind brackets it.

Where 06 was too smooth or the wrong shape:
1. **Wrong attitude spectrum.** 06 had one 2nd-order band at 0.38 Hz, so it missed the closed-loop
   content at 1-3 Hz that a multirotor's attitude loop (crossover 20 rad/s, about 3.2 Hz) leaves in.
   The video's rate PSD is flat to about 3 Hz and then falls steeply.
2. **No intermittency.** 06's noise was Gaussian and stationary. Real gust response comes in bursts.
3. **No land-mode profile and too little surging.** 06 descended at a constant 1.33 m/s. Its height loop
   followed the truth, so the only surging came from vertical gusts. Land modes taper the speed with
   height (PX4 MPC_LAND_ALT1/ALT2, ArduPilot LAND_ALT_LOW), and the vertical loop acts on a noisy
   estimate.
4. **Too little yaw wander.** 06 had a single fast yaw band (1.5 rad/s, 1°). It had no slow heading
   drift.

The prompt's hypothesis "missing broadband vibration" was not borne out: 06 already had 0.05° of sampled
vibration (aliased 1P tone plus broadband), and the video bounds it at ≤ 0.07°.

**Literature added** to `trajectories/noise_sources.md`, each item labelled CITED, DERIVED or
ASSUMPTION:
- PX4 v1.14 land and vertical-loop parameters (read);
- ArduPilot land speeds and vibration guidance;
- vortex ring state onset for multirotors: Caltech/JPL, GARTEUR AG28, NASA (Johnson) and a small
  wind-tunnel study;
- propeller-band camera vibration (ISPRS gyrocopter study).

Most of these sources were read only through search summaries. The file says so for each one.

## Part 3: the new profile and trajectories

What `mounted_realistic` adds. Every constant is in `flight_noise.mounted_params`, labelled and sourced in
`noise_sources.md`.

| term | model | key numbers |
|---|---|---|
| land-mode descent | speed linear in height, v = 1.0 + 0.092 (h − 2) m/s, so 10 → 2 m takes exactly 6 s | 1.73 → 1.0 m/s; peak 1.71 m/s = 0.31 × hover induced velocity (5.44 m/s), below the ~0.5 VRS onset |
| controller surging | PX4 cascade with default gains (MPC_Z_P 1, MPC_Z_VEL_P_ACC 4, MPC_Z_VEL_I_ACC 2) on a height estimate (0.10 m, 2 s) and a climb-rate estimate (0.08 m/s, 0.5 s); thrust lag 40 ms; thrust disturbance 0.2 m/s² × (1 + v_z/v_h) | speed CV 0.10 (06: 0.06) |
| attitude spectrum | 06's slow band (2.37 rad/s) plus a closed-loop band (2.5 Hz, ζ 0.5, 0.25°) through the 20 rad/s attitude lag; total σ kept at 2.17° | rate RMS 6.4 °/s (1.25 × the cited IRIS+ flight); rate-PSD slope −1.5 |
| bursts | log-normal envelope (σ_ln 0.7, 0.5 s, E[env²] = 1) on both bands' input | kurtosis 4.4; long-run level unchanged (`long_run_check.json`: 0.707° vs 0.707° above 0.5 Hz over 1200 s); median 6 s window calmer (0.61° vs 0.67°), p95 window rougher (1.11° vs 0.97°) |
| yaw wander | Gauss-Markov 1.5°, 3 s, through a 0.5 s lag | yaw rate 2.0 °/s, wander 1.0° in 6 s |
| vibration | 06's, unchanged: 0.05° RMS, 95 Hz 1P tone sampled at the frame times plus broadband | smear within the exposure < 0.03 px |
| gusts, drag, position loop, navigation estimate | 06's, at the chosen MIL level | |

**06 unchanged.** The new streams are spawned after 06's six random streams, and every new term sits
behind the profile switch. All 06 constants keep their values. The new constants are in a lower-case dict,
so the 06 `meta.json` does not change. I regenerated
`descent_noisy_{light,moderate,moderate gimbal}` and `ascent_noisy_{light,moderate}`, and all 15 files
(csv, estimate, meta) are byte-identical to the committed ones (`cmp`).

**Trajectories:**
- `trajectories/descent_mounted_light_s1.csv` and `descent_mounted_moderate_s1.csv`, each with
  `_estimate.csv` and `_meta.json`;
- 601 frames, 100 FPS, 10.05 → 1.95 m, hard mount, seed 1, wind to 252°.

**CPU checks** (`scripts/check_mounted.py` → `check_mounted.json`; `image_motion.png`;
`timeseries_descent_mounted_*.png`):

| check | light | moderate |
|---|---|---|
| px/frame median / p95 / max | 1.37 / 2.95 / 4.63 | 2.47 / 5.47 / 8.08 |
| steps > 0.5 × ROI gate | 0 | 8 (first frames, as 06's 3) |
| frames out of view | none | 248-326 (outer ring cut 242-344) |
| outer ring nearest the edge | 175 px (frame 283) | −71 px |
| footprint inside the grass (x −35..95, abs(y) ≤ 20 m) | yes: x 20.7-36.3, abs(y) ≤ 6.3, margin 13.7 m | yes: margin 10.7 m |
| max corner angle from nadir | 51.7° | 63.9° |
| DryRun (`renderPayloadPoses 'DryRun'`, 601 pose.json) | ok | ok |
| `check_tilt.py --dryrun-tilt` (MATLAB LookAt vs camera_look; truth from pose.json vs the generator) | pass (3.6e-15) | pass (3.6e-15) |

**Render plan:** `render_plan.md`:
- 601 frames, none out of view;
- build_nir_k16, 128 spp, `PBRT_MAX_SAMPLES=327680` (optionally `S2R_LINT_LAMBDA_PER_RAY=16`);
- about 21.6 s per frame, so **about 3 h 36 min**;
- the exact PowerShell command and the checks to make after the first frame;
- not run.

## Judgement calls (the user was asleep)

1. **yt-dlp instead of youtube-dl.** The prompt allowed it. Video-only 720p, so no ffmpeg was needed.
2. **HFOV 90° assumed** for the video. Only angles depend on it. Slopes, corners, kurtosis, ratios and the
   descent shape do not.
3. **The analysed band is 0.2-5 Hz** because of the recorder's drops. Content above 5 Hz in the video was
   not used.
4. **Attitude level.** I first kept the cited 5.15 °/s total and slowed 06's band to make room for the
   fast band. That made the new light profile *smoother* than 06 above 0.5 Hz (0.42° against 0.80°),
   the opposite of the request. I reverted: 06's cited band is kept as it was, and the fast band is added
   on top. The total is 1.25 × the one cited IRIS+ flight figure and still 2-3x below the video.
5. **Land-mode speeds compressed.** Real land speeds (0.5-0.7 m/s) would take 11-16 s for 8 m. The render
   budget is 601 frames (6 s), so the PX4-style taper runs from 1.73 down to 1.0 m/s. A longer, slower
   descent needs more frames.
6. **The burst parameter (σ_ln 0.7, 0.5 s) was chosen with the video's kurtosis in view.** It is one
   dimensionless shape number. Its time scale comes from the MIL gust scale. No amplitude was fitted to
   the video.
7. **Vibration was kept at 06's value.** The video's jello gives an upper bound (0.067°) that includes
   tracking noise, so nothing justified changing it.
8. **The moderate variant is generated but not planned**, as the prompt says.

## Open items

- A flight log from the real drone would replace most of the ASSUMPTION rows: an IMU on the camera
  bracket, EKF height and velocity innovations, and land-mode descent speeds. That is the next step to
  make this model trustworthy.
- If the user wants something nearer the video's roughness (about 2x the jitter), the knob is
  `ATT_FAST_SIGMA_DEG`. Moderate wind already sits near the video.
- Which airframe, land speed and camera bracket the real drone will use: still open (06's questions on
  mount and wind remain).

## Files

- `video_motion.csv`: per-frame derived motion (no pixels).
- `video_analysis.json`: derived statistics.
- `video_timeseries.png`, `video_rolling_shutter.png`, `video_descent.png`.
- `model_stats.json`, `model_compare_table.md`, `psd_compare_06_vs_mounted_realistic.png`,
  `psd_attitude_100fps_06_vs_mounted_realistic.png`.
- `check_mounted.json`, `image_motion.png`, `timeseries_descent_mounted_{light,moderate}_s1.png`.
- `long_run_check.json`.
- `render_plan.md`.
- `scripts/`: `video_motion.py`, `motion_lib.py`, `analyse_video.py`, `compare_models.py`,
  `check_mounted.py`, `long_run_check.py`.
