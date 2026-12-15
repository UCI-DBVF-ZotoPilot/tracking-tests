# Flight-noise model: parameters and sources (prompt 06)

The model is `frame_following/flight_noise.py`; the generator is `make_trajectory.py`
(`descent_noisy`, `ascent_noisy`, `defaults`). Every constant below has the same name there. Each
parameter is labelled:

- **CITED**: the value is taken from the source named, read this session.
- **DERIVED**: computed from cited values by the formula shown.
- **ASSUMPTION**: our choice, with the reason. These are the first things to replace with flight logs.

Derived numbers in this file were computed with `flight_noise.mil_low_altitude` and the constants
below (2026-12-14), not hand-evaluated.

## Sources

| key | source |
|---|---|
| [MIL] | MIL-F-8785C, *Flying Qualities of Piloted Airplanes* (1980), low-altitude Dryden turbulence and wind-shear model, as implemented and documented in MathWorks Aerospace Blockset: "Dryden Wind Turbulence Model (Continuous)", https://www.mathworks.com/help/aeroblks/drydenwindturbulencemodelcontinuous.html, and "Wind Shear Model", https://www.mathworks.com/help/aeroblks/windshearmodel.html. MIL-HDBK-1797 uses the same intensities but L_u = 2 L_v = 2 L_w; we use the 8785C scales. The original standard was not read; check it before certification-grade use. |
| [BER] | M. G. Berrios, O. Juhasz, T. Berger, F. C. Sanders, M. B. Tischler, "Hover Flight Control Design for UAS Using Performance-based Disturbance Rejection Requirements", AHS 73rd Forum, 2017. 3DR IRIS+ quadrotor (550 mm class, 10 in props). https://gcp-web.sjsu.edu/researchfoundation/docs/AHS_2017_Berrios.pdf |
| [JUH] | O. Juhasz, M. J. S. Lopez, M. G. Berrios, T. Berger, M. B. Tischler, "Turbulence Modeling of a Small Quadrotor UAS Using System Identification from Flight Data", AHS 2017. https://gcp-web.sjsu.edu/researchfoundation/docs/AHS_2017_Juhasz.pdf |
| [F9P] | u-blox ZED-F9P data sheet (UBX-17051259 and the -02B data sheet UBX-21023276): standalone 1.5 m CEP, RTK 0.01 m + 1 ppm CEP. |
| [MS56] | TE Connectivity MS5611-01BA03 data sheet: RMS pressure resolution 0.012 mbar at OSR 4096. |
| [ICM] | TDK InvenSense ICM-42688-P (DS-000347): gyro noise 2.8 mdps/sqrt(Hz), accelerometer 70 ug/sqrt(Hz) (product-page summary; the PDF was not opened). |
| [DJI] | DJI Inspire 2 / Zenmuse X4S/X5S specifications: gimbal "angular vibration range +/-0.01 deg". |
| [PX4] | PX4 v1.14 Parameter Reference, Multicopter Position Control (read in full for these entries 2026-12-15): MPC_LAND_SPEED 0.7 m/s, MPC_LAND_ALT1 10 m (descent limited between MPC_Z_VEL_MAX_DN / MPC_Z_V_AUTO_DN and MPC_LAND_SPEED below it), MPC_LAND_ALT2 5 m (MPC_LAND_SPEED below it), MPC_LAND_ALT3 1 m, MPC_LAND_CRWL 0.3 m/s, MPC_Z_VEL_MAX_DN 1.5 m/s, MPC_Z_P 1.0, MPC_Z_VEL_P_ACC 4.0, MPC_Z_VEL_I_ACC 2.0. https://docs.px4.io/v1.14/en/advanced_config/parameter_reference.html; Land mode: https://docs.px4.io/main/en/flight_modes_mc/land.html |
| [APL] | ArduPilot Copter, Land mode and parameter lists: above LAND_ALT_LOW (default 10 m) descend at LAND_SPEED_HIGH (0: WPNAV_SPEED_DN), below it at LAND_SPEED, default 50 cm/s, range 30-200 cm/s. https://ardupilot.org/copter/docs/land-mode.html, https://ardupilot.org/copter/docs/parameters-Copter-stable-V4.0.2.html (search summaries; names vary by version: LAND_SPD_MS in newer docs) |
| [APV] | ArduPilot, "Measuring Vibration": VIBE = standard deviation of the accelerometer, < 30 m/s/s normally acceptable, > 60 m/s/s nearly always causes position/altitude-hold problems. https://ardupilot.org/copter/docs/common-measuring-vibration.html (search summary) |
| [VRS-C] | M. Veismann et al. (Caltech/JPL), multirotor in axial descent, VFS 77th Forum 2021: mean thrust losses up to 20 % vs hover and amplified thrust fluctuations and attitude oscillations as descent rate rises. https://rotorcraft.arc.nasa.gov/Publications/files/77-2021-0193_Veismann.pdf (search summary; PDF not read) |
| [VRS-G] | GARTEUR AG28, "Experimental Investigation of Vortex Ring State for Multicopters" (ERF): descent angles 40-90 deg, normalised descent rates -0.4 to -1.7; the quadrotor is more susceptible to VRS than an isolated rotor. https://dspace-erf.nlr.nl/items/fb74536c-9f6b-46c9-97a0-641fe6d71a01 (search summary) |
| [VRS-S] | Student wind-tunnel study (Society for Science abstract): small quadcopter susceptible to VRS from about half the hover induced velocity. https://abstracts.societyforscience.org/Home/PrintPdf/12050 (weak source, search summary) |
| [JOH] | W. Johnson, "Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics", AHS 2004 (NASA): VRS when descending at low forward speed with vertical velocity approaching the wake-induced velocity. https://rotorcraft.arc.nasa.gov/Publications/files/Johnson%20AHS-SF2004.pdf (search summary) |
| [ISP] | Camera vibration on a gyrocopter, ISPRS Archives XXXIX-B1, 497 (2012): propeller-induced vibration 90-120 Hz (blade multiple of the shaft rate); a soft mount amplifies when its eigenfrequency meets an excitation. https://isprs-archives.copernicus.org/articles/XXXIX-B1/497/2012/isprsarchives-XXXIX-B1-497-2012.pdf (search summary; manned aircraft) |
| [VID] | Reference video "Drone Cam Looking Down" (YouTube Oj3ueBgRUT0, 2017), analysed in `results/flight_noise_mounted/` (prompt 08): one extreme example, not ground truth; video not versioned. |
| [CB] | I. C. Cheeseman, W. E. Bennett, "The Effect of the Ground on a Helicopter Rotor in Forward Flight", ARC R&M 3021, 1955 (method of images; hover T_IGE/T_OGE = 1 / (1 - (R/4z)^2)). The exact expression was taken from the standard textbook form; the search confirmed the method and its validity for z/R > ~0.6, not the printed equation. |

## Parameter table

### Wind and turbulence (world frame, 2-10 m)

| parameter | value | unit | range | label | source |
|---|---|---|---|---|---|
| W20 (wind at 20 ft): calm / light / moderate / severe | 0 / 15 / 30 / 45 | kt | | CITED | [MIL] |
| vertical gust intensity sigma_w | 0.1 W20 = 0.77 / 1.54 / 2.31 | m/s | light-severe | CITED (formula), DERIVED (values) | [MIL] |
| horizontal intensity sigma_u = sigma_v | sigma_w / (0.177 + 0.000823 h_ft)^0.4: light 1.51 (2 m), 1.49 (6 m), 1.46 (10 m); moderate 3.03 / 2.98 / 2.91 | m/s | | CITED, DERIVED | [MIL] |
| length scales | L_w = h; L_u = L_v = h / (0.177 + 0.000823 h_ft)^1.2: L_u 23.1 / 43.1 / 67.4 m, L_w 3.05 / 6.0 / 10.0 m at 2 / 6 / 10 m | m | | CITED, DERIVED | [MIL] |
| spectra | u: Dryden 1st order; v, w: Dryden 2nd order (1 + sqrt3 L s / V) / (1 + L s / V)^2 | | | CITED | [MIL] |
| mean wind shear | U(h) = W20 ln(h/z0) / ln(20/z0), z0 = 0.15 ft (Category C: take-off, approach, landing), valid 3-1000 ft. Light: 5.96 / 7.69 / 8.50 m/s at 2 / 6 / 10 m; moderate 11.9 / 15.4 / 17.0 m/s | m/s | | CITED, DERIVED | [MIL] |
| turbulence clamp below 10 ft | h_ft = max(h_ft, 10) in the intensity and scale formulas (2 m = 6.6 ft) | ft | | ASSUMPTION | the low-altitude model is written for flight above ~10 ft; clamping keeps L_w finite |
| advection speed V (Taylor) | sqrt(U^2 + v_nominal^2), at least 0.5 m/s | m/s | | ASSUMPTION | MIL uses airspeed; a hovering drone's airspeed is the wind |
| wind direction | uniform 0-360 deg from the seed | deg | | ASSUMPTION | unknown on test day |
| level -> attitude-disturbance scale: calm / light / moderate / severe | 0.25 / 1 / 2 / 3 | x | | ASSUMPTION | the IRIS+ flight day ([BER]: 2-3 kt wind plus injected turbulence) is taken as "light"; then proportional to W20, as the MIL intensities are |

**Note on the MIL levels.** "Light" in MIL-F-8785C is a 15 kt (7.7 m/s) wind at 20 ft, already a
windy day for a 1.5 kg multirotor; "moderate" (30 kt, 15.4 m/s) is beyond the published wind limit of
most small drones, and "severe" is not flyable. The levels are kept because the prompt asks for cited
intensities, but the test-day wind is an open question (see the end).

### Multirotor response

| parameter | value | unit | range | label | source |
|---|---|---|---|---|---|
| horizontal drag per unit mass, |Y_v| | 0.1996 | 1/s | | CITED | [BER] Table 3, IRIS+ identified lateral derivative (column alignment reconstructed from the PDF text; Y_p = L_p = 0 for the IRIS+ fixes it) |
| steady lean into the mean wind | atan(Y_v U / g): light 6.9 / 8.9 / 9.8 deg at 2 / 6 / 10 m; moderate 13.6 / 17.4 / 19.1 deg | deg | | DERIVED | linear drag; quadratic drag would give more at moderate |
| vertical drag per unit mass | 0.5 | 1/s | 0.3-1.0 | ASSUMPTION | heave damping not in the papers read |
| attitude-loop crossover OMEGA_ATT | 20 | rad/s | 21.6-24.7 flown | CITED | [BER]: nominal crossover 20 rad/s; flight 21.56 (roll), 24.68 (pitch) rad/s (Table 12) |
| position-loop natural frequency OMEGA_POS, damping | 1.5, 0.7 | rad/s, - | 1.0-4.0 | ASSUMPTION | [BER] optimized outer loop crosses at 4 rad/s and holds 13.5x tighter than the stock Loiter; stock PX4/ArduPilot position hold is much softer. 1.5 rad/s sits between |
| integral gain Ki/Kp | 0.2 OMEGA_POS | 1/s | | CITED (rule) | [BER]: Ki/Kp = crossover/5 rule of thumb |
| height loop OMEGA_Z, damping | 2.0, 0.8 | rad/s | 1-3 | ASSUMPTION | |
| roll/pitch disturbance sigma (light) | 2.17 | deg | 0.68 (optimized) - 2.2 (stock) | CITED | [BER] Table 8: stock "Stabilize" 3-sigma 6.66 deg (roll), 6.35 deg (pitch) in turbulence; mean / 3 |
| roll/pitch disturbance natural frequency | 5.15 / 2.17 = 2.37 | rad/s | | DERIVED | [JUH] Table 2: flight "Stabilize" pitch-rate RMS 5.15 deg/s over 0.3-30 rad/s; sigma_rate = omega_n sigma for a 2nd-order process |
| disturbance damping | 0.5 | - | | ASSUMPTION | [JUH] Fig. 21 shows a slow oscillation |
| yaw hold disturbance sigma (light), frequency, damping | 1.0 deg, 1.5 rad/s, 0.7 | | 0.5-3 deg | ASSUMPTION | no yaw data in the papers read |
| CETI turbulence model (for reference) | G_t(s) = K / (s + a), IRIS+ K = 2.64 %, a = 0.351 rad/s | | | CITED | [BER] Table 4, [JUH] Eq. 8 (264 / (s + 0.351)); not used directly: our wind enters through drag, the rotational part through the attitude disturbance above |

**Validation** (`results/flight_noise/summary.md`, 300 s hover at 5 m): gust sigmas within 8 % of the
MIL values (300 s is only a few dozen gust length scales); roll-rate RMS (0.3-30 rad/s) 5.47 deg/s in light wind against 5.15 deg/s flown [JUH];
hover position sigma 0.17 m (light), against 0.32-0.39 m for the stock IRIS+ Loiter [BER] Table 13
(3-sigma 3.13 / 3.85 ft). Ours is lower because GNSS wander is not fed into the loop (see the
navigation section): the nominal path stands for vision-guided landing.

### Vibration at the camera

| parameter | value | unit | range | label | source / reason |
|---|---|---|---|---|---|
| hard mount: roll/pitch jitter RMS | 0.05 | deg | 0.02-0.2 | ASSUMPTION | no published angular-vibration figure for a hard-mounted camera on this class was found. 0.05 deg is 0.8 px at fx = 915 px; the tracker's ROI gate is 6-37 px |
| hard mount: yaw jitter RMS | 0.02 | deg | | ASSUMPTION | |
| 1P vibration frequency | 95 +/- 3 | Hz | 80-120 | ASSUMPTION | 10 in props (gap 13 placeholder) near 5700 rpm in hover; the tone aliases to ~5 Hz at 100 FPS |
| share of variance in the 1P tone | 0.6 | - | | ASSUMPTION | rest broadband |
| exposure / blur | 0.05 ms exposure: blur 5 m/s x 0.05 ms = 0.25 mm, and 0.05 deg vibration over 0.05 ms is negligible; per-frame angle is a sample | | | DERIVED | PIPELINE_AUDIT gap 12 |
| gimbal jitter | 0.005 deg RMS (+/-0.01 deg read as +/-2 sigma) | deg | | CITED (spec), ASSUMPTION (reading) | [DJI] |
| gimbal stabilisation bandwidth | 30 | Hz | 10-50 | ASSUMPTION | residual = drone attitude high-passed above it; gives 0.06 deg RMS in moderate wind, more than the DJI spec, i.e. conservative |

The IMU's own noise [ICM] (2.8 mdps/sqrt(Hz): 0.003 deg after 1 s of integration) is far below
these and is not modelled separately.

### Near-ground effects

| parameter | value | unit | label | source |
|---|---|---|---|---|
| ground-effect thrust increase, R = 0.127 m (10 in prop) | 1 / (1 - (R / 4z)^2) - 1 = 0.025 % at z = 2 m, 0.10 % at 1 m, 0.40 % at 0.5 m | % | CITED (method), DERIVED | [CB] |
| conclusion | ground effect is negligible at 2 m (z/R = 16; it matters within about one rotor diameter, z < 0.25 m) and is not modelled | | DERIVED | |
| downwash at 2 m | moves grass and could shift a light payload; it does not change the camera pose. Not modelled; the renderer's grass is static | | ASSUMPTION | |
| baro error from prop wash near the ground | included only as the slow baro drift below | | ASSUMPTION | |

### Navigation estimate (`<name>_estimate.csv`; not the rendered pose)

| parameter | value | unit | range | label | source |
|---|---|---|---|---|---|
| GNSS horizontal error | 1.5 m CEP -> sigma 1.27 m per axis (CEP = 1.1774 sigma) | m | | CITED, DERIVED | [F9P] |
| GNSS correlation time | 100 | s | 30-300 | ASSUMPTION | Gauss-Markov; over 6 s it is nearly a constant offset |
| RTK horizontal error (`--nav rtk`) | 0.01 m + 1 ppm CEP -> sigma 0.0085 m | m | | CITED, DERIVED | [F9P] |
| RTK correlation time | 10 | s | | ASSUMPTION | |
| baro noise | 0.012 mbar x 8.32 m/hPa = 0.10 m RMS, white per frame | m | | CITED, DERIVED (ISA sea level) | [MS56] |
| baro drift (prop wash, temperature) | 0.3 m sigma, 30 s | m | 0.1-1 | ASSUMPTION | |
| attitude estimate error (EKF) | 0.2 deg sigma, 10 s | deg | | ASSUMPTION | |
| heading estimate error (magnetometer) | 2 deg sigma, 60 s | deg | 1-5 | ASSUMPTION | |
| GNSS in the control loop | no: the true path is the nominal path plus wind/attitude response; the nominal path stands for vision-guided descent | | | ASSUMPTION | with GNSS in the loop, hold error would approach [BER]'s Loiter figures |

## Profile `mounted_realistic` (prompt 08: `descent_mounted_*`)

`flight_noise.simulate(..., profile="mounted_realistic")`, constants in `flight_noise.mounted_params`
(written into each trajectory's `_meta.json` as `profile_params`). Everything above still applies
(Dryden wind, drag, position loop, 06's vibration, navigation estimate); the profile changes what the
comparison with the reference video and the literature showed missing or mis-shaped in 06
(`results/flight_noise_mounted/report.md`). The 06 profile is unchanged: regenerating the 06
trajectories gives byte-identical files.

### Land-mode descent and controller surging

| parameter | value | unit | label | source / reason |
|---|---|---|---|---|
| descent profile | speed tapers linearly with height, v(h) = v_final + k (h - 2 m): 1.73 m/s at 10 m to 1.0 m/s at 2 m (k = 0.092 1/s, solved so 10 -> 2 m takes 6 s) | | CITED (shape), ASSUMPTION (speeds) | [PX4] MPC_LAND_ALT1 -> ALT2 taper, [APL] two-stage land. Real land speeds (0.5-0.7 m/s) would need 11-16 s for 8 m; the render budget is 601 frames = 6 s, so the taper is compressed. Time-to-contact slope -0.60 (06: -0.96 = constant speed; video -0.3 to -0.7) |
| v_final | 1.0 | m/s | ASSUMPTION | inside [APL]'s LAND_SPEED range (0.3-2.0 m/s); above [PX4]'s 0.7 default to fit the budget |
| hover induced velocity v_h | sqrt(m g / (2 rho 4 pi R^2)) = 5.44 | m/s | DERIVED | momentum theory, m = 1.5 kg (ASSUMPTION, IRIS+ class), R = 0.127 m, rho = 1.225 |
| vortex-ring margin | max descent 1.71 m/s = 0.31 v_h | | DERIVED | onset reported from ~0.5 v_h for small quads [VRS-S] and over a broad envelope for quads [VRS-G], [JOH]: the profile stays below it |
| vertical loop | PX4 cascade: v_sp = v_ff + 1.0 (h_sp - h_est); a = a_ff + 4.0 (v_sp - v_est) + 2.0 int(...) | | CITED | [PX4] MPC_Z_P, MPC_Z_VEL_P_ACC, MPC_Z_VEL_I_ACC defaults (06 used an assumed 2 rad/s position loop on the true height) |
| thrust lag | 25 | rad/s | ASSUMPTION | motor + ESC ~40 ms |
| height estimate error fed back | Gauss-Markov 0.10 m, 2 s | | ASSUMPTION | baro RMS 0.10 m ([MS56], above) |
| vertical-velocity estimate error fed back | Gauss-Markov 0.08 m/s, 0.5 s | | ASSUMPTION | |
| thrust disturbance | Gauss-Markov 0.2 m/s^2 (2 % g), 0.2 s, x (1 + abs(v_z) / v_h) | | ASSUMPTION | rotor unsteadiness growing with descent rate towards VRS [VRS-C] |
| result | descent-speed CV 0.10 about the trend (0.06 above 0.3 Hz), peak 0.37 Hz (mean of 8 seeds, light) | | DERIVED | 06: 0.06 / 0.04; video: 0.16-0.19 / 0.12-0.13 at 0.2-0.4 Hz |

### Attitude jitter spectrum and intermittency

| parameter | value | unit | label | source / reason |
|---|---|---|---|---|
| slow (gust-response) band | 06's 2nd-order band unchanged in frequency (2.37 rad/s), sigma 2.156 deg so that the total stays 2.17 deg | | CITED, DERIVED | [BER] Table 8, [JUH] Table 2 (06 reproduced the 5.15 deg/s rate RMS with this band alone) |
| fast (closed-loop) band | 2nd order, 2.5 Hz, zeta 0.5, sigma 0.25 deg (light), through the 20 rad/s attitude-loop lag | | ASSUMPTION (shape from [VID]) | the video's image-rate PSD is flat to a 3-3.4 Hz corner and falls steeply above it: an attitude loop near the [BER] 20 rad/s crossover. 06's rate PSD fell as f^-2 from 0.4 Hz |
| total rate RMS (light, before the lag) | 6.4 | deg/s | DERIVED | 1.25 x [JUH]'s single flight figure; the video shows ~2-3x more (FOV-dependent) |
| burst envelope on both bands | log-normal, sigma_ln 0.7, 0.5 s, E[env^2] = 1 (variance kept) | | ASSUMPTION | gust time scale L_w / V ~ 0.3-1.4 s at 2-10 m ([MIL]); gives image-rate kurtosis ~4.4 (06: 3.2 = Gaussian; video 4.4-9.5). This one shape parameter was chosen with the video's kurtosis in view; no amplitude was fitted to the video |

### Yaw wander

| parameter | value | unit | label | source / reason |
|---|---|---|---|---|
| slow heading wander | Gauss-Markov 1.5 deg, 3 s, through a 0.5 s first-order lag (finite yaw rate) | | ASSUMPTION | magnetometer / yaw-integrator wander; added to 06's yaw disturbance. Yaw rate RMS 2.0 deg/s (06: 1.6; video 2.7-3.2) |

### Vibration (unchanged from 06, now with evidence)

| item | value | label | source |
|---|---|---|---|
| hard-mount roll/pitch jitter | 0.05 deg RMS (06) kept | ASSUMPTION, consistent | the video's intra-frame "jello" (row-band residual) is 0.75 px median = 0.067 deg at its assumed fx: an upper bound that includes tracking noise [VID]; prop vibration 90-120 Hz [ISP]; IMU acceptance < 30 m/s^2 [APV] |
| smear within one exposure | 1P tone 0.055 deg at <= 104 Hz -> 36 deg/s x 0.055 ms = 0.03 px | DERIVED | exposure_s 5.3-5.5e-5 s from the rendered pose.json files |
| rolling shutter | none: the B0332 has a global shutter; one pose per frame | | the video's shear (median 10 px over the frame height) is vibration seen through its row readout and was excluded |

## Trajectories

- `descent_mounted_*` (prompt 08): `descent_noisy`'s horizontal path and heading, the land-mode
  height profile above, profile `mounted_realistic`, hard mount, seed 1; light and moderate wind.
- `descent_noisy_*`: the old descent without its sine wobble: start offset (1.2, -0.8) m converging
  with exp(-t/2), height 10 -> 2 m linear over 6 s, heading 0 -> 25 deg linear.
- `ascent_noisy_*`: go-around after an aborted landing: starts at the descent's end point (0.060,
  -0.040) m at 2 m, holds position over the payload (still on the ground), climbs to 10 m on a
  minimum-jerk profile (peak 2.5 m/s at 3 s), heading held at 25 deg.
- 601 frames at 100 FPS each (t = 0 ... 6.00 s, the same grid as `descent_100fps.csv`), seed 1.

## Open questions (for the user; defaults used here)

1. **Camera mount** on the real drone: hard or gimballed? Both are generated (the gimbal only for the
   moderate descent, per the prompt); the report defaults to **hard** until told.
2. **Ascent**: built as a go-around with the payload on the ground. A take-off with the payload
   picked up (payload leaving the scene) is not built.
3. **Test-day wind** at the April field site: light or moderate as the default? Note that MIL
   "moderate" (30 kt at 20 ft) puts the hard-mounted camera's payload out of frame for ~100 of 601
   frames, so the answer decides whether the moderate hard-mount sequences are worth rendering.
