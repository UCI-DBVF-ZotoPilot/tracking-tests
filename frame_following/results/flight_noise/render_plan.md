# Render plan for the flight-noise trajectories (NOT executed: for the user to approve)

Nothing here has been run. The user said "don't rerun yet"; every command below starts pbrt on the GPU.

## Inputs (all CPU-verified)

- Trajectories: `frame_following/trajectories/*_noisy_*_s1*.csv` (601 frames each, 100 FPS, seed 1),
  plus `descent_noisy_moderate_s1_smoke3.csv` (frames 0, 28, 600 of the moderate descent: the
  largest in-view tilt, 23 deg, at 9.7 m, and both ends).
- Renderer: `s2r.renderPayloadPoses` with `cam_roll_deg` / `cam_pitch_deg` (sim2real commit
  "renderPayloadPoses: camera roll/pitch columns and a DryRun option"). DryRun of all 601 frames
  of the moderate descent agrees with the generator's projection (check_tilt.py [4]).
- Scene coverage: every tilted frame's ground footprint stays inside the blade-instanced grass
  (x -35..95 m, |y| <= 20 m). Worst case: x 12.9-38.8 m, |y| <= 9.5 m, image corners up to 63 deg
  from nadir (moderate, hard mount). The rays never approach the horizon.

## Time and memory

| item | value | basis |
|---|---|---|
| time per full frame | 19.5 s | measured, descent100_full on the RTX 5080 laptop (given in prompt 06) |
| per 601-frame sequence | 601 x 19.5 s = 11 720 s = **3 h 15 min** (+ ~2 min setup: MATLAB start, scene write, white reference) | |
| all five sequences | 58 600 s = **16 h 17 min** | |
| 3-frame smoke | ~1 min of rendering + ~2 min setup | |
| lint GPU estimate | 4.76 GiB (budget 12.9) | descent100_full log: same scene, film 1344x840 and 128 spp; tilt changes neither |
| measured VRAM / lint | 1.09x in earlier runs -> ~5.2 GiB | RESUME.md render-queue notes |
| host gate | lint estimate + 4 GiB = **8.8 GiB** free commit, plus ~1.5 GiB for MATLAB: start only with **>= 10.3 GiB** free commit | failure log 2026-12-11; descent100_full reported 11.4-11.8 GiB free |
| disk | ~2.3 MB per frame -> ~1.4 GB per sequence, ~7 GB for five | descent100_full: 1.4 GB for 601 frames |

Unmeasured risk: oblique views see more, and farther, grass per pixel. Render time per frame may
rise above 19.5 s for the 15-23 deg frames; the smoke test measures it before any full sequence.

## Proposed order (stop after any step)

The defaults assume a **hard mount** and **light** wind until the user answers the open questions.

| # | sequence | why | time |
|---|---|---|---|
| 0 | `descent_noisy_moderate_s1_smoke3` | check VRAM vs lint, time at 23 deg tilt, and that truth lands on the rings in real tilted pixels (run_tracking + truth on 3 frames) | ~3 min |
| 1 | `descent_noisy_moderate_s1` | the prompt's first choice; the hardest case: 96 frames (258-353) with the payload out of frame, so it tests lock loss and re-acquisition | 3 h 15 min |
| 2 | `ascent_noisy_light_s1` | the go-around, a new manoeuvre for the tracker (payload shrinking in view) | 3 h 15 min |
| 3 | `descent_noisy_moderate_s1_gimbal` | same air as #1 through a gimbal: isolates the mount's effect | 3 h 15 min |
| 4 | `descent_noisy_light_s1` | the likely test-day case if the wind answer is "light" | 3 h 15 min |
| 5 | `ascent_noisy_moderate_s1` | 117 frames out of view; lowest value if moderate wind is ruled out | 3 h 15 min |

If the user decides test days are light wind, swap #1 and #4 and consider dropping #5.

## Commands (PowerShell, one sequence at a time; each is resumable and stops on `work\STOP_SWEEP`)

Before each launch: no other pbrt running, the System log vetted since boot (crash-vetting), and
free commit checked against the 10.3 GiB above. Logs get a new timestamped name per run.

**Correction (2026-12-14, after the smoke):** the command must set `PBRT_MAX_SAMPLES=327680` as
descent100_full did (282240 queue slots, the 4.76 GiB estimate above); without it the cap defaults to
1048576 (8.50 GiB) and the host gate refuses. Measured: 20.1 s per frame at tilt, 3 h 21 min per
sequence, GPU peak 3.5 GiB (`render_result.md`).

```powershell
$env:PBRT_MAX_SAMPLES = '327680'
$tt = '%USERPROFILE%\projects\dbvf_studies\tracking_tests\frame_following'
$seq = 'descent_noisy_moderate_s1_smoke3'
$log = "$tt\renders_${seq}_$(Get-Date -Format yyyyMMdd_HHmmss).log"
matlab -batch "cd('%USERPROFILE%\projects\dbvf_studies\sim2real'); startup_sim2real; s2r.renderPayloadPoses('$tt\trajectories\$seq.csv', '$tt\renders\$seq', 'Rings', '0.055:0.075,0.095:0.125,0.130:0.148@k7', 'Floor', '0.010:0.025')" *>&1 | Out-File -Encoding utf8 $log
```

Repeat with `$seq` set to `descent_noisy_moderate_s1`, `ascent_noisy_light_s1`,
`descent_noisy_moderate_s1_gimbal`, `descent_noisy_light_s1`, `ascent_noisy_moderate_s1`.
After the smoke, check the first `[render]` line for `--gpu` and the `[timing]` line for
`gpucheck` (failure log 2026-12-11), and compare the GPU peak with the 4.76 GiB lint estimate.
Then score: `run_tracking.py` on the render folder (truth from pose.json now includes the tilt).

Not proposed: keyframes + reprojection (`KeyEvery`). `s2r.reprojectMono` takes any LookAt, so it
should handle tilt, but it has only been validated on nadir sequences; it would need its own
reference-render check (`RefRuns`) on a tilted sequence first.
