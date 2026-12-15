# Render plan: `descent_mounted_light_s1` (prompt 08; NOT executed)

Nothing here has been run. Every command below starts pbrt on the GPU. This is the only sequence planned
for tonight's final render. The moderate-wind variant is generated and checked, but not planned.

## Input (all CPU-verified)

| item | value | evidence |
|---|---|---|
| trajectory | `frame_following/trajectories/descent_mounted_light_s1.csv` (+ `_estimate.csv`, `_meta.json`) | profile `mounted_realistic`, hard mount, light wind (MIL 15 kt at 20 ft, to 252 deg), seed 1 |
| frames | **601** (frame 0-600, t = 0.00-6.00 s, 100 FPS), height 10.05 -> 1.95 m | `check_mounted.json` |
| out of view | **none**. The ring centre is in view on all 601 frames and the outer ring is never cut. Closest approach: 175 px from the edge (frame 283) | `check_mounted.json` |
| image motion | 1.37 px/frame median, 2.95 p95, 4.63 max (frame 15). No step exceeds 0.5 x the tracker's ROI gate (gate 11.9-75.4 px) | `check_mounted.json` |
| tilt | up to 11.9 deg; footprint corners up to 51.7 deg from nadir | |
| grass coverage | every frame's footprint is inside the blade-instanced grass: x 20.7-36.3 m, abs(y) <= 6.3 m, against x -35..95 m, abs(y) <= 20 m. Margin 13.7 m | `check_mounted.json`; `sim2real/python/s2r/scene/field.py` region |
| DryRun | `s2r.renderPayloadPoses(..., 'DryRun', true)` wrote 601 pose.json. `check_tilt.py --dryrun-tilt` passed: MATLAB LookAt == `flight_noise.camera_look` (max diff 3.6e-15), and truth from pose.json == the generator's projection | log in this session (scratch); rerun with the command below plus `'DryRun', true` |

## Time and memory (prompt 07's measured configuration)

| item | value | basis |
|---|---|---|
| build | `build_nir_k16` (first in `config/sim2real.local.json`, so the default) | validation_07 report |
| spp | 128 (renderPayloadPoses default) | |
| `PBRT_MAX_SAMPLES` | 327680 (4 passes x 282240 slots) | validation_07 report; failure log 2026-12-14 (without it the cap is 1048576 and the host gate refuses) |
| `S2R_LINT_LAMBDA_PER_RAY` | 16 (optional; lint estimate 4.76 -> 3.88 GiB, so the gate needs 7.9 instead of 8.8 GiB free commit) | validation_07 report |
| s/frame | ~21.6 s wall (pbrt 13.4-14.6 s) | validation_07 report |
| **total** | 601 x 21.6 s = 12 982 s = **3 h 36 min**, plus ~2 min setup | |
| VRAM peak | ~3.5 GiB | validation_07 |
| host | pbrt ~5.0 GiB commit + ~1-1.5 GiB MATLAB. Start only with >= 7.9 GiB free commit (with the K16 lint) | validation_07; failure log |
| disk | ~1.4 GB (descent100_full: 1.4 GB for 601 frames); C: has 52 GB free (2026-12-15 05:xx) | |

Unmeasured risk: none new. The tilt (up to 12 deg) is in the range of the rendered moderate descent
(up to 23 deg, 20.1 s/frame on the older build).

## Before launch

1. No other pbrt or MATLAB running. **Nothing that allocates more than 0.5 GiB beside it** (failure
   log 2026-12-15: commit free fell to 0.98 GiB with CPU jobs beside a render).
2. Vet the System log since boot (crash-vetting memory).
3. Free commit >= 7.9 GiB (K16 lint) or >= 8.8 GiB (default lint).

## Launch command (PowerShell; resumable; stops on `work\STOP_SWEEP`)

```powershell
$env:PBRT_MAX_SAMPLES = '327680'
$env:PBRT_DEVICE = 'gpu'
$env:S2R_LINT_LAMBDA_PER_RAY = '16'
$tt = '%USERPROFILE%\projects\dbvf_studies\tracking_tests\frame_following'
$seq = 'descent_mounted_light_s1'
$log = "$tt\renders_${seq}_$(Get-Date -Format yyyyMMdd_HHmmss).log"
matlab -batch "cd('%USERPROFILE%\projects\dbvf_studies\sim2real'); startup_sim2real; s2r.renderPayloadPoses('$tt\trajectories\$seq.csv', '$tt\renders\$seq', 'Rings', '0.055:0.075,0.095:0.125,0.130:0.148@k7', 'Floor', '0.010:0.025')" 2>&1 | ForEach-Object { "$_" } | Out-File -Encoding utf8 $log
```

The `Rings`/`Floor` arguments are the same as the rendered `descent_noisy_moderate_s1` and
`descent100_full`. Leave out `S2R_LINT_LAMBDA_PER_RAY` to use the default lint. renderLocal refuses it with
a non-K16 exe.

## After the first frame

- In the log, the first `[render]` line must show `--gpu`, the `[timing]` line `gpucheck`, and the first
  `[lint]` line the 282240 queue slots (failure log 2026-12-07, 12-11, 12-14).
- Expect ~21-22 s per frame. A 10x slowdown means the CPU path: stop it with `work\STOP_SWEEP` (never kill MATLAB while pbrt runs).

## Afterwards (CPU)

- Plain tracker: `run_tracking.py renders\descent_mounted_light_s1` (truth from pose.json includes the tilt).
  `run_tracking.py` does not pass an attitude.
- Labelled tracker with tilt (payload_vision 2aece37): `validation_07/scripts/eval_cfg.py --tag mounted_light
  --labelled --attitude --seqs descent_mounted_light_s1` passes `gravity_cam` from pose.json on every frame
  (shipped Tracker via accuracy_pass_2's evaluate.run_seq). Check that the sequence name resolves to the
  render folder there first: `SEQS` lists the older sequences.
