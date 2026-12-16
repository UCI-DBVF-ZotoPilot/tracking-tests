# Final render: `descent_mounted_light_s1` (prompt 09, 2026-12-15)

Rendered exactly as `render_plan.md` says (launcher: `launch_render.ps1`, same command and environment
variables), then tracked three ways on the CPU and made into two videos. Nothing failed.
Versions: sim2real 58557b7 (was b6d34e4 before the 2026-12-15 history cleanup), payload_vision 2f4567a (clean), tracking_tests 7c1ac78 + this commit.
Render frames are not versioned (`renders/` is ignored). The render log is
`frame_following/renders_descent_mounted_light_s1_20261215_050313.log` (ignored by `renders_*.log`).

## Render

| item | value | source |
|---|---|---|
| frames | 601 / 601 (f0000-f0600, every one with `3_mjpeg.png` and `pose.json`), 1.3 GB | `ls`, `du` |
| device | `--gpu` on all 602 `[render]` lines (incl. white reference), `gpucheck` in every `[timing]`, 282240 queue slots | log |
| pbrt status | 0 on all 602 runs; no `Error`, refusal or Xid line | log |
| pbrt per frame | mean 14.1 s, min 13.0, max 14.8 | log `pbrt finished in` |
| wall | MATLAB 05:03:13 -> 08:10 (frame folders 05:03:25 -> 08:10:16): 3 h 07 min, **18.7 s/frame** | folder times |
| GPU peak | 3502 MiB max (lint estimate 3.88 GiB) | log `GPU memory: peak` |
| host | gate OK on every frame (min 11.0 GiB commit free at launch checks); 5 s sampler: min **5.54 GiB** commit free during pbrt, pbrt private max 5.03 GiB | log `[host]`; `host_mem_render.csv` (2175 samples) |
| System log since boot (nvlddmkm, WHEA, Kernel-Power 41, 1001) | 0 events before launch, 0 after | Get-WinEvent |
| after | no pbrt or MATLAB process; nvidia-smi 0 MiB, 0 % | |

The wall time per frame is 18.7 s, faster than the 21.6 s prompt 07 measured (pbrt itself matches:
13.4-14.6 s there, 14.1 s mean here). The difference is in the per-frame overhead outside pbrt. Not investigated.
Nothing else ran beside the render apart from the 5 s memory sampler.

## Tracking (CPU, payload_vision 2f4567a)

All three runs found the payload on **601 / 601** frames: one full-frame search at frame 0, then ROI
tracking. There were no lock losses, no lost frames, and no wrong locks (> 10 px). ID 7 was accepted on
601 / 601 frames, with 0 wrong, in every run. The outer ring is in view on every frame (truth), as
`check_mounted.json` predicted.

Centre error, median / p95 / max px (`accuracy_pass_2/data/eval_mounted_*.json`):

| height band | frames | labelling off (`Detection.centre`) | labelling on, no attitude | labelling on + `gravity_cam` |
|---|---|---|---|---|
| all | 601 | 0.111 / 0.434 / 0.581 | 0.361 / 0.715 / 0.895 | **0.042 / 0.223 / 0.375** |
| 4-10 m | 412 | 0.095 / 0.452 / 0.581 | 0.344 / 0.536 / 0.637 | 0.053 / 0.239 / 0.375 |
| 3-4 m | 85 | 0.090 / 0.126 / 0.139 | 0.391 / 0.450 / 0.500 | 0.032 / 0.066 / 0.085 |
| 2.5-3 m | 50 | 0.195 / 0.230 / 0.245 | 0.561 / 0.672 / 0.676 | 0.024 / 0.044 / 0.056 |
| 1.9-2.5 m | 54 | 0.292 / 0.432 / 0.495 | 0.740 / 0.860 / 0.895 | 0.029 / 0.056 / 0.081 |

- Tracker time (ROI frames), median / max: off 2.21 / 7.61 ms, labelled 2.73 / 8.37 ms, labelled + attitude
  3.08 / 8.75 ms (CPU, single-threaded OpenCV).
- Labelling method, both labelled runs: pair 436, inner 165 (frames 0-184, all at 4-10 m), fallback 0.
- With attitude, the 44 frames above 0.2 px all lie in frames 1-184 (10.0-7.2 m), on inner-ring labels at
  about 10-11 deg roll. The max is 0.375 px at frame 61 (9.03 m, roll 9.6, pitch -4.7); labelling off gives
  0.581 px on that frame. Below 4 m every frame is <= 0.085 px.
- Without attitude, labelling is worse than the plain centre at every height, rising to 0.74 px median below
  2.5 m. This is the known cone-parallax effect under tilt: label-based centres need `gravity_cam`.
- `track_noisy.py` (off / on without attitude) agrees with evaluate.py: off 0.111 / 0.434 / 0.581, on
  0.361 / 0.715 / 0.895, 601 found in each.

Commands (`tracking_run.log`):

```
results/flight_noise/track_noisy.py renders/descent_mounted_light_s1 --tag descent_mounted_light_s1 --window 0:600
accuracy_pass_2/scripts/evaluate.py --tag mounted_off              --seqs descent_mounted_light_s1
accuracy_pass_2/scripts/evaluate.py --tag mounted_lab     --labelled --seqs descent_mounted_light_s1
accuracy_pass_2/scripts/evaluate.py --tag mounted_lab_att --labelled --attitude --seqs descent_mounted_light_s1
```

track_noisy.py writes next to itself. Its two outputs were moved here
(`descent_mounted_light_s1_frames.csv`, `_summary.json`). The `--window` only sets its before / after
split, which has no meaning here because nothing goes out of view.

## Videos (`video/`, not committed)

| file | fps | length | size |
|---|---|---|---|
| `mounted_descent_raw_realtime.mp4` | 100 | 6.01 s, 601 frames | 20.9 MB (CRF 18) |
| `mounted_descent_annotated_labelled.mp4` | 30 | 20.0 s, 601 frames | 33.1 MB (CRF 20) |

`scripts/make_videos.py` re-tracks as evaluate.py `--labelled --attitude`. It asserts the same found frames and
matches every per-frame error in `eval_mounted_lab_att.json` within 5e-5 px. The style follows
`flight_noise/video/noisy_descent_annotated_labelled.mp4`: truth ring, labelled centre, faint plain centre,
and a strip with height / error / roll / pitch / ID / mode, plus the centre method. Frame 580 was checked by
eye. `video/README.txt` is for the team.

## Files in this commit

`render_result.md`, `launch_render.ps1`, `host_sampler.ps1`, `host_mem_render.csv`, `tracking_run.log`,
`descent_mounted_light_s1_frames.csv`, `descent_mounted_light_s1_summary.json`, `scripts/make_videos.py`,
`video/README.txt`, `video/video_summary.json`, and `../accuracy_pass_2/data/eval_mounted_{off,lab,lab_att}.json`.
