# tracking_tests: studies of the flight detector on the digital twin

This repo holds tests and their results only. It uses two sibling repos:
- **`../sim2real`**, the simulation engine: scene writers, pbrt, the camera model,
  `s2r.renderPayloadPoses`;
- **`../payload_vision`**, the flight-side OpenCV detector, ID decoder and tracker.

Neither of those holds study results. All three repos are private in the UCI-DBVF-ZotoPilot GitHub org
(remote `dbvf`); see `CLAUDE.md` for the rules.

| folder | study |
|---|---|
| [`frame_following/`](frame_following/) | track the payload over time in a rendered descent: the shipped ROI tracker, a constant-velocity prototype, and per-frame detection |
| [`frame_following/time_of_day/`](frame_following/time_of_day/) | every competition hour (08:00–18:00, Fly-Off 2027-04-07) with the drone's own shadow: sun schedule, shadow geometry, worst headings, sweep scripts, scoring |
| [`detector_eval/`](detector_eval/) | single-frame detection and ID decoding on sim2real's pose sweeps (moved here from sim2real/vision) |

## Setup

Use sim2real's venv, with payload_vision installed into it:

```powershell
..\sim2real\.venv\Scripts\python.exe -m pip install -e ..\payload_vision
```

`paths.py` finds sim2real at `$SIM2REAL_ROOT`, else at `../sim2real`.

## Frame following

1. **Trajectory** (camera relative to the payload, metres):
   ```powershell
   ..\sim2real\.venv\Scripts\python.exe frame_following\make_trajectory.py descent --frames 40
   ```
2. **Render it with the engine** in MATLAB, from `sim2real`, after `startup_sim2real`. Each frame
   goes through the usual GPU safety gates, one at a time; the run resumes where it stopped.
   ```matlab
   s2r.renderPayloadPoses('<tracking_tests>\frame_following\trajectories\descent.csv', ...
       '<tracking_tests>\frame_following\renders\descent_A7', ...
       'Rings', '0.055:0.075,0.095:0.125,0.130:0.148@k7', 'Floor', '0.010:0.025')
   ```
   With the K16 renderer, set `PBRT_MAX_SAMPLES=327680`, `PBRT_DEVICE=gpu` and `S2R_LINT_LAMBDA_PER_RAY=16`
   before starting MATLAB, as `time_of_day/run_sweep.ps1` does.
3. **Track and score:**
   ```powershell
   ..\sim2real\.venv\Scripts\python.exe frame_following\run_tracking.py frame_following\renders\descent_A7
   ```
   This writes `frame_following/results/<sequence>/` (report.md, summary.json, frames.csv, a
   contact sheet). The overlay video goes into the render folder.

Renders (`frame_following/renders/`) are not versioned. Results are.

**Caveat on time sampling:** a rendered sequence is sparse in time. 40 frames over 6 s is 6.5 Hz,
while the B0332 runs at 100 FPS. So the image moves ~15x further between rendered frames than
between real ones (`make_trajectory.py` prints the numbers). That makes ROI tracking harder than in
flight, which is why the constant-velocity variant is reported next to the shipped tracker.

## Studies and results so far (2026-12-15)

Each results folder has a `report.md` (plain-language summary first).

| folder under `frame_following/results/` | what |
|---|---|
| `descent_A7`, `descent_A7_smoke`, `hover_A7` | first sequences: 40-frame descent 10 → 2 m, 20-frame hover at 5 m |
| `descent100_A7_0p5s`, `descent100_full` | the descent at the camera's real 100 FPS: first 0.5 s (keyframes), then all 601 frames |
| `accuracy_pass_2` | error decomposition, literature, a trust metric; the ring-labelling plan for payload_vision |
| `flight_noise` | literature-based flight noise (prompt 06): noisy descents and a go-around ascent |
| `flight_noise_mounted` | noise from a real downward-camera video (prompt 08): the `mounted_realistic` profile; `descent_mounted_light_s1` is the current worst-case benchmark |
| `validation_07` | today's pipeline vs the original ISETCam setup vs a 1024 spp reference: as accurate, 2.5× faster |
| `time_of_day` | sun schedule, shadow geometry, worst headings, the 13:00 shadow-on-payload test. The full sweep is 752/1120 frames; the rest runs on the desktop (`time_of_day/jobs_remaining.csv`), then scoring with `time_of_day/eval_tod.py` |

Trajectories are in `frame_following/trajectories/`. `make_trajectory.py` writes the simple ones, and
`flight_noise.py` the noisy and mounted-camera ones.
