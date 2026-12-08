# tracking_tests: studies of the flight detector on the digital twin

This repo holds tests and their results only. It uses two sibling repos:
- **`../sim2real`**, the simulation engine: scene writers, pbrt, the camera model,
  `s2r.renderPayloadPoses`;
- **`../payload_vision`**, the flight-side OpenCV detector, ID decoder and tracker.

Neither of those holds study results. This repo is local, with no remote.

| folder | study |
|---|---|
| [`frame_following/`](frame_following/) | track the payload over time in a rendered descent: the shipped ROI tracker, a constant-velocity prototype, and per-frame detection |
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
   Set `PBRT_MAX_SAMPLES=524288` first unless ~12.5 GiB of host RAM is free.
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
