# CLAUDE.md: tracking_tests (DBVF studies and results)

Studies of the flight detector (`../payload_vision`) on frames rendered by the digital twin (`../sim2real`).
**All results and reports live here**, never in the other two repos. See `README.md` for the table of
studies and results.

## The three repos (siblings under one folder; folder names matter)

- `../sim2real`: the engine. **Read its `CLAUDE.md` first:** GPU safety, pushing and editing rules apply
  here too. The current state and next steps are in its `RESUME.md`.
- `../payload_vision`: the detector package, installed editable into `../sim2real/.venv`.
- `tracking_tests` (this): trajectories, sweeps, scoring scripts, results.

All three are private repos in the UCI-DBVF-ZotoPilot GitHub org (remote `dbvf`). Push only when the user
asks, and only there.

## Rules specific to this repo

- **Renders aren't versioned** (`frame_following/renders/`); results, reports and trajectories are.
  Large videos stay untracked.
- **Rendering runs through sim2real** (`s2r.renderPayloadPoses`), one GPU job at a time. Stop a sweep only by
  creating `../sim2real/work/STOP_SWEEP`. **Never kill pbrt or MATLAB.**
- **Sweeps are resumable:** finished frames are skipped. `frame_following/time_of_day/run_sweep.ps1` is the
  template (relative paths, memory wait, retries, clean stop).
- **Keep paths relative.** Use `paths.py` and `$PSScriptRoot`, not `C:\Users\...`. Older results may still
  mention absolute paths; that's history.
- **Before rendering anything long,** prove it on 1-3 frames (`'DryRun'` first), then report the plan with a
  frame count and time estimate.
- **Reports start with a plain-language summary.** Say which machine or GPU rendered what when it
  matters (e.g. the time-of-day sweep was split between two machines).

## In progress (2026-12-15)

- **The time-of-day sweep (08:00–18:00 + drone shadow):** 752 of 1,120 frames are done. Finish
  `frame_following/time_of_day/jobs_remaining.csv` on the desktop (`../sim2real/docs/HANDOFF_test_render.md`
  section 6). Then score with `frame_following/time_of_day/eval_tod.py` and write
  `frame_following/results/time_of_day/report.md`.
- **Next:** CPU/GPU pipelining (`../sim2real/docs/prompts/10-cpu-gpu-pipelining.md`), then the dual-conic
  detector test.
