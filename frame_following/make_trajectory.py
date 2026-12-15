"""Write a camera trajectory for s2r.renderPayloadPoses: a precision-landing descent over the payload.

    <sim2real>/.venv/Scripts/python.exe frame_following/make_trajectory.py descent [--frames 40]
    <sim2real>/.venv/Scripts/python.exe frame_following/make_trajectory.py descent_noisy --wind moderate \
        --mount hard --seed 1                       # 601 frames at 100 FPS, literature flight noise
    <sim2real>/.venv/Scripts/python.exe frame_following/make_trajectory.py defaults   # prompt 06 set

Noisy trajectories (flight_noise.py; parameters and sources in trajectories/noise_sources.md):

* ``descent_noisy``: the descent's nominal path without the sine wobble (10 -> 2 m in 6 s, start
  offset (1.2, -0.8) m converging exponentially, heading 0 -> 25 deg), flown through Dryden wind,
  a closed-loop multirotor, attitude disturbance and camera vibration. Adds ``cam_roll_deg`` and
  ``cam_pitch_deg`` (camera attitude, the convention in flight_noise.camera_look) plus the drone's
  own roll/pitch; writes the navigation estimate to ``<name>_estimate.csv`` and the settings and
  image-motion statistics to ``<name>_meta.json``.
* ``descent_mounted`` (prompt 08): ``descent_noisy``'s horizontal path and heading with a land-mode
  height profile (speed tapering 1.73 -> 1.0 m/s, 10 -> 2 m in 6 s), flown with flight_noise's
  ``mounted_realistic`` profile (PX4 vertical cascade with estimate errors: descent-rate surging;
  attitude jitter with a closed-loop band and bursts; yaw wander). ``--profile`` overrides the
  per-kind default (06 for the other kinds).
* ``ascent_noisy``: a go-around after an aborted landing: from the descent's end point at 2 m,
  holding position over the payload (still on the ground) while climbing to 10 m in 6 s on a
  minimum-jerk profile (peak 2.5 m/s), heading held at 25 deg.

Trajectories (camera position relative to the payload, metres; heading in degrees):

* ``descent``: 10 m -> 2 m in 6 s (1.33 m/s, the final approach). The drone starts offset
  (1.2, -0.8) m, converging on the payload with an exponential decay plus a 0.25 m wind wobble
  (0.6 Hz); the heading drifts from 0 to 25 degrees.
* ``hover``: 5 m, 3 s, small station-keeping wander (0.15 m), heading +/-5 degrees: the easy case.

Rendered frames are sparse in time (40 frames over 6 s = 6.7 Hz) while the B0332 runs at 100 FPS, so
the image moves ~15x further between consecutive rendered frames than between real ones: a harder
test of frame following than flight. The script prints that motion so the report can state it.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

RING_Z = 0.405 + 0.03     # ring height above the soil on grass (sim2real assets/payload/geometry.json)


def descent(n: int):
    t = np.linspace(0.0, 6.0, n)
    h = 10.0 - (10.0 - 2.0) * t / 6.0
    decay = np.exp(-t / 2.0)
    dx = 1.2 * decay + 0.25 * np.sin(2 * math.pi * 0.6 * t)
    dy = -0.8 * decay + 0.25 * np.cos(2 * math.pi * 0.6 * t + 0.7) - 0.25 * math.cos(0.7) * decay
    yaw = 25.0 * t / 6.0
    return t, dx, dy, h, yaw


def hover(n: int):
    t = np.linspace(0.0, 3.0, n)
    h = np.full_like(t, 5.0)
    dx = 0.15 * np.sin(2 * math.pi * 0.4 * t)
    dy = 0.15 * np.sin(2 * math.pi * 0.27 * t + 1.0)
    yaw = 5.0 * np.sin(2 * math.pi * 0.2 * t)
    return t, dx, dy, h, yaw


OUTER_RING_M = 0.148     # outermost ring's outer radius (layout used for descent100_full, @k7)
GATE_RING_M = 0.125      # the tracker's ROI gate is 0.5 x this ring's radius (as printed for the smooth paths)
W_IMG, H_IMG = 1280, 800


def descent_nominal(t):
    """The descent without its sine 'wind wobble': the noise model supplies the wind."""
    t = np.asarray(t, float)
    decay = np.exp(-t / 2.0)
    return 1.2 * decay, -0.8 * decay, 10.0 - 8.0 * t / 6.0, 25.0 * t / 6.0


def ascent_nominal(t):
    """Go-around: from the descent's end point, climb 2 -> 10 m in 6 s (minimum jerk), holding position."""
    t = np.asarray(t, float)
    x0, y0, _, yaw0 = (float(v) for v in descent_nominal(6.0))
    s = np.clip(t / 6.0, 0.0, 1.0)
    mj = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
    return np.full_like(t, x0), np.full_like(t, y0), 2.0 + 8.0 * mj, np.full_like(t, yaw0)


def land_taper_k(v_final, dh, t_total):
    """Rate k (1/s) of a land-mode speed taper v(h) = v_final + k (h - h_end) that covers dh metres in
    t_total s: v decays as exp(-k t), so v_final + k dh = v_final exp(k t_total) (bisection)."""
    lo, hi = 1e-6, 5.0
    for _ in range(200):
        k = (lo + hi) / 2
        if v_final + k * dh - v_final * math.exp(k * t_total) > 0:
            lo = k
        else:
            hi = k
    return (lo + hi) / 2


def descent_mounted_nominal(t, h0=10.0, h1=2.0, T=6.0):
    """Prompt 08: land-mode descent 10 -> 2 m in 6 s. Speed tapers linearly with height (PX4's
    MPC_LAND_ALT1 -> ALT2 taper, ArduPilot's two-stage LAND_SPEED_HIGH -> LAND_SPEED), compressed into
    the 601-frame render budget: ~1.73 m/s at 10 m down to V_LAND_FINAL_MS = 1.0 m/s at 2 m. The
    horizontal convergence and the heading are descent_nominal's."""
    import flight_noise as fn
    t = np.asarray(t, float)
    v1 = fn.mounted_params["V_LAND_FINAL_MS"]
    k = land_taper_k(v1, h0 - h1, T)
    u = (v1 + k * (h0 - h1)) * np.exp(-k * np.clip(t, 0.0, None))     # speed, m/s
    h = h1 + (u - v1) / k
    x, y, _, yaw = descent_nominal(t)
    return x, y, h, yaw


NOISY = {"descent_noisy": descent_nominal, "ascent_noisy": ascent_nominal, "descent_mounted": descent_mounted_nominal}
KIND_PROFILE = {"descent_mounted": "mounted_realistic"}          # others: prompt 06's model


def image_track(dx, dy, h, yaw, roll=None, pitch=None):
    """Payload ring centre per frame (distorted px, sim2real's projection via truth.py, camera attitude
    by flight_noise.camera_look), the outer ring's radius in px, and the in-frame flag."""
    from flight_noise import camera_look
    from truth import K, ring_centre_px
    n = len(dx)
    roll = np.zeros(n) if roll is None else roll
    pitch = np.zeros(n) if pitch is None else pitch
    uv = np.empty((n, 2))
    ok = np.empty(n, bool)
    for i in range(n):
        frm = np.array([dx[i], dy[i], h[i]])
        to, up, _ = camera_look(frm, yaw[i], pitch[i], roll[i])
        uv[i], ok[i] = ring_centre_px(frm, up, (0.0, 0.0), RING_Z, to)
    z = np.asarray(h) - RING_Z
    return uv, OUTER_RING_M * K[0, 0] / z, GATE_RING_M * K[0, 0] / z, ok


def motion_stats(uv, r_px, gate_px, ok):
    """px/frame motion of the payload and its closest approach to the frame edge."""
    step = np.linalg.norm(np.diff(uv, axis=0), axis=1)
    edge_c = np.minimum.reduce([uv[:, 0], W_IMG - uv[:, 0], uv[:, 1], H_IMG - uv[:, 1]])
    edge_r = edge_c - r_px
    i = int(np.argmin(edge_r))
    over = step > 0.5 * gate_px[1:]
    return {"step_px_median": float(np.median(step)), "step_px_p95": float(np.percentile(step, 95)),
            "step_px_max": float(step.max()), "step_px_max_frame": int(np.argmax(step) + 1),
            "centre_offset_px_max": float(np.linalg.norm(uv - [640.0, 400.0], axis=1).max()),
            "edge_clearance_centre_px_min": float(edge_c.min()),
            "edge_clearance_outer_ring_px_min": float(edge_r[i]), "edge_clearance_min_frame": i,
            "frames_out_of_view": int((~ok).sum()),
            "steps_over_half_gate": int(over.sum()), "gate_px_range": [float(gate_px.min()), float(gate_px.max())]}


def write_noisy(kind, wind, mount, seed, nav, frames, out_dir, quiet=False, profile=None):
    import flight_noise as fn
    profile = profile or KIND_PROFILE.get(kind, "06")
    kw = {} if profile == "06" else {"profile": profile}
    fl = fn.simulate(NOISY[kind], frames, wind=wind, mount=mount, seed=seed, nav=nav, **kw)
    name = f"{kind}_{wind}_s{seed}" + ("_gimbal" if mount == "gimbal" else "") + ("" if nav == "gnss" else f"_{nav}")
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / f"{name}.csv"
    tr, cam, est = fl.true, fl.camera, fl.estimate
    with csv_path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["frame", "t_s", "cam_dx_m", "cam_dy_m", "height_m", "cam_yaw_deg", "cam_roll_deg",
                    "cam_pitch_deg", "drone_roll_deg", "drone_pitch_deg"])
        for i in range(frames):
            w.writerow([i, f"{fl.t[i]:.4f}", f"{tr['dx'][i]:.5f}", f"{tr['dy'][i]:.5f}", f"{tr['h'][i]:.5f}",
                        f"{cam['yaw'][i]:.4f}", f"{cam['roll'][i]:.4f}", f"{cam['pitch'][i]:.4f}",
                        f"{tr['drone_roll'][i]:.4f}", f"{tr['drone_pitch'][i]:.4f}"])
    with (out_dir / f"{name}_estimate.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["frame", "t_s", "est_dx_m", "est_dy_m", "est_height_m", "est_yaw_deg", "est_roll_deg",
                    "est_pitch_deg"])
        for i in range(frames):
            w.writerow([i, f"{fl.t[i]:.4f}", f"{est['dx'][i]:.5f}", f"{est['dy'][i]:.5f}", f"{est['h'][i]:.5f}",
                        f"{est['yaw'][i]:.4f}", f"{est['roll'][i]:.4f}", f"{est['pitch'][i]:.4f}"])
    # read the CSV back so the statistics describe exactly what will be rendered
    T = np.genfromtxt(csv_path, delimiter=",", names=True)
    uv, r_px, gate, ok = image_track(T["cam_dx_m"], T["cam_dy_m"], T["height_m"], T["cam_yaw_deg"],
                                     T["cam_roll_deg"], T["cam_pitch_deg"])
    stats = motion_stats(uv, r_px, gate, ok)
    params = {k: v for k, v in vars(fn).items() if k.isupper() and isinstance(v, (int, float, dict))}
    meta = {"name": name, "kind": kind, "frames": frames, "fps": fn.FPS, **fl.info, "image_motion": stats,
            "attitude": {k: {"mean": float(np.mean(v)), "std": float(np.std(v)), "absmax": float(np.abs(v).max())}
                         for k, v in (("cam_roll_deg", cam["roll"]), ("cam_pitch_deg", cam["pitch"]),
                                      ("drone_roll_deg", tr["drone_roll"]), ("drone_pitch_deg", tr["drone_pitch"]))},
            "position_error_vs_nominal_m": {k: float(np.std(tr[k] - fl.nominal[k])) for k in ("dx", "dy", "h")},
            "params": params, "sources": "trajectories/noise_sources.md"}
    if profile != "06":
        meta["profile_params"] = fn.mounted_params
    (out_dir / f"{name}_meta.json").write_text(json.dumps(meta, indent=1))
    if not quiet:
        print(f"wrote {csv_path.name} (+ _estimate.csv, _meta.json): wind {wind} (to {fl.info['wind_to_azimuth_deg']:.0f} deg), "
              f"{mount} mount; payload px/frame median {stats['step_px_median']:.2f}, p95 {stats['step_px_p95']:.2f}, "
              f"max {stats['step_px_max']:.2f}; outer ring nearest the edge {stats['edge_clearance_outer_ring_px_min']:.0f} px "
              f"(frame {stats['edge_clearance_min_frame']}); out of view {stats['frames_out_of_view']} frames")
    return csv_path, fl, uv, stats


DEFAULTS = [("descent_noisy", "light", "hard"), ("descent_noisy", "moderate", "hard"),
            ("ascent_noisy", "light", "hard"), ("ascent_noisy", "moderate", "hard"),
            ("descent_noisy", "moderate", "gimbal")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name", choices=["descent", "hover", "descent_noisy", "ascent_noisy", "descent_mounted", "defaults"])
    ap.add_argument("--profile", choices=["06", "mounted_realistic"], default=None,
                    help="noise profile (default: mounted_realistic for descent_mounted, else 06)")
    ap.add_argument("--frames", type=int, default=None, help="default 40 (descent, hover), 601 (noisy)")
    ap.add_argument("--out", type=Path, default=None, help="CSV path (default trajectories/<name>.csv)")
    ap.add_argument("--wind", choices=["calm", "light", "moderate", "severe"], default="light")
    ap.add_argument("--mount", choices=["hard", "gimbal"], default="hard")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--nav", choices=["gnss", "rtk"], default="gnss", help="navigation-estimate source")
    a = ap.parse_args()
    if a.name in NOISY or a.name == "defaults":
        out_dir = a.out or HERE / "trajectories"
        jobs = DEFAULTS if a.name == "defaults" else [(a.name, a.wind, a.mount)]
        for kind, wind, mount in jobs:
            write_noisy(kind, wind, mount, a.seed, a.nav, a.frames or 601, out_dir,
                        profile=a.profile if a.name != "defaults" else None)
        return
    a.frames = a.frames or 40
    t, dx, dy, h, yaw = {"descent": descent, "hover": hover}[a.name](a.frames)
    out = a.out or HERE / "trajectories" / f"{a.name}.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["frame", "t_s", "cam_dx_m", "cam_dy_m", "height_m", "cam_yaw_deg"])
        for i in range(len(t)):
            w.writerow([i, f"{t[i]:.4f}", f"{dx[i]:.4f}", f"{dy[i]:.4f}", f"{h[i]:.4f}", f"{yaw[i]:.3f}"])
    # expected image motion of the payload between consecutive rendered frames (sim2real's projection)
    from truth import K, ring_centre_px
    fx = K[0, 0]
    z = h - RING_Z
    px = []
    for i in range(len(t)):
        up = (math.sin(math.radians(yaw[i])), math.cos(math.radians(yaw[i])), 0.0)
        uv, _ = ring_centre_px((dx[i], dy[i], h[i]), up, (0.0, 0.0), RING_Z)
        px.append(uv - np.array([640.0, 400.0]))
    px = np.array(px)
    step = np.linalg.norm(np.diff(px, axis=0), axis=1)
    rings_a = 0.125 * fx / z               # outer white band's outer radius in px (0.125 m)
    print(f"wrote {out}: {len(t)} frames over {t[-1]:.1f} s ({(len(t) - 1) / t[-1]:.1f} Hz); "
          f"payload image offset from centre up to {np.abs(px).max():.0f} px; "
          f"motion between frames median {np.median(step):.1f} px, max {step.max():.1f} px "
          f"(tracker ROI gate 0.5 x ring radius = {0.5 * rings_a.min():.0f}-{0.5 * rings_a.max():.0f} px); "
          f"at 100 FPS the same path moves {np.median(step) * (len(t) - 1) / t[-1] / 100:.2f} px per frame")


if __name__ == "__main__":
    main()
