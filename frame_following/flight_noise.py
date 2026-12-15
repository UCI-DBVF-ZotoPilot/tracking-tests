"""Seeded, literature-based flight noise for the frame-following trajectories (prompt 06).

Every parameter is listed with its source in ``trajectories/noise_sources.md`` (CITED or ASSUMPTION);
the constants below carry the same names. The model, per 1 ms integration step:

1. **Wind** (world frame, x east, y north, z up): MIL-F-8785C low-altitude model. Mean wind from the
   20 ft wind W20 through the log shear profile; Dryden gusts u (along the mean wind), v (across),
   w (vertical) with altitude-dependent intensities and length scales, advected past the drone at
   its airspeed (Taylor's frozen turbulence). u is first order, v and w second order (Dryden forms),
   integrated as stochastic ODEs, so the time-varying altitude is handled exactly.
2. **Drone**: the commanded path is the nominal trajectory. A PID position loop (2nd order, natural
   frequency OMEGA_POS) commands a thrust acceleration, reached through a first-order attitude lag
   (OMEGA_ATT, the attitude crossover). Wind acts through linear drag (DRAG_XY: the IRIS+ Yv), the
   rotational turbulence through an attitude disturbance (2nd order, calibrated to IRIS+ flight
   data), whose tilt also accelerates the drone. Tilt = thrust acceleration / g (exact Z-Y-X form).
3. **Camera**: hard mount = drone attitude + propeller vibration (1P tone near F_1P, sampled by the
   global shutter at the frame times, so it aliases, plus broadband). Gimbal = high-pass residual of
   the drone attitude above OMEGA_GIMBAL + the gimbal's own jitter.
4. **Navigation estimate** (what the drone believes): GNSS or RTK horizontal error, baro height
   error, attitude and heading errors. Kept apart from the true pose: the render takes the truth.

Reproducible: one ``numpy.random.SeedSequence(seed)`` is split into named streams (wind, attitude,
vibration, gimbal, nav, wind direction), so the hard and gimbal variants of one seed fly through the
same air, and changing the navigation source does not change the flight.

Attitude convention (shared with s2r.renderPayloadPoses; ``camera_look``): world x east, y north,
z up; heading psi from +y towards +x; aerospace Z-Y-X order: yaw psi, then pitch theta about the drone's
right axis (+ = nose up, which turns the belly and the camera forward), then roll phi about its
forward axis (+ = right side down: the camera turns left). The camera looks
along the drone's down axis with image-up = the drone's forward axis (OpenCV camera: x right, y down,
z forward), so zero roll and pitch is the old nadir camera exactly.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

FT = 0.3048
KT = 0.514444
G = 9.80665

# --- wind: MIL-F-8785C via MathWorks Aerospace Blockset (Dryden, Wind Shear Model) -----------------
W20_KT = {"calm": 0.0, "light": 15.0, "moderate": 30.0, "severe": 45.0}   # wind at 20 ft
Z0_FT = 0.15            # shear roughness length, Category C (terminal flight phases)
H_MIN_TURB_FT = 10.0    # ASSUMPTION: clamp the low-altitude turbulence formulas at 10 ft (3.05 m)
V_TAYLOR_MIN = 0.5      # ASSUMPTION: minimum advection speed (m/s), keeps calm/hover finite

# --- drone (IRIS+ class, 10 in props; Berrios et al. AHS 2017 unless marked) ---------------------
DRAG_XY = 0.1996        # 1/s, |Yv| identified for the IRIS+ (Table 3)
DRAG_Z = 0.5            # 1/s, ASSUMPTION (heave damping; not in the papers read)
OMEGA_ATT = 20.0        # rad/s, attitude-loop crossover (nominal 20; flight 21.6-24.7, Tables 10-12)
OMEGA_POS = 1.5         # rad/s, ASSUMPTION: stock position hold, between PX4-class ~1.3 and PBDR 4
ZETA_POS = 0.7          # ASSUMPTION
KI_RATIO = 0.2          # Ki/Kp = crossover/5 rule of thumb (Berrios et al.)
OMEGA_Z = 2.0           # rad/s, ASSUMPTION: height loop
ZETA_Z = 0.8            # ASSUMPTION

# rotational turbulence -> attitude error, stock "Stabilize" mode in the papers' turbulence
SIGMA_ATT_LIGHT_DEG = 2.17   # (6.66 + 6.35) / 2 / 3: 3-sigma roll/pitch error, Berrios Table 8
RATE_RMS_DEG_S = 5.15        # pitch-rate RMS 0.3-30 rad/s, flight, Juhasz et al. AHS 2017 Table 2
OMEGA_ATT_DIST = RATE_RMS_DEG_S / SIGMA_ATT_LIGHT_DEG   # rad/s: sigma_rate = omega_n sigma for 2nd order
ZETA_ATT_DIST = 0.5          # ASSUMPTION
SIGMA_YAW_LIGHT_DEG = 1.0    # ASSUMPTION (yaw hold)
OMEGA_YAW_DIST = 1.5         # rad/s, ASSUMPTION
ZETA_YAW_DIST = 0.7          # ASSUMPTION
# wind level -> disturbance scale. ASSUMPTION: the papers' day = "light"; then proportional to W20,
# as the MIL gust intensities are; calm keeps a quarter.
LEVEL_SCALE = {"calm": 0.25, "light": 1.0, "moderate": 2.0, "severe": 3.0}

# vibration at the camera (all ASSUMPTION; see noise_sources.md for the reasoning)
SIGMA_VIB_RP_DEG = 0.05      # hard mount, roll and pitch, per axis RMS
SIGMA_VIB_YAW_DEG = 0.02
F_1P_HZ = 95.0               # 10 in prop at hover, ~5700 rpm
F_1P_WANDER_HZ = 3.0         # RMS wander of the motor speed
VIB_TONE_FRACTION = 0.6      # share of the vibration variance in the 1P tone
# gimbal
SIGMA_GIMBAL_DEG = 0.005     # DJI Zenmuse X5S "angular vibration range +/-0.01 deg" read as 2 sigma
OMEGA_GIMBAL = 2 * math.pi * 30.0   # rad/s, ASSUMPTION: stabiliser bandwidth (30 Hz)

# navigation estimate
GNSS_CEP_M = 1.5             # u-blox ZED-F9P standalone, CEP
RTK_CEP_M = 0.01             # ZED-F9P RTK, 0.01 m + 1 ppm CEP (baseline << 1 km)
CEP_TO_SIGMA = 1.1774        # CEP = 1.1774 sigma for a circular normal
GNSS_TAU_S = 100.0           # ASSUMPTION: Gauss-Markov correlation time
RTK_TAU_S = 10.0             # ASSUMPTION
BARO_SIGMA_MBAR = 0.012      # MS5611 RMS resolution at OSR 4096
M_PER_MBAR = 287.05 * 288.15 / (9.80665 * 1013.25)   # sea-level ISA dh/dp = R T / (g p): 8.32 m per hPa
BARO_DRIFT_SIGMA_M = 0.3     # ASSUMPTION: prop-wash / drift, Gauss-Markov
BARO_DRIFT_TAU_S = 30.0      # ASSUMPTION
EST_ATT_SIGMA_DEG = 0.2      # ASSUMPTION: EKF roll/pitch error
EST_ATT_TAU_S = 10.0
EST_YAW_SIGMA_DEG = 2.0      # ASSUMPTION: magnetometer heading error
EST_YAW_TAU_S = 60.0

DT = 1e-3                    # integration step (s)
FPS = 100.0
BURN_IN_S = 60.0             # run the air and the loops this long before t = 0 (stationary start)


def mil_low_altitude(h_m: float, w20_ms: float):
    """MIL-F-8785C low-altitude (< 1000 ft) Dryden parameters at height h (m), W20 (m/s):
    (sigma_u, sigma_v, sigma_w) m/s, (L_u, L_v, L_w) m, mean wind (m/s) from the log shear profile."""
    h_ft = max(h_m / FT, 3.0)
    ht = max(h_ft, H_MIN_TURB_FT)
    k = 0.177 + 0.000823 * ht
    sw = 0.1 * w20_ms
    su = sw / k ** 0.4
    lu = ht / k ** 1.2 * FT
    lw = ht * FT
    u_mean = w20_ms * math.log(h_ft / Z0_FT) / math.log(20.0 / Z0_FT)
    return (su, su, sw), (lu, lu, lw), u_mean


def dryden_psd(omega, sigma, L, V, kind):
    """One-sided Dryden PSD per rad/s of time frequency (integrates to sigma^2 over 0..inf)."""
    tau = L / V
    x = (tau * omega) ** 2
    if kind == "u":
        return sigma ** 2 * 2 * tau / math.pi / (1 + x)
    return sigma ** 2 * tau / math.pi * (1 + 3 * x) / (1 + x) ** 2


def att_dist_psd(omega, sigma, wn, zeta):
    """One-sided PSD per rad/s of the 2nd-order attitude disturbance with variance sigma^2."""
    # y'' + 2 zeta wn y' + wn^2 y = b eta  ->  var = b^2 / (4 zeta wn^3)
    b2 = sigma ** 2 * 4 * zeta * wn ** 3
    return b2 / math.pi / ((wn ** 2 - omega ** 2) ** 2 + (2 * zeta * wn * omega) ** 2)


def camera_look(frm, yaw_deg, pitch_deg, roll_deg):
    """LookAt for the attitude convention above: returns (to, up, d). `to` is the point the height
    h = frm[2] along the optical axis d (on the ground at zero tilt, as before); `up` = drone forward."""
    frm = np.asarray(frm, float)
    sy, cy = math.sin(math.radians(yaw_deg)), math.cos(math.radians(yaw_deg))
    sp, cp = math.sin(math.radians(pitch_deg)), math.cos(math.radians(pitch_deg))
    sr, cr = math.sin(math.radians(roll_deg)), math.cos(math.radians(roll_deg))
    f0, r0, d0 = np.array([sy, cy, 0.0]), np.array([cy, -sy, 0.0]), np.array([0.0, 0.0, -1.0])
    up = f0 * cp + d0 * (-sp)
    d = f0 * (sp * cr) + r0 * (-sr) + d0 * (cp * cr)
    return frm + d * frm[2], up, d


def tilt_from_accel(a_world, yaw_deg):
    """Roll, pitch (deg) that point the thrust to give horizontal acceleration a_world (m/s^2) while
    holding height: a_fwd = -g tan(theta), a_right = g tan(phi) / cos(theta)."""
    s, c = math.sin(math.radians(yaw_deg)), math.cos(math.radians(yaw_deg))
    a_fwd = a_world[0] * s + a_world[1] * c
    a_right = a_world[0] * c - a_world[1] * s
    th = -math.atan(a_fwd / G)
    ph = math.atan(a_right * math.cos(th) / G)
    return math.degrees(ph), math.degrees(th)


def accel_from_tilt(roll_deg, pitch_deg, yaw_deg):
    """Inverse of tilt_from_accel: horizontal world acceleration of a level-holding tilted thrust."""
    th, ph = math.radians(pitch_deg), math.radians(roll_deg)
    a_fwd = -G * math.tan(th)
    a_right = G * math.tan(ph) / math.cos(th)
    s, c = math.sin(math.radians(yaw_deg)), math.cos(math.radians(yaw_deg))
    return a_fwd * s + a_right * c, a_fwd * c - a_right * s


@dataclass
class Flight:
    t: np.ndarray
    nominal: dict
    true: dict                     # dx, dy, h, yaw, drone_roll, drone_pitch (per frame)
    camera: dict                   # roll, pitch, yaw (per frame)
    estimate: dict
    wind: dict                     # mean (per frame), gust_u/v/w (per frame), and long-run info
    info: dict = field(default_factory=dict)


def _gm(rng, n, dt, sigma, tau):
    """Gauss-Markov sequence (stationary start)."""
    phi = math.exp(-dt / tau)
    q = sigma * math.sqrt(1 - phi * phi)
    e = rng.standard_normal(n)
    out = np.empty(n)
    x = sigma * e[0]
    for i in range(n):
        if i:
            x = phi * x + q * e[i]
        out[i] = x
    return out


def simulate(nominal_fn, n_frames: int, wind: str = "light", mount: str = "hard", seed: int = 1,
             nav: str = "gnss", fps: float = FPS, record_dense: bool = False) -> Flight:
    """Fly the nominal path nominal_fn(t) -> (dx, dy, h, yaw_deg) through the noise model.
    Frames are at t = i / fps, i = 0..n_frames-1 (descent_100fps.csv uses the same grid)."""
    if wind not in W20_KT:
        raise ValueError(f"wind must be one of {list(W20_KT)}")
    if mount not in ("hard", "gimbal"):
        raise ValueError("mount must be hard or gimbal")
    ss = np.random.SeedSequence(seed)
    s_dir, s_wind, s_att, s_vib, s_gim, s_nav = ss.spawn(6)
    w20 = W20_KT[wind] * KT
    scale = LEVEL_SCALE[wind]
    wind_az = float(np.random.default_rng(s_dir).uniform(0, 360))     # direction the wind blows TO
    ew = np.array([math.sin(math.radians(wind_az)), math.cos(math.radians(wind_az))])
    ec = np.array([ew[1], -ew[0]])                                     # across-wind unit vector

    t_frames = np.arange(n_frames) / fps
    t_end = t_frames[-1]
    sub = int(round(1.0 / (fps * DT)))
    n_burn = int(round(BURN_IN_S / DT))
    n_run = (n_frames - 1) * sub + 1
    n_tot = n_burn + n_run
    rw = np.random.default_rng(s_wind).standard_normal((n_tot, 3))
    ra = np.random.default_rng(s_att).standard_normal((n_tot, 3))
    sq = math.sqrt(DT)

    # nominal on the fine grid. Burn-in: the t = 0 pose, with the t = 0 velocity and acceleration
    # (only the errors are integrated, so the pose itself need not move; holding a(0) keeps the
    # thrust trimmed for it, so t = 0 has no artificial tilt transient).
    tf = np.concatenate([np.zeros(n_burn), np.arange(n_run) * DT])
    nx, ny, nh, nyaw = (np.asarray(v, float) for v in nominal_fn(tf))
    nvx, nvy, nvz, nax, nay, naz = (np.zeros(n_tot) for _ in range(6))
    for p, v, a in ((nx, nvx, nax), (ny, nvy, nay), (nh, nvz, naz)):
        v[n_burn:] = np.gradient(p[n_burn:], DT, edge_order=2)   # 2nd order at the ends: a(0) is
        a[n_burn:] = np.gradient(v[n_burn:], DT, edge_order=2)   # the burn-in trim, so it must be right
        v[:n_burn] = v[n_burn]
        a[:n_burn] = a[n_burn]

    kp, kd = OMEGA_POS ** 2, 2 * ZETA_POS * OMEGA_POS
    ki = KI_RATIO * OMEGA_POS * kp
    kpz, kdz = OMEGA_Z ** 2, 2 * ZETA_Z * OMEGA_Z
    kiz = KI_RATIO * OMEGA_Z * kpz
    sa = math.radians(SIGMA_ATT_LIGHT_DEG) * scale
    sy_ = math.radians(SIGMA_YAW_LIGHT_DEG) * scale
    ba = sa * math.sqrt(4 * ZETA_ATT_DIST * OMEGA_ATT_DIST ** 3)
    by = sy_ * math.sqrt(4 * ZETA_YAW_DIST * OMEGA_YAW_DIST ** 3)

    # states
    gu = 0.0; gv = np.zeros(2); gw = np.zeros(2)                # Dryden filter states
    ex = np.zeros(2); ev = np.zeros(2); ei = None               # horizontal error, velocity, integrator
    aT = None                                                   # thrust acceleration (world, horizontal)
    ez = 0.0; evz = 0.0; eiz = 0.0
    ar = np.zeros(2); ap = np.zeros(2); ay = np.zeros(2)       # attitude disturbance (angle, rate) rad
    rec = {k: np.empty(n_frames) for k in ("dx", "dy", "h", "yaw", "roll", "pitch", "gu", "gv", "gw",
                                            "umean", "su", "lu", "vt")}
    dense = {k: [] for k in ("roll", "pitch")} if record_dense else None
    hp_state = None
    gim_r = np.empty(n_frames); gim_p = np.empty(n_frames)
    wc_r = 1.0 / (1.0 + OMEGA_GIMBAL * DT)                      # backward-Euler high-pass coefficient
    for k in range(n_tot):
        h = nh[k] + ez
        (su_, sv_, sw_), (lu, lv, lw), umean = mil_low_altitude(h, w20)
        vnom_h = math.hypot(nvx[k], nvy[k])
        vt = max(math.hypot(umean, vnom_h) if umean > 0 else vnom_h, V_TAYLOR_MIN)
        # Dryden: u (1st order OU), v and w (2nd order, (1 + sqrt3 tau s)/(1 + tau s)^2)
        tu = lu / vt
        gu += -gu / tu * DT + su_ * math.sqrt(2 / tu) * sq * rw[k, 0]
        outs = []
        for st, sig, L, r in ((gv, sv_, lv, rw[k, 1]), (gw, sw_, lw, rw[k, 2])):
            tau = L / vt
            x1, x2 = st
            st[0] = x1 + x2 * DT
            st[1] = x2 + (-x1 / tau ** 2 - 2 * x2 / tau) * DT + sq * r
            outs.append(sig * math.sqrt(tau) / tau ** 2 * (st[0] + math.sqrt(3) * tau * st[1]))
        gvv, gww = outs
        air = (umean + gu) * ew + gvv * ec                       # air velocity (world, horizontal)
        # attitude disturbance (roll, pitch, yaw), 2nd order each
        for st, w_, z_, b_, r in ((ar, OMEGA_ATT_DIST, ZETA_ATT_DIST, ba, ra[k, 0]),
                                  (ap, OMEGA_ATT_DIST, ZETA_ATT_DIST, ba, ra[k, 1]),
                                  (ay, OMEGA_YAW_DIST, ZETA_YAW_DIST, by, ra[k, 2])):
            st[0] += st[1] * DT
            st[1] += (-w_ * w_ * st[0] - 2 * z_ * w_ * st[1]) * DT + b_ * sq * r
        yaw = nyaw[k] + math.degrees(ay[0])
        vtrue = np.array([nvx[k], nvy[k]]) + ev
        drag = DRAG_XY * (air - vtrue)
        if ei is None:                                           # start trimmed against the mean wind
            ei = drag.copy()
            aT = -drag.copy() + np.array([nax[k], nay[k]])
            eiz = 0.0
        acmd = np.array([nax[k], nay[k]]) - kp * ex - kd * ev - ei
        aT = aT + (acmd - aT) * min(1.0, OMEGA_ATT * DT)        # first-order attitude response
        rT, pT = tilt_from_accel(aT, yaw)
        roll = rT + math.degrees(ar[0])
        pitch = pT + math.degrees(ap[0])
        a_tilt = np.array(accel_from_tilt(roll, pitch, yaw))     # what the tilted thrust really gives
        acc = a_tilt + drag
        ei = ei + ki * ex * DT
        ev = ev + (acc - np.array([nax[k], nay[k]])) * DT
        ex = ex + ev * DT
        # height
        azd = DRAG_Z * (gww - evz)        # the nominal climb/sink drag is in the thrust feedforward
        az = -kpz * ez - kdz * evz - eiz + azd
        eiz += kiz * ez * DT
        evz += az * DT
        ez += evz * DT
        # gimbal residual: high-pass of the drone's roll/pitch above OMEGA_GIMBAL
        if hp_state is None:
            hp_state = [roll, pitch, 0.0, 0.0]
        yr = wc_r * (hp_state[2] + roll - hp_state[0]); yp = wc_r * (hp_state[3] + pitch - hp_state[1])
        hp_state = [roll, pitch, yr, yp]
        j = k - n_burn
        if j >= 0 and j % sub == 0:
            i = j // sub
            rec["dx"][i], rec["dy"][i] = nx[k] + ex[0], ny[k] + ex[1]
            rec["h"][i], rec["yaw"][i] = h, yaw
            rec["roll"][i], rec["pitch"][i] = roll, pitch
            rec["gu"][i], rec["gv"][i], rec["gw"][i] = gu, gvv, gww
            rec["umean"][i], rec["su"][i], rec["lu"][i], rec["vt"][i] = umean, su_, lu, vt
            gim_r[i], gim_p[i] = yr, yp
        if dense is not None and j >= 0:
            dense["roll"].append(roll); dense["pitch"].append(pitch)

    # vibration at the frame times (the global shutter samples it; 0.05 ms exposure: no blur)
    rv = np.random.default_rng(s_vib)
    f1p = F_1P_HZ + _gm(rv, n_frames, 1 / fps, F_1P_WANDER_HZ, 2.0)
    vib = {}
    for ax, sig in (("roll", SIGMA_VIB_RP_DEG), ("pitch", SIGMA_VIB_RP_DEG), ("yaw", SIGMA_VIB_YAW_DEG)):
        amp = sig * math.sqrt(2 * VIB_TONE_FRACTION)
        phase = 2 * math.pi * np.cumsum(f1p) / fps + rv.uniform(0, 2 * math.pi)
        vib[ax] = amp * np.sin(phase) + sig * math.sqrt(1 - VIB_TONE_FRACTION) * rv.standard_normal(n_frames)
    if mount == "hard":
        cam = {"roll": rec["roll"] + vib["roll"], "pitch": rec["pitch"] + vib["pitch"], "yaw": rec["yaw"] + vib["yaw"]}
    else:
        rg = np.random.default_rng(s_gim)
        cam = {"roll": gim_r + SIGMA_GIMBAL_DEG * rg.standard_normal(n_frames),
               "pitch": gim_p + SIGMA_GIMBAL_DEG * rg.standard_normal(n_frames),
               "yaw": rec["yaw"] + SIGMA_GIMBAL_DEG * rg.standard_normal(n_frames)}

    # navigation estimate (separate stream: changing nav does not change the flight)
    rn = np.random.default_rng(s_nav)
    dtf = 1 / fps
    if nav == "gnss":
        sh, tau = GNSS_CEP_M / CEP_TO_SIGMA, GNSS_TAU_S
    elif nav == "rtk":
        sh, tau = RTK_CEP_M / CEP_TO_SIGMA, RTK_TAU_S
    else:
        raise ValueError("nav must be gnss or rtk")
    est = {
        "dx": rec["dx"] + _gm(rn, n_frames, dtf, sh, tau),
        "dy": rec["dy"] + _gm(rn, n_frames, dtf, sh, tau),
        "h": rec["h"] + BARO_SIGMA_MBAR * M_PER_MBAR * rn.standard_normal(n_frames)
             + _gm(rn, n_frames, dtf, BARO_DRIFT_SIGMA_M, BARO_DRIFT_TAU_S),
        "yaw": rec["yaw"] + _gm(rn, n_frames, dtf, EST_YAW_SIGMA_DEG, EST_YAW_TAU_S),
        "roll": rec["roll"] + _gm(rn, n_frames, dtf, EST_ATT_SIGMA_DEG, EST_ATT_TAU_S),
        "pitch": rec["pitch"] + _gm(rn, n_frames, dtf, EST_ATT_SIGMA_DEG, EST_ATT_TAU_S),
    }
    nomf = nominal_fn(t_frames)
    info = {"seed": seed, "wind": wind, "mount": mount, "nav": nav, "w20_ms": w20, "wind_to_azimuth_deg": wind_az,
            "level_scale": scale, "t_end_s": float(t_end)}
    flight = Flight(t=t_frames, nominal=dict(zip(("dx", "dy", "h", "yaw"), (np.asarray(v, float) for v in nomf))),
                    true={"dx": rec["dx"], "dy": rec["dy"], "h": rec["h"], "yaw": rec["yaw"],
                          "drone_roll": rec["roll"], "drone_pitch": rec["pitch"]},
                    camera=cam, estimate=est,
                    wind={"umean": rec["umean"], "gu": rec["gu"], "gv": rec["gv"], "gw": rec["gw"],
                          "sigma_u": rec["su"], "L_u": rec["lu"], "v_taylor": rec["vt"]},
                    info=info)
    if dense is not None:
        flight.info["dense"] = {k: np.asarray(v) for k, v in dense.items()}
    return flight
