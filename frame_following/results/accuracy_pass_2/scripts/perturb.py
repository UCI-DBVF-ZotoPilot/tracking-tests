"""Perturbation harness (trust metric, part 3): perturb each frame's 2_sensor_dn.png within a fidelity gap's
range, re-apply the camera's measured MJPEG stage, and re-track. CPU only; no rendering.

    python perturb.py descent100_full [--only psf,contrast] [--stride 1] [--pf-stride 10] [--tag NAME]

All perturbations except `tilt` are IMAGE-SPACE APPROXIMATIONS of what a camera-stage or scene change would
do (labelled in GAPS). They act on the linear signal s (the measured tone curve inverted), so optical and
sensor effects are applied where they physically occur, but the render's own clipping, quantisation and
noise are already baked in. `tilt` (a camera rotation) is a pure homography for a pinhole camera: exact
up to resampling (control: tilt 0 through the same remap).

Per perturbation level it runs the shipped Tracker over every frame (continuity, error by height band,
ID every 5th found frame) and per-frame detect on every pf-stride-th frame (detection without memory).
Writes data/perturb_<seq>[_tag].json.
"""
from __future__ import annotations

import argparse
import io
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

import common as C
from payload_vision import Tracker, decode_id, detect

SIM2REAL = C.FF.parent.parent / "sim2real"
TC = json.loads((SIM2REAL / "assets/camera/sensor/tone_curve.json").read_text())
S_CLIP, Z_CLIP = 62.0, 243.0            # twinRender: full-well swing -> s 62, gain-0 plateau 243 DN
FWELL = 10000.0                         # PLACEHOLDER full well (twinRender default)
S_PER_E = 256 / FWELL / (256 - TC["black"]) * S_CLIP
sN = np.r_[np.asarray(TC["s_nodes"], float), S_CLIP]
zN = np.r_[np.asarray(TC["z_nodes"], float), Z_CLIP]
LUMA = json.loads((SIM2REAL / "assets/camera/mjpeg/b0332_probe.json").read_text())["mjpeg"]["quant_tables"]["0"]


def to_s(dn):
    """Output DN -> linear signal s (tone curve inverted; DN at/below black -> 0)."""
    return np.interp(dn.astype(np.float64), zN, sN)


def to_dn(s, rng=None):
    z = np.interp(np.clip(s, 0, None), sN, zN)
    z[s >= S_CLIP] = Z_CLIP
    return np.clip(np.round(z), 0, 243).astype(np.uint8)


def mjpeg(dn, quality=None):
    """The camera's MJPEG stage: measured luma table (default) or an IJG quality; None-> as camera."""
    buf = io.BytesIO()
    im = Image.fromarray(dn, "L")
    if quality is None:
        im.save(buf, format="JPEG", qtables=[LUMA], subsampling=0, optimize=False)
    elif quality == "none":
        return dn
    else:
        im.save(buf, format="JPEG", quality=int(quality), subsampling=0, optimize=False)
    return np.array(Image.open(io.BytesIO(buf.getvalue())).convert("L"))


def sigma_model(pose):
    """The twin's blur sigma (px) at the subject distance (twinRender: s0 0.43, G 0.31, focus 0.67 m)."""
    z = pose["height_m"] - 0.431
    return math.hypot(0.43, 0.31 * abs(1 / z - 1 / 0.67))


def payload_mask(pose, shape, scale=0.155 / 0.148):
    """Payload disc (outer casing, r 0.155 m) in the image, from the exact code_out ellipse."""
    c, a, b, _ = C.edge_ellipse(pose, *C.EDGES["code_out"])
    m = np.zeros(shape, np.uint8)
    cv2.ellipse(m, ((float(c[0]), float(c[1])), (2 * a * scale + 2, 2 * b * scale + 2), 0), 1, -1)
    return m.astype(bool), c, a


# ---- perturbations: f(dn, pose, level, rng) -> (dn', mjpeg quality or None, truth override or None)
def p_psf(dn, pose, k, rng):
    s = to_s(dn)
    sx = sigma_model(pose) * math.sqrt(max(k * k - 1, 0))
    return to_dn(cv2.GaussianBlur(s, (0, 0), sx) if sx > 0 else s), None, None


def p_contrast(dn, pose, beta, rng):
    """Black plastic brighter / paint darker in NIR: on the payload disc, s' = s + beta (s_white - s)."""
    s = to_s(dn)
    m, _, _ = payload_mask(pose, dn.shape)
    sw = np.percentile(s[m], 97)
    s2 = s.copy()
    s2[m] = s[m] + beta * (sw - s[m])
    return to_dn(s2), None, None


def p_exposure(dn, pose, g, rng):
    return to_dn(to_s(dn) * g), None, None


def p_fullwell(dn, pose, k, rng):
    """Full well / conversion gain k x smaller than the placeholder: extra shot noise var s*S_PER_E*(k-1)."""
    s = to_s(dn)
    return to_dn(s + rng.standard_normal(s.shape) * np.sqrt(np.maximum(s, 0) * S_PER_E * (k - 1))), None, None


def p_vignette(dn, pose, c, rng):
    """Lens falloff 1 - c (r / r_corner)^2 in the linear signal, AE restoring the frame mean."""
    h, w = dn.shape
    y, x = np.mgrid[0:h, 0:w]
    r2 = ((x - C.K[0, 2]) ** 2 + (y - C.K[1, 2]) ** 2) / ((w / 2) ** 2 + (h / 2) ** 2)
    v = 1 - c * r2
    return to_dn(to_s(dn) * v / v.mean()), None, None


def p_mjpeg(dn, pose, q, rng):
    return dn, q, None


def p_shadow(dn, pose, f, rng):
    """Darker shadows (sky level, gap 7): on the payload disc, signal below the disc's median x f."""
    s = to_s(dn)
    m, _, _ = payload_mask(pose, dn.shape)
    med = np.median(s[m])
    s2 = s.copy()
    sel = m & (s < med)
    s2[sel] = s[sel] * f + (1 - f) * 0.0
    return to_dn(s2), None, None


_TILT_MAPS: dict = {}


def p_tilt(dn, pose, deg, rng):
    """Camera rotated by deg about the axis at 45 deg in the image plane: exact homography + resample."""
    h, w = dn.shape
    ax = np.array([1.0, 1.0, 0.0]) / math.sqrt(2)
    R = cv2.Rodrigues(ax * math.radians(deg))[0]
    if (deg, h, w) not in _TILT_MAPS:
        ys, xs = np.mgrid[0:h, 0:w].astype(np.float64)
        pts = np.c_[xs.ravel(), ys.ravel()].reshape(-1, 1, 2)
        nrm = cv2.undistortPoints(pts, C.K, C.DIST).reshape(-1, 2)        # new camera, normalised
        rays = np.c_[nrm, np.ones(len(nrm))] @ R                         # R^T applied: back to old camera
        src, _ = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), C.K, C.DIST)
        _TILT_MAPS[(deg, h, w)] = src.reshape(h, w, 2).astype(np.float32)
    src = _TILT_MAPS[(deg, h, w)]
    out = cv2.remap(to_s(dn).astype(np.float32), src[..., 0], src[..., 1], cv2.INTER_LANCZOS4,
                    borderMode=cv2.BORDER_REFLECT)
    tr = C.truth_px(pose).reshape(1, 1, 2)
    n = cv2.undistortPoints(tr, C.K, C.DIST).reshape(2)
    ray = R @ np.r_[n, 1.0]                                              # old -> new camera
    tnew, _ = cv2.projectPoints(ray.reshape(1, 3), np.zeros(3), np.zeros(3), C.K, C.DIST)
    return to_dn(out.astype(np.float64)), None, tnew.reshape(2)


# gap: (function, levels, the plausible range [lo, hi] in the same units, audit row, status, label)
GAPS = {
    "psf": (p_psf, [1.0, 1.5, 2.0, 3.0, 4.0, 6.0], (1.0, 2.0), "2,3", "MISSING/extrapolated",
            "blur sigma x k (NIR focus shift, PSF beyond 0.8 m); approximation: extra Gaussian on s"),
    "contrast": (p_contrast, [0.0, 0.1, 0.2, 0.4, 0.6, 0.8], (0.0, 0.2), "4,5", "APPROXIMATE",
                 "payload black raised toward white by beta (beta 0.2 ~ black 22% vs 5%); approximation"),
    "exposure": (p_exposure, [0.25, 0.5, 0.7, 1.0, 1.5, 2.0, 3.0], (0.7, 1.5), "1,9", "MISSING",
                 "linear signal x g (outdoor AE level / min exposure); approximation (clips at 243)"),
    "fullwell": (p_fullwell, [1, 2, 4, 8, 16, 32], (1, 4), "6", "PLACEHOLDER",
                 "full well / conversion gain k x smaller -> extra shot noise; approximation"),
    "vignette": (p_vignette, [0.0, 0.2, 0.4, 0.6], (0.0, 0.4), "11", "MISSING",
                 "radial falloff 1 - c r^2 (corner), AE-renormalised; approximation"),
    "mjpeg": (p_mjpeg, [None, "none", 90, 50, 30, 15], (None, 50), "-", "MEASURED",
              "MJPEG quality: measured table (None), no compression, IJG q90/50/30/15"),
    "shadow": (p_shadow, [1.0, 0.7, 0.5, 0.3], (0.5, 1.0), "7", "APPROXIMATE",
               "payload-disc signal below its median x f (darker sky fill); crude approximation"),
    "tilt": (p_tilt, [0.0, 2.0, 5.0, 10.0, 15.0], (0.0, 10.0), "8", "not modelled",
             "camera rotation deg about the image diagonal: exact homography (resampled)"),
}


def run_level(fdirs, poses, fn, level, pf_stride, k_true=7, seed=0):
    rng = np.random.default_rng(seed)
    trk = Tracker()
    errs, modes, ids, hs, ms = [], [], [], [], []
    pf_found, pf_err, pf_n = 0, [], 0
    for i, (fd, ps) in enumerate(zip(fdirs, poses)):
        dn = C.read(fd, "2_sensor_dn.png")
        d2, q, tover = fn(dn, ps, level, rng)
        img = mjpeg(d2, q)
        tr = tover if tover is not None else C.truth_px(ps)
        t0 = time.perf_counter()
        d = trk.update(img)
        ms.append((time.perf_counter() - t0) * 1e3)
        modes.append(trk.last_mode)
        hs.append(ps["height_m"])
        e = None if d is None else math.dist(d.centre, tr)
        errs.append(e)
        if d is not None and i % 5 == 0:
            r = decode_id(img, d)
            ids.append(r.k if r.accepted else 0)
        if i % pf_stride == 0:
            pf_n += 1
            dp = detect(img)
            if dp is not None and dp.confident and math.dist(dp.centre, tr) < 10:
                pf_found += 1
                pf_err.append(math.dist(dp.centre, tr))
    found = [e for e in errs if e is not None and e < 10]
    gap = max((len(s) for s in "".join("x" if (e is None or e >= 10) else "." for e in errs).split(".")), default=0)
    res = dict(level=level, frames=len(errs), found=len(found), wrong=sum(1 for e in errs if e is not None and e >= 10),
               reacquisitions=max(modes.count("full") - 1, 0), longest_gap=gap,
               id_decoded=len(ids), id_accepted=sum(1 for k in ids if k), id_wrong=sum(1 for k in ids if k and k != k_true),
               pf_frames=pf_n, pf_found=pf_found, ms_roi_med=float(np.median([m for m, md in zip(ms, modes) if md == "roi"] or [0])),
               bands={})
    for b in ("all",) + C.BANDS:
        sel = [e for e, h in zip(errs, hs) if e is not None and e < 10 and (b == "all" or C.band(h) == b)]
        nb = sum(1 for h in hs if b == "all" or C.band(h) == b)
        if nb:
            res["bands"][b] = dict(n=nb, found=len(sel), med=float(np.median(sel)) if sel else None,
                                   p95=float(np.percentile(sel, 95)) if sel else None, max=float(max(sel)) if sel else None)
    return res


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    cv2.setNumThreads(1)
    ap = argparse.ArgumentParser()
    ap.add_argument("sequence")
    ap.add_argument("--only", default=",".join(GAPS))
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--pf-stride", type=int, default=10)
    ap.add_argument("--levels", default=None, help="comma list overriding the levels (one gap only)")
    ap.add_argument("--tag", default="")
    a = ap.parse_args()
    fdirs, poses = C.load_sequence(a.sequence, a.stride)
    out = dict(sequence=a.sequence, stride=a.stride, pf_stride=a.pf_stride, gaps={})
    for g in a.only.split(","):
        fn, levels, rng_, row, status, label = GAPS[g]
        if a.levels:
            levels = [None if v == "None" else (v if v == "none" else float(v)) for v in a.levels.split(",")]
        out["gaps"][g] = dict(row=row, status=status, label=label, plausible=rng_, levels=[])
        for lv in levels:
            t0 = time.perf_counter()
            r = run_level(fdirs, poses, fn, lv, a.pf_stride)
            out["gaps"][g]["levels"].append(r)
            b = r["bands"]["all"]
            print(f"{g:9s} {str(lv):6s} found {r['found']}/{r['frames']} reacq {r['reacquisitions']} gap {r['longest_gap']} "
                  f"ID {r['id_accepted']}/{r['id_decoded']} wrong {r['id_wrong']} pf {r['pf_found']}/{r['pf_frames']} "
                  f"err med {b['med'] if b['med'] is None else round(b['med'], 3)} p95 {b['p95'] if b['p95'] is None else round(b['p95'], 3)} "
                  f"({time.perf_counter() - t0:.0f} s)", flush=True)
    name = f"perturb_{a.sequence}{'_' + a.tag if a.tag else ''}.json"
    p = (C.HERE / ".." / "data" / name).resolve()
    p.write_text(json.dumps(out, indent=1, default=str))
    print("->", p)


if __name__ == "__main__":
    main()
