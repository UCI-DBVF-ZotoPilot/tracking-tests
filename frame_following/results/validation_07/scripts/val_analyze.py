"""validation_07 Part 1: score the render sets against truth and against the 1024 spp reference.

    python val_analyze.py            -> data/part1.json + data/part1_tables.md

Sets (renders/validation_07/<set>/fNNNN): a_orig_e76f256 (original commit, nadir 0-5),
a1_origsettings_tilt (original settings on current code, tilted 6-9), b_current, c_ref1024.

Per frame and set:
- detector (payload_vision HEAD, per-frame full search, confident only): centre error vs truth.
  truth = the payload axis at ring height projected with the calibrated camera, times the render's own
  optics image scale (truth.from_pose_json; 1.002957 for the original commit's legacy poses).
  err_cam = error vs the PURE camera model (no render scale): what a real B0332 would show; it differs
  from err only for the original commit (its images carry the 0.3 % magnification).
- labelled: DetectorConfig(label_rings=True) + calibrated camera (+ gravity_cam on tilted poses).
- ID: decode_id k, margin.
Pixels (mono.mat from val_mono.m, the QE-weighted signal on the 1344x840 overscan grid), each set vs c:
- after a 0.6 px Gaussian blur (the camera's blur), relative bias and rms of (x - c) in the frame, the
  payload disc (r <= 0.148 m) and the painted band annulus (0.05-0.15 m);
- converted to DN at AE (mean frame -> 126 DN, black 22, linear): render-noise DN rms against the sensor
  noise at the same DN (shot at 10000 e- full well over 221 DN + 1.0 DN read), i.e. the noise floor.
  c's own noise is removed assuming c = 8x b's samples: var_x = var(x - c) - var(b - c) / 9.
Timing / memory: parsed from the render logs (data/logs) and the host sampler CSVs.
"""
from __future__ import annotations

import glob
import json
import math
import re
import sys
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
import scipy.io

HERE = Path(__file__).resolve().parent
V = HERE.parent                                   # results/validation_07
FF = V.parents[1]                                 # frame_following
sys.path.insert(0, str(FF / "results" / "accuracy_pass_2" / "scripts"))
import common as C  # noqa: E402
import truth  # noqa: E402
from payload_vision import DetectorConfig, decode_id, detect  # noqa: E402
from proto_parallax import CAM  # noqa: E402
from s2r.eval.field import camera_pose  # noqa: E402

R = FF / "renders" / "validation_07"
SETS = ("a_orig_e76f256", "a1_origsettings_tilt", "b_current", "c_ref1024")
F_EXR = 914.513                                   # px, mono EXR grid (s2r.reprojectMono)
BLUR = 0.6
DN_BLACK, DN_AE, DN_PER_E = 22.0, 126.0, 221.0 / 10000.0
READ_DN = 1.0


def det_frame(img, pose):
    out = {}
    d = detect(img)
    if d is None or not d.confident:
        out["found"] = False
        return out
    tr, _ = truth.from_pose_json(pose)
    tr_cam, _ = truth.from_pose_json(pose, render_scale=False)
    out.update(found=True, centre=list(d.centre), err=math.dist(d.centre, tr), err_cam=math.dist(d.centre, tr_cam),
               rings=len(d.ellipses), n_sizes=d.n_sizes)
    r = decode_id(img, d)
    out.update(id=r.k if r.accepted else None, id_margin=round(r.margin, 3))
    tilted = abs(pose.get("cam_roll_deg", 0)) + abs(pose.get("cam_pitch_deg", 0)) > 0
    g = C.cam(pose)[0] @ np.array([0.0, 0.0, -1.0]) if tilted else None
    dl = detect(img, replace(DetectorConfig(), label_rings=True), camera=CAM, gravity_cam=g)
    if dl is not None and dl.confident:
        out.update(err_lab=math.dist(dl.centre_labelled, tr), lab_method=dl.centre_labelled_method,
                   err_lab_cam=math.dist(dl.centre_labelled, tr_cam))
    return out


def exr_masks(pose, shape):
    """Payload disc and painted-band annulus on the EXR grid (pinhole, f = F_EXR about the grid centre)."""
    Rw, t = camera_pose(np.asarray(pose["camera_from_m"], float), pose["camera_to_m"], pose["camera_up"])
    px, py = pose["payload_at_m"]
    z = pose["ring_z_m"] + pose["lift_m"]
    h, w = shape
    cx, cy = (w - 1) / 2, (h - 1) / 2
    yy, xx = np.mgrid[0:h, 0:w]
    # back-project every pixel's ray onto the plane z: plan radius from the axis
    d_cam = np.stack([(xx - cx) / F_EXR, (yy - cy) / F_EXR, np.ones_like(xx, float)], -1)
    d_w = d_cam @ Rw                               # R^T d (rows)
    cam_w = -Rw.T @ t.reshape(3)
    s = (z - cam_w[2]) / d_w[..., 2]
    pw = cam_w + d_w * s[..., None]
    r = np.hypot(pw[..., 0] - px, pw[..., 1] - py)
    disc = r <= 0.148
    band = (r >= 0.05) & (r <= 0.15)
    frame = np.zeros(shape, bool)
    frame[8:-8, 8:-8] = True
    return {"frame": frame, "payload": disc, "bands": band}


def load_mono(fdir):
    f = fdir / "mono.mat"
    return scipy.io.loadmat(f)["S"].astype(np.float64) if f.exists() else None


def pixel_stats(x, c, b, masks):
    bl = lambda im: cv2.GaussianBlur(im, (0, 0), BLUR)  # noqa: E731
    xb, cb = bl(x), bl(c)
    bb = bl(b) if b is not None else None
    m_frame = cb[masks["frame"]].mean()
    out = {}
    for k, m in masks.items():
        if m.sum() < 50:
            continue
        dx = (xb - cb)[m]
        var_c = ((bb - cb)[m].var() / 9.0) if bb is not None else 0.0
        var_x = max(dx.var() - var_c, 0.0)
        dn = DN_BLACK + (DN_AE - DN_BLACK) * cb[m] / m_frame
        sens = np.sqrt(READ_DN ** 2 + np.clip(dn - DN_BLACK, 0, None) * DN_PER_E)
        rn_dn = math.sqrt(var_x) * (DN_AE - DN_BLACK) / m_frame
        out[k] = {"n": int(m.sum()), "bias": float(xb[m].mean() / cb[m].mean() - 1),
                  "rel_rms": float(math.sqrt(var_x) / cb[m].mean()),
                  "render_noise_dn": rn_dn, "sensor_noise_dn": float(np.sqrt((sens ** 2).mean())),
                  "ratio_to_sensor": rn_dn / float(np.sqrt((sens ** 2).mean()))}
    return out


def parse_log(path):
    txt = Path(path).read_text(encoding="utf-8-sig", errors="replace")
    frames = []
    for blk in re.split(r"\n\[sequence\] \d+/\d+ ", txt)[1:]:
        name = blk.split(":")[0].split()[0]
        f = {"frame": name}
        m = re.search(r"\[timing\] (.*)", blk)
        if m:
            for k, v in re.findall(r"(\w+) ([\d.]+) s", m.group(1)):
                f[k] = float(v)
        m = re.search(r"peak (\d+) MiB", blk)
        f["vram_peak_mib"] = int(m.group(1)) if m else None
        m = re.search(r"wavefront: (\d+) passes x (\d+) scanlines, (\d+) queue slots, (\d+) spectral", blk)
        if m:
            f.update(passes=int(m.group(1)), slots=int(m.group(3)), lambda_per_ray=int(m.group(4)))
        m = re.search(r"est\. GPU memory ([\d.]+) GiB", blk)
        f["lint_est_gib"] = float(m.group(1)) if m else None
        f["gpu_flag"] = "--gpu" in (re.search(r"\[render\] cd /d[^\n]*", blk) or [""])[0]
        m = re.search(r"\[host\] OK ([\d.]+) ([\d.]+)", blk)
        if m:
            f["host_avail_gib"], f["host_commit_free_gib"] = float(m.group(1)), float(m.group(2))
        frames.append(f)
    return frames


def wall_times(setdir):
    """Per-frame wall time from 3_mjpeg.png mtimes (first frame: includes MATLAB start + scene write)."""
    fs = sorted((p.stat().st_mtime, p.parent.name) for p in setdir.glob("f*/3_mjpeg.png"))
    return {n: round(t1 - t0, 2) for (t0, _), (t1, n) in zip(fs, fs[1:])}


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    res = {"frames": {}, "logs": {}, "wall": {}}
    cref = {}
    for s in SETS:
        sd = R / s
        if not sd.exists():
            continue
        res["wall"][s] = wall_times(sd)
        for fd in sorted(p for p in sd.glob("f*") if (p / "3_mjpeg.png").exists()):
            pose = json.loads((fd / "pose.json").read_text())
            rec = {"height_m": pose["height_m"], "roll": pose.get("cam_roll_deg", 0), "pitch": pose.get("cam_pitch_deg", 0),
                   "exposure_ms": pose["exposure_s"] * 1e3 if pose.get("exposure_s") else None,
                   "optics_image_scale": truth.render_image_scale(pose)}
            rec.update(det_frame(C.read(fd), pose))
            res["frames"].setdefault(fd.name, {})[s] = rec
    # pixels vs c
    for fname, per in res["frames"].items():
        c = load_mono(R / "c_ref1024" / fname)
        if c is None:
            continue
        b = load_mono(R / "b_current" / fname)
        pose = json.loads((R / "c_ref1024" / fname / "pose.json").read_text())
        masks = exr_masks(pose, c.shape)
        for s in ("a_orig_e76f256", "a1_origsettings_tilt", "b_current"):
            x = load_mono(R / s / fname)
            if x is not None and s in per:
                per[s]["pixels_vs_c"] = pixel_stats(x, c, b if s != "b_current" else b, masks)
    for lg in sorted(glob.glob(str(V / "data" / "logs" / "render_*.log"))):
        res["logs"][Path(lg).name] = parse_log(lg)
    (V / "data" / "part1.json").write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps({k: {s: {kk: v.get(kk) for kk in ("err", "err_cam", "err_lab", "id", "rings")} for s, v in per.items()}
                      for k, per in res["frames"].items()}, indent=0, default=str)[:6000])


def noise_main():
    """Score the val_noise.m draws: every set's EXR through the current camera stage, same exposure, seeds 1..N.
    Truth from the c reference's pose (current optics). Writes data/noise_scores.json and data/render_noise.json."""
    sys.stdout.reconfigure(encoding="utf-8")
    N = R / "noise"
    res = {}
    for sd in sorted(p for p in N.glob("*") if p.is_dir()):
        for fd in sorted(sd.glob("f*")):
            cpose = json.loads((R / "c_ref1024" / fd.name / "pose.json").read_text())
            for dd in sorted(fd.glob("s*")):
                if not (dd / "3_mjpeg.png").exists():
                    continue
                r = det_frame(C.read(dd), cpose)
                r.pop("err_cam", None)
                res.setdefault(sd.name, {}).setdefault(fd.name, []).append(
                    {k: r.get(k) for k in ("found", "err", "err_lab", "lab_method", "id", "id_margin", "rings")})
    summ = {}
    for s, fr in res.items():
        for f, draws in fr.items():
            e = [d["err"] for d in draws if d.get("found")]
            el = [d["err_lab"] for d in draws if d.get("err_lab") is not None]
            summ.setdefault(s, {})[f] = dict(n=len(draws), found=len(e), err_mean=float(np.mean(e)) if e else None,
                                            err_sd=float(np.std(e)) if e else None,
                                            lab_mean=float(np.mean(el)) if el else None,
                                            ids=sorted({d["id"] for d in draws}, key=str))
    # paired difference vs c per frame (same seeds, same exposure): render-only effect on the centre error
    diff = {}
    for s in summ:
        if s == "c_ref1024":
            continue
        dd = {}
        for f, v in summ[s].items():
            c = summ.get("c_ref1024", {}).get(f)
            if c and v["err_mean"] is not None and c["err_mean"] is not None:
                dd[f] = dict(d_err=v["err_mean"] - c["err_mean"],
                             d_lab=(v["lab_mean"] - c["lab_mean"]) if v["lab_mean"] is not None and c["lab_mean"] is not None else None)
        if dd:
            de = [x["d_err"] for x in dd.values()]
            dl = [x["d_lab"] for x in dd.values() if x["d_lab"] is not None]
            diff[s] = dict(frames=dd, d_err_mean=float(np.mean(de)), d_err_max=float(np.max(de)),
                           d_abs_mean=float(np.mean(np.abs(de))),
                           d_lab_mean=float(np.mean(dl)) if dl else None, d_lab_max=float(np.max(dl)) if dl else None)
    out = {"draws": res, "summary": summ, "vs_c": diff}
    (V / "data" / "noise_scores.json").write_text(json.dumps(out, indent=1, default=float))
    if "b_current" in diff:
        b = diff["b_current"]
        dplus = max(0.0, b["d_err_max"], b["d_lab_max"] or 0.0)
        (V / "data" / "render_noise.json").write_text(json.dumps(dict(
            dplus_px=round(dplus, 3), label="Monte Carlo noise at 128 spp: largest per-frame increase of the mean "
            "centre error (labelling off or on) vs 1024 spp, same exposure and sensor-noise seeds",
            frames=len(b["frames"]), source="data/noise_scores.json"), indent=1))
    print(json.dumps({s: {k: v for k, v in d.items() if k != "frames"} for s, d in diff.items()}, indent=1))
    for s, fr in summ.items():
        print(s, {f: (round(v["err_mean"], 3) if v["err_mean"] is not None else None,
                      round(v["err_sd"], 3) if v["err_sd"] is not None else None, v["ids"]) for f, v in fr.items()})


if __name__ == "__main__":
    noise_main() if sys.argv[1:] == ["noise"] else main()
