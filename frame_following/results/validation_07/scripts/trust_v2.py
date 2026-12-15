"""trust_v2 (validation_07): accuracy_pass_2/scripts/trust.py with the inputs refreshed for the
post-magnification-fix baseline (truth applies optics_image_scale) and the tilted-pose renders:
  * perturbation sweep re-run on the corrected truth (data/perturb_descent100_full_postfix_20261215.json),
  * sim p95 per height band from the current detector defaults (data/eval_off_default.json),
  * render_noise MEASURED from Part 1 (current 128 spp vs the 1024 spp reference, data/render_noise.json),
  * tilt status 'not modelled' -> 'APPROXIMATE': tilted poses are now rendered (descent_noisy_moderate_s1)
    and the detector takes gravity; the attitude distribution itself is still a model, not flight data.
Formula and constants are unchanged, so T is comparable with the previous 0.655.

    python trust_v2.py   -> ../trust_v2.json

Original docstring follows.
Trust metric for a rendered sequence (part 3): combine the perturbation sweep (perturb.py), the
physically correct camera-stage extremes (detector_eval on payload_idx_extremes) and the fidelity status
of each pipeline input (sim2real docs/sensor/PIPELINE_AUDIT.md) into
  * a per-height sim-to-real uncertainty bound on the centre error (px and mm),
  * a reliability margin per gap (how far it can move before detection / ID / continuity fails),
  * one trust score with an explicit formula.

    python trust.py descent100_full      -> ../trust.json (+ printed tables for report.md)

Definitions (also in report.md):
  failure at a level  = tracker loses a frame, per-frame detection misses, any wrong ID, accepted IDs
                        < 90 % of decoded frames, or the centre-error p95 over the sequence > E_FAIL px.
  d+_g(b), d-_g(b)    = largest increase / decrease of the tracker's centre-error p95 in height band b
                        over the levels inside gap g's plausible range, vs g's own identity level.
  bound(b)            = [p95_sim(b) - RSS_g d-_g(b),  p95_sim(b) + sqrt(sum_g d+_g(b)^2 + CAL^2)]
                        (RSS: the gaps are treated as independent; the linear sum is reported too)
  margin_g            = severity(first failing level) / severity(plausible extreme); > 1 is safe.
                        severity: |log level| for multiplicative gaps, |level - nominal| otherwise.
  u_g                 = c_g * s_g,  c_g = how unverified the input is (status weight),
                        s_g = min(1, max_b d+_g(b) / E_TOL + 1[failure inside the plausible range]
                              + 0.5 * 1[a failure was seen at margin_g < 2]).  Untestable gaps get
                              s_g = 0.5 (unknown). margin "at least x" = no failure up to the largest
                              level tested.
  T                   = 1 - mean_g u_g   (1: every input measured and the detector insensitive to it;
                        0: every input unverified and each one could break the result).
"""
from __future__ import annotations

import json
import math
import sys

import numpy as np

from pathlib import Path
V07 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(V07.parent / "accuracy_pass_2" / "scripts"))
import common as C  # noqa: E402

E_TOL = 0.5          # px: a p95 shift this large counts as fully sensitive (2x today's p95 of 0.25 px)
E_FAIL = 1.0         # px: centre-error p95 above this counts as a failure (~1 cm at 10 m)
CAL_RMS = 0.086      # px: calibration reprojection RMS (MEASURED): K/distortion error on the real camera
STATUS_W = {"MEASURED": 0.1, "CITED": 0.3, "APPROXIMATE": 0.6, "MISSING/extrapolated": 1.0,
            "MISSING": 1.0, "PLACEHOLDER": 1.0, "not modelled": 1.0}
NOMINAL = {"psf": 1.0, "contrast": 0.0, "exposure": 1.0, "fullwell": 1.0, "vignette": 0.0, "mjpeg": None,
           "shadow": 1.0, "tilt": 0.0}
MULT = {"psf", "exposure", "fullwell", "shadow"}
# gaps the image-space harness cannot reach (left to renders or captures): audit row, status, why
STATUS_OVERRIDE = {"tilt": "APPROXIMATE"}
UNTESTED = {
    "sky_distribution": ("7", "APPROXIMATE", "shadow darkness approximated only crudely in image space"),
    "drone_shadow": ("13", "PLACEHOLDER", "known misses at 7-10 m with the shadow on the payload; not in this sequence"),
    "qe_spectrum": ("-", "APPROXIMATE", "QE shape sets the NIR/visible mix -> contrast; partly covered by `contrast`"),
}


def severity(g, level):
    if g == "mjpeg":
        order = [None, "none", 90, 50, 30, 15]
        return abs(order.index(level) - order.index(None)) if level in order else 0
    if g in MULT:
        return abs(math.log(level / NOMINAL[g])) if level else 0.0
    return abs(level - NOMINAL[g])


def in_plausible(g, level, rng):
    lo, hi = rng
    if g == "mjpeg":
        return level in (None, "none", 90, 50)
    return min(lo, hi) - 1e-9 <= level <= max(lo, hi) + 1e-9


def failed(r):
    b = r["bands"]["all"]
    return (r["found"] < r["frames"] or r["pf_found"] < r["pf_frames"] or r["id_wrong"] > 0
            or (r["id_decoded"] and r["id_accepted"] < 0.9 * r["id_decoded"]) or (b["p95"] or 99) > E_FAIL)


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    seq = sys.argv[1] if len(sys.argv) > 1 else "descent100_full"
    data = C.HERE.parent / "data"
    vdata = V07 / "data"
    P = json.loads((vdata / (sys.argv[2] if len(sys.argv) > 2 else f"perturb_{seq}_postfix_20261215.json")).read_text())
    ev = json.loads((vdata / "eval_off_default.json").read_text())["sequences"][seq]
    sim = {b: ev[b]["p95"] for b in C.BANDS if b in ev}
    sim_med = {b: ev[b]["med"] for b in C.BANDS if b in ev}

    gaps = {}
    for g, G in P["gaps"].items():
        levels = G["levels"]
        ident = next(r for r in levels if r["level"] == NOMINAL[g] or (g == "mjpeg" and r["level"] is None))
        rng = G["plausible"]
        dplus, dminus = {}, {}
        for b in C.BANDS:
            if b not in ident["bands"] or ident["bands"][b]["p95"] is None:
                continue
            ds = [r["bands"][b]["p95"] - ident["bands"][b]["p95"] for r in levels
                  if in_plausible(g, r["level"], rng) and r["bands"].get(b, {}).get("p95") is not None]
            dplus[b] = max([0.0] + ds)
            dminus[b] = max([0.0] + [-d for d in ds])
        fail_in = [r["level"] for r in levels if in_plausible(g, r["level"], rng) and failed(r)]
        # margin per side (exposure has two sides)
        def side(lv):
            if g == "mjpeg" or lv is None or lv == NOMINAL[g]:
                return "+"
            return "-" if lv < NOMINAL[g] else "+"
        margins = {}
        for sd in ("+", "-"):
            rs = [r for r in levels if side(r["level"]) == sd and r["level"] != NOMINAL[g]]
            ext = [lv for lv in (rng if g != "mjpeg" else [50]) if lv is not None and side(lv) == sd and lv != NOMINAL[g]]
            if not rs or not ext:
                continue
            sev_ext = max(severity(g, lv) for lv in ext)
            fails = sorted(severity(g, r["level"]) for r in rs if failed(r))
            tested = max(severity(g, r["level"]) for r in rs)
            margins[sd] = dict(first_fail=round(fails[0] / sev_ext, 2) if fails else None,
                               at_least=None if fails else round(tested / sev_ext, 2))
        mvals = [m["first_fail"] if m["first_fail"] is not None else m["at_least"] for m in margins.values()]
        margin = min(mvals) if mvals else None
        fail_margin = min([m["first_fail"] for m in margins.values() if m["first_fail"] is not None] or [None]) \
            if any(m["first_fail"] is not None for m in margins.values()) else None
        G["status"] = STATUS_OVERRIDE.get(g, G["status"])
        c = STATUS_W.get(G["status"], 1.0)
        s = min(1.0, max(dplus.values() or [0]) / E_TOL + (1.0 if fail_in else 0.0)
                + (0.5 if (fail_margin is not None and fail_margin < 2) else 0.0))
        gaps[g] = dict(audit_row=G["row"], status=G["status"], status_weight=c, label=G["label"], plausible=rng,
                       p95_increase_px=dplus, p95_decrease_px=dminus, failure_inside_plausible=fail_in,
                       margin=margins, margin_min=margin, sensitivity=round(s, 3), u=round(c * s, 3),
                       method="exact homography" if g == "tilt" else "image-space approximation")

    # physically correct camera-stage extremes (exposure target, analog gain): detector_eval rows
    phys = {}
    try:
        rows = [r for r in json.loads((data / "deteval_after_fix1.json").read_text())["rows"]
                if r["set"] == "payload_idx_extremes"]
        for r in rows:
            var = r["pose"].split("_v+0_")[1]
            p = phys.setdefault(var, dict(n=0, found=0, id_ok=0, err=[]))
            p["n"] += 1
            if r.get("found") and r.get("err_px") is not None and r["err_px"] < 10:
                p["found"] += 1
                p["err"].append(r["err_px"])
            p["id_ok"] += int(r.get("id_k") == r.get("truth_k"))
        for p in phys.values():
            p["err_max"] = round(max(p["err"]), 3) if p["err"] else None
            p["err_med"] = round(float(np.median(p["err"])), 3) if p["err"] else None
            del p["err"]
    except FileNotFoundError:
        pass
    # exposure: the physical renders fail at AE 220-240 while the image-space approximation does not
    # (it cannot re-clip what the render already clipped). Use the physical margin: first ID loss at AE 220
    # = 1.75x the nominal 126 DN; plausible outdoor AE 0.7-1.5x -> margin log(1.75)/log(1.5).
    if "exposure" in gaps and phys:
        ok = [v for v in ("ae_050", "ae_080", "base", "ae_180", "ae_220", "ae_240") if v in phys]
        first_fail = next((v for v in ok if phys[v]["id_ok"] < phys[v]["n"] or phys[v]["found"] < phys[v]["n"]), None)
        if first_fail:
            dn = {"ae_050": 50, "ae_080": 80, "ae_180": 180, "ae_220": 220, "ae_240": 240}[first_fail]
            m = math.log(dn / 126) / math.log(1.5)
            gaps["exposure"]["margin_physical"] = dict(first_fail=first_fail, ratio=round(m, 2))
            gaps["exposure"]["margin_min"] = min(gaps["exposure"]["margin_min"] or m, m)
            s = min(1.0, gaps["exposure"]["sensitivity"] + (0.5 if m < 2 else 0))
            gaps["exposure"]["sensitivity"] = round(s, 3)
            gaps["exposure"]["u"] = round(gaps["exposure"]["status_weight"] * s, 3)

    rn = json.loads((vdata / "render_noise.json").read_text())
    s_rn = round(min(1.0, rn["dplus_px"] / E_TOL), 3)
    gaps["render_noise"] = dict(audit_row="10", status="MEASURED", status_weight=STATUS_W["MEASURED"],
                                label=rn["label"], p95_increase_px={b: rn["dplus_px"] for b in C.BANDS}, p95_decrease_px={},
                                sensitivity=s_rn, u=round(STATUS_W["MEASURED"] * s_rn, 3),
                                method="Part 1 renders: 128 spp vs 1024 spp, sensor noise separated")
    for g, (row, status, why) in UNTESTED.items():
        c = STATUS_W.get(status, 1.0)
        gaps[g] = dict(audit_row=row, status=status, status_weight=c, label=why, sensitivity=0.5, u=round(0.5 * c, 3),
                       method="not testable without a render or capture")

    bounds = {}
    for b in C.BANDS:
        if b not in sim:
            continue
        dp = [gg["p95_increase_px"].get(b, 0) for gg in gaps.values() if "p95_increase_px" in gg]
        dm = [gg["p95_decrease_px"].get(b, 0) for gg in gaps.values() if "p95_decrease_px" in gg]
        up = math.sqrt(sum(d * d for d in dp) + CAL_RMS ** 2)
        lo = math.sqrt(sum(d * d for d in dm))
        lo_h, hi_h = (float(x) for x in b.split("-"))
        hmid = (lo_h + hi_h) / 2
        mm_per_px = (hmid - 0.435) / float(C.K[0, 0]) * 1000
        bounds[b] = dict(sim_p95_px=sim[b], sim_median_px=sim_med[b],
                         real_p95_px=[round(max(0.0, sim[b] - lo), 3), round(sim[b] + up, 3)],
                         real_p95_px_linear_sum=round(sim[b] + sum(dp) + CAL_RMS, 3),
                         mm_per_px_at_band_mid=round(mm_per_px, 2),
                         real_p95_mm=[round(max(0.0, sim[b] - lo) * mm_per_px, 2), round((sim[b] + up) * mm_per_px, 2)])
    T = 1 - float(np.mean([gg["u"] for gg in gaps.values()]))
    out = dict(sequence=seq, definition=__doc__.split("Definitions (also in report.md):")[1].strip(),
               constants=dict(E_TOL_px=E_TOL, E_FAIL_px=E_FAIL, CAL_RMS_px=CAL_RMS, status_weights=STATUS_W),
               trust_score=round(T, 3), bounds_by_height_m=bounds, gaps=gaps, physical_camera_extremes=phys,
               scope="robustness and internal consistency of the twin; NOT validated against real footage")
    p = (V07 / "trust_v2.json").resolve()
    p.write_text(json.dumps(out, indent=1, default=str))
    print(f"trust score T = {T:.3f}")
    print("| height m | sim p95 px | real p95 bound px (RSS) | linear sum px | bound mm |")
    for b, v in bounds.items():
        print(f"| {b} | {v['sim_p95_px']:.3f} | {v['real_p95_px'][0]:.2f} - {v['real_p95_px'][1]:.2f} | "
              f"{v['real_p95_px_linear_sum']:.2f} | {v['real_p95_mm'][0]:.1f} - {v['real_p95_mm'][1]:.1f} |")
    print("| gap | audit row | status (c) | method | max p95 increase px (band) | failure in range | margin | s | u |")
    for g, v in gaps.items():
        dp = v.get("p95_increase_px", {})
        mx = max(dp.items(), key=lambda kv: kv[1]) if dp else None
        print(f"| {g} | {v['audit_row']} | {v['status']} ({v['status_weight']}) | {v['method']} | "
              f"{'-' if mx is None else f'{mx[1]:.2f} ({mx[0]})'} | {v.get('failure_inside_plausible', '-')} | "
              f"{'-' if v.get('margin_min') is None else round(v['margin_min'], 2)} | {v['sensitivity']} | {v['u']} |")
    print("->", p)


if __name__ == "__main__":
    main()
