"""validation_07: tables for report.md from data/part1.json, the render logs and the host-memory samplers.

    python val_tables.py   -> data/part1_tables.md, data/timing.json

Timing per set: pbrt seconds and gate seconds from each frame's [timing] line, measured VRAM peak from its
[render] GPU memory line, wall seconds per frame from consecutive 3_mjpeg.png mtimes within one run (first
frame of a run excluded: it carries MATLAB start-up, ISET init and the scene write). Host: each pbrt run's
peak private bytes (= its commit charge) from the 1 s sampler, matched in order to the [render] lines.
"""
from __future__ import annotations

import csv
import json
import re
import statistics as st
from pathlib import Path

HERE = Path(__file__).resolve().parent
V = HERE.parent
FF = V.parents[1]
R = FF / "renders" / "validation_07"
LOGS = V / "data" / "logs"
SETS = {"a_orig_e76f256": "a original (5f185b2)", "a1_origsettings_tilt": "a' original settings, tilted",
        "b_current": "b current", "c_ref1024": "c reference 1024 spp", "b_spp64": "b at 64 spp",
        "cap327680": "cap 327680", "cap524288": "cap 524288", "cap1048576": "cap 1048576", "cap1179648": "cap 1179648"}


def log_frames():
    """[(log, set, frame, dict)] in log order; set from the [sequence] wrote line or the output folder."""
    out = []
    for lg in sorted(LOGS.glob("render_*.log"), key=lambda p: p.stat().st_mtime):
        txt = lg.read_text(encoding="utf-8-sig", errors="replace")
        # split at every pbrt launch; remember the latest [sequence] frame and the folder written at the end
        cur_frame, pending = None, []
        for line in txt.splitlines():
            m = re.match(r"\[sequence\] \d+/\d+ (f\d{4})", line)
            if m:
                cur_frame = m.group(1)
            m = re.match(r"\[render\] pbrt finished in ([\d.]+) s", line)
            if m:
                pending.append({"frame": cur_frame, "pbrt_s": float(m.group(1)), "log": lg.name})
            m = re.search(r"wavefront: (\d+) passes x (\d+) scanlines, (\d+) queue slots(?:, (\d+) spectral)?", line)
            if m and pending:
                pending[-1].update(passes=int(m.group(1)), slots=int(m.group(3)), lambda_per_ray=int(m.group(4) or 61))
            m = re.search(r"peak (\d+) MiB in use \(lint estimate ([\d.]+)", line)
            if m and pending:
                pending[-1].update(vram_mib=int(m.group(1)), lint_gib=float(m.group(2)))
            m = re.match(r"\[timing\] (.*)", line)
            if m and pending:
                pending[-1]["timing"] = {k: float(v) for k, v in re.findall(r"(\w+) ([\d.]+) s", m.group(1))}
            m = re.match(r"\[render\] cd /d .*?(--gpu)?", line)
            if line.startswith("[render] cd /d"):
                pending.append({"cmd": line})
            m = re.match(r"\[sequence\] wrote (.*)", line)
            if m:
                setname = Path(m.group(1).strip()).name
                for p in pending:
                    if "pbrt_s" in p:
                        p["set"] = setname
                        out.append(p)
                    elif "cmd" in p and out:
                        pass
                pending = []
        # unwritten (failed) runs are dropped
    return out


def gpu_flags():
    n_gpu = n_all = 0
    for lg in LOGS.glob("render_*.log"):
        for line in lg.read_text(encoding="utf-8-sig", errors="replace").splitlines():
            if line.startswith("[render] cd /d") and "payload_grass.pbrt" in line:
                n_all += 1
                n_gpu += "--gpu" in line
    return n_gpu, n_all


def host_segments():
    """Per sampler CSV: list of (start, seconds, peak pbrt private GiB, min commit free GiB) per pbrt run."""
    segs = []
    for f in sorted(LOGS.glob("hostmem_*.csv"), key=lambda p: p.stat().st_mtime):
        rows = list(csv.DictReader(f.open(encoding="utf-8-sig")))
        cur = None

        def secs(t):
            h, m, s = (int(x) for x in t.split(":"))
            return h * 3600 + m * 60 + s
        for r in rows:
            pp = float(r["pbrt_private_gib"])
            if pp > 0:
                if cur is None:
                    cur = {"csv": f.name, "start": r["time"], "n": 0, "peak": 0.0, "min_free": 99.0}
                cur["n"] = secs(r["time"]) - secs(cur["start"]) + 1      # duration, s (sampler period >= 1 s)
                cur["peak"] = max(cur["peak"], pp)
                cur["min_free"] = min(cur["min_free"], float(r["commit_free_gib"]))
            elif cur is not None:
                segs.append(cur)
                cur = None
        if cur:
            segs.append(cur)
    return segs


def host_by_time():
    """{set: [(pbrt host commit peak GiB, min commit free GiB)]}: each frame's pbrt run located by time. The
    frame's 3_mjpeg.png mtime follows its pbrt finish (vram_log row: end time, seconds) by < 20 s; the 1 s
    samplers' rows inside [end - seconds, end] give that run's peak private bytes and the lowest commit free."""
    import datetime as dt
    vl = []
    for f in ("vram_log_main_20261215.csv", "vram_log_orig_20261215.csv"):
        for r in csv.DictReader((V / "data" / f).open(encoding="utf-8")):
            if r["scene"] == "payload_grass":
                end = dt.datetime.strptime(r["time"], "%Y-%m-%d %H:%M:%S")
                vl.append((end, float(r["seconds"])))
    hm = []
    for f in LOGS.glob("hostmem_*.csv"):
        for r in csv.DictReader(f.open(encoding="utf-8-sig")):
            t = dt.datetime.strptime("2026-12-15 " + r["time"], "%Y-%m-%d %H:%M:%S")
            hm.append((t, float(r["pbrt_private_gib"]), float(r["commit_free_gib"])))
    out = {}
    for s in SETS:
        for png in sorted((R / s).glob("f*/3_mjpeg.png")):
            mt = dt.datetime.fromtimestamp(png.stat().st_mtime)
            cand = [v for v in vl if dt.timedelta(0) <= mt - v[0] <= dt.timedelta(seconds=20)]
            if not cand:
                continue
            end, sec = max(cand)
            rows = [h for h in hm if end - dt.timedelta(seconds=sec) <= h[0] <= end and h[1] > 0]
            if rows:
                out.setdefault(s, []).append((max(h[1] for h in rows), min(h[2] for h in rows)))
    return out


def wall_per_frame(setdir):
    ts = sorted(p.stat().st_mtime for p in setdir.glob("f*/3_mjpeg.png"))
    d = [b - a for a, b in zip(ts, ts[1:])]
    return [x for x in d if x < 300]          # a gap > 5 min = a new run: its first frame is excluded


SPEED_WINDOWS = [  # (label, start, end) on 2026-12-15, from data/logs/run_val_20261215_040252.txt; the batch's
    # render log was overwritten by each job (one log name per batch), so pbrt s and VRAM come from
    # sim2real's per-launch vram_log (data/vram_log_main_20261215.csv) and host from hostmem_speed_*.csv
    ("cap 327680 (4 passes)", "04:02:52", "04:04:25", 327680),
    ("cap 524288 (3 passes)", "04:04:25", "04:05:25", 524288),
    ("cap 1048576 (2 passes)", "04:05:25", "04:06:23", 1048576),
    ("64 spp, cap 327680 (10 poses)", "04:06:23", "04:09:20", 327680),
    ("cap 1179648 (1 pass)", "04:09:20", "04:10:40", 1179648),
]


def speed_table():
    vl = [r for r in csv.DictReader((V / "data" / "vram_log_main_20261215.csv").open(encoding="utf-8"))
          if r["scene"] == "payload_grass"]
    hm = list(csv.DictReader(next(LOGS.glob("hostmem_speed_*.csv")).open(encoding="utf-8-sig")))
    L = ["", "Speed pass (K16 build, S2R_LINT_LAMBDA_PER_RAY=16; frames 0, 3, 5 = 10, 4, 2 m unless noted):", "",
         "| setting | runs | pbrt s (mean, min-max) | VRAM peak MiB | lint est GiB | pbrt host commit peak GiB | min commit free GiB |",
         "|---|---|---|---|---|---|---|"]
    out = []
    for lab, t0, t1, cap in SPEED_WINDOWS:
        rs = [r for r in vl if t0 <= r["time"][11:] < t1 and int(r["max_samples"]) == cap]
        hs = [r for r in hm if t0 <= r["time"] < t1]
        s = [float(r["seconds"]) for r in rs]
        pk = max(float(r["pbrt_private_gib"]) for r in hs)
        mf = min(float(r["commit_free_gib"]) for r in hs)
        out.append(dict(setting=lab, runs=len(rs), pbrt_s_mean=st.mean(s), pbrt_s_min=min(s), pbrt_s_max=max(s),
                        vram_peak_mib=max(int(r["peak_mib"]) for r in rs), lint_est_gib=float(rs[0]["est_gib"]),
                        host_pbrt_peak_gib=pk, min_commit_free_gib=mf))
        o = out[-1]
        L.append(f"| {lab} | {o['runs']} | {o['pbrt_s_mean']:.1f} ({o['pbrt_s_min']:.1f}-{o['pbrt_s_max']:.1f}) | "
                 f"{o['vram_peak_mib']} | {o['lint_est_gib']:.2f} | {pk:.2f} | {mf:.2f} |")
    (V / "data" / "speed.json").write_text(json.dumps(out, indent=1))
    return L


def fmt(x, n=3):
    return "-" if x is None else f"{x:.{n}f}"


def main():
    import sys
    sys.stdout.reconfigure(encoding="utf-8")
    P = json.loads((V / "data" / "part1.json").read_text())
    frames = log_frames()
    host = host_by_time()
    timing = {}
    for s in SETS:
        fs = [f for f in frames if f.get("set") == s and f["pbrt_s"] >= 5]
        if not fs:
            continue
        gates = [sum(v for k, v in f["timing"].items() if k != "pbrt") for f in fs if "timing" in f]
        wall = wall_per_frame(R / s) if (R / s).exists() else []
        timing[s] = dict(n=len(fs), pbrt_s_mean=st.mean(f["pbrt_s"] for f in fs), pbrt_s_max=max(f["pbrt_s"] for f in fs),
                         gates_s_mean=st.mean(gates) if gates else None,
                         wall_s_median=st.median(wall) if wall else None, wall_n=len(wall),
                         vram_peak_mib=max(f.get("vram_mib", 0) for f in fs),
                         lint_est_gib=fs[0].get("lint_gib"), passes=fs[0].get("passes"), slots=fs[0].get("slots"),
                         lambda_per_ray=fs[0].get("lambda_per_ray"),
                         host_pbrt_peak_gib=max((h[0] for h in host.get(s, [])), default=None),
                         host_commit_min_free_gib=min((h[1] for h in host.get(s, [])), default=None),
                         host_matched=len(host.get(s, [])))
    (V / "data" / "timing.json").write_text(json.dumps(timing, indent=1))
    L = []
    n_gpu, n_all = gpu_flags()
    L.append(f"payload_grass renders with `--gpu` on the [render] line: {n_gpu}/{n_all}\n")
    L.append("| set | frames timed | λ/ray | passes x slots | pbrt s/frame (mean, max) | gates s | wall s/frame (median, n) | VRAM peak MiB (lint est GiB) | pbrt host commit peak GiB | min commit free GiB |")
    L.append("|---|---|---|---|---|---|---|---|---|---|")
    for s, t in timing.items():
        L.append(f"| {SETS[s]} | {t['n']} | {t['lambda_per_ray']} | {t['passes']} x {t['slots']} | {t['pbrt_s_mean']:.1f}, {t['pbrt_s_max']:.1f} | "
                 f"{fmt(t['gates_s_mean'], 1)} | {fmt(t['wall_s_median'], 1)} ({t['wall_n']}) | {t['vram_peak_mib']} ({fmt(t['lint_est_gib'], 2)}) | "
                 f"{fmt(t['host_pbrt_peak_gib'], 2)} ({t['host_matched']}) | {fmt(t['host_commit_min_free_gib'], 2)} |")
    L.append("")
    L.append("Detector (payload_vision HEAD, per frame, full search): centre error vs truth, px. `lab` = label_rings "
             "(+ gravity on tilted poses). a: `cam` = vs the pure camera model (no 0.3 % render magnification).")
    L.append("")
    sets = [s for s in ("a_orig_e76f256", "a1_origsettings_tilt", "b_current", "b_spp64", "c_ref1024")
            if any(s in v for v in P["frames"].values())]
    L.append("| pose | h m | roll/pitch | " + " | ".join(f"{SETS[s]}: err / lab / ID" for s in sets) + " |")
    L.append("|---|---|---|" + "---|" * len(sets))
    for fn, per in sorted(P["frames"].items()):
        any_rec = next(iter(per.values()))
        cells = []
        for s in sets:
            r = per.get(s)
            if not r or not r.get("found"):
                cells.append("-" if not r else "not found")
                continue
            cam = f" (cam {r['err_cam']:.3f})" if abs(r["err_cam"] - r["err"]) > 1e-4 else ""
            cells.append(f"{r['err']:.3f}{cam} / {fmt(r.get('err_lab'))} / {r['id']}")
        L.append(f"| {fn} | {any_rec['height_m']:.2f} | {any_rec['roll']:.1f}/{any_rec['pitch']:.1f} | " + " | ".join(cells) + " |")
    L.append("")
    # differences to the reference
    L.append("| set | poses | mean abs(err - err_c) px | max | mean abs(lab - lab_c) px | max | ID 7 accepted |")
    L.append("|---|---|---|---|---|---|---|")
    for s in sets:
        if s == "c_ref1024":
            continue
        d, dl, ids, n = [], [], 0, 0
        for per in P["frames"].values():
            r, c = per.get(s), per.get("c_ref1024")
            if not r or not c or not r.get("found") or not c.get("found"):
                continue
            n += 1
            d.append(abs(r["err"] - c["err"]))
            if r.get("err_lab") is not None and c.get("err_lab") is not None:
                dl.append(abs(r["err_lab"] - c["err_lab"]))
            ids += r.get("id") == 7
        if n:
            L.append(f"| {SETS[s]} | {n} | {st.mean(d):.3f} | {max(d):.3f} | {fmt(st.mean(dl) if dl else None)} | "
                     f"{fmt(max(dl) if dl else None)} | {ids}/{n} |")
    L.append("")
    # pixels
    L.append("Pixels vs c (QE-weighted signal, 0.6 px blur): bias %, render-noise DN rms (c's own noise removed) "
             "/ sensor noise DN rms at the same DN = ratio.")
    L.append("")
    L.append("| pose | set | frame: bias %, noise DN, ratio | payload disc | painted bands |")
    L.append("|---|---|---|---|---|")
    for fn, per in sorted(P["frames"].items()):
        for s in sets:
            px = (per.get(s) or {}).get("pixels_vs_c")
            if not px:
                continue
            cells = []
            for k in ("frame", "payload", "bands"):
                v = px.get(k)
                cells.append("-" if not v else f"{100 * v['bias']:+.2f}, {v['render_noise_dn']:.2f}, {v['ratio_to_sensor']:.2f}")
            L.append(f"| {fn} | {SETS[s]} | " + " | ".join(cells) + " |")
    L += speed_table()
    (V / "data" / "part1_tables.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))


if __name__ == "__main__":
    main()
