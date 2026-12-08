"""Frame following on a rendered sequence: payload_vision's Tracker over time vs per-frame detection.

    <sim2real>/.venv/Scripts/python.exe frame_following/run_tracking.py renders/descent_A7 [--k 7]

Reads <seq>/fNNNN/3_mjpeg.png (the camera frame as the flight computer gets it) and pose.json (truth,
projected by truth.py). Three runs over the same frames, in order:

* ``tracker``: payload_vision.Tracker as shipped: full-frame acquisition, then a ROI around the last
  centre; falls back to full frame on a ROI miss.
* ``tracker_cv``: the same detector with a constant-velocity predicted ROI (study prototype, not in
  payload_vision): the ROI is centred on last + (last - previous) and the jump gate is measured from
  the prediction. Shows what temporal prediction buys at sparse frame rates.
* ``per_frame``: detect() on every full frame, no memory (the baseline).

Per frame: found (confident or tracked), centre error vs truth, mode (roi/full/none), time. ID: decode_id
on each found frame, plus a running vote (majority of accepted k so far).
Writes <out>/frames.csv, summary.json, report.md and contact_sheet.png (out defaults to
results/<sequence name>/ next to this script; overlay video into <seq>/overlay.mp4, not versioned).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import time
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from payload_vision import DetectorConfig, Tracker, TrackerConfig, decode_id, detect
from truth import from_pose_json

HERE = Path(__file__).resolve().parent
BAD_PX = 10.0          # a found centre further than this from truth counts as a wrong detection


@dataclass
class CVTracker:
    """Constant-velocity ROI prediction around payload_vision's detector (study prototype)."""
    det_cfg: DetectorConfig = field(default_factory=DetectorConfig)
    cfg: TrackerConfig = field(default_factory=TrackerConfig)
    base: Tracker = None
    prev: tuple | None = None
    last_mode: str = "none"

    def __post_init__(self):
        self.base = Tracker(self.det_cfg, self.cfg)

    def update(self, frame):
        b = self.base
        if b.last is not None:
            c = np.array(b.last.centre)
            v = c - np.array(self.prev) if self.prev is not None else np.zeros(2)
            pred = c + v
            roi, scale = b.roi_for(b.last)
            half = roi[2] // 2 + int(np.linalg.norm(v))          # widen by the predicted step
            roi = (int(pred[0]) - half, int(pred[1]) - half, 2 * half, 2 * half)
            d = detect(frame, self.det_cfg, roi=roi, downscale=scale)
            if d is not None and math.dist(d.centre, pred) <= self.cfg.max_jump_frac * b.last.largest.a + 2:
                self.prev, b.last, b.lost = tuple(c), d, 0
                self.last_mode = "roi"
                return d
        d = detect(frame, self.det_cfg)
        if d is None or not d.confident:
            self.prev, b.last, self.last_mode = None, None, "none"
            return None
        self.prev = tuple(b.last.centre) if b.last is not None else None
        b.last, self.last_mode = d, "full"
        return d


class PerFrame:
    last_mode = "full"

    def update(self, frame):
        d = detect(frame)
        return d if d is not None and d.confident else None


def run(name, tracker, frames, truths, k_true):
    rows, votes = [], Counter()
    for (fname, img), (c_true, inside) in zip(frames, truths):
        t0 = time.perf_counter()
        d = tracker.update(img)
        dt = (time.perf_counter() - t0) * 1e3
        row = dict(run=name, frame=fname, mode=tracker.last_mode, found=d is not None, inside=inside,
                   truth_x=round(float(c_true[0]), 2), truth_y=round(float(c_true[1]), 2), ms=round(dt, 1),
                   err_px="", k="", k_margin="", vote="")
        if d is not None:
            row["err_px"] = round(math.dist(d.centre, c_true), 2)
            idr = decode_id(img, d)
            row["k"] = idr.k if idr.accepted else ""
            row["k_margin"] = round(idr.margin, 2)
            if idr.accepted:
                votes[idr.k] += 1
        row["vote"] = votes.most_common(1)[0][0] if votes else ""
        rows.append(row)
    found = [r for r in rows if r["found"]]
    good = [r for r in found if r["err_px"] <= BAD_PX]
    errs = [r["err_px"] for r in good]
    first_vote = next((i for i, r in enumerate(rows) if r["vote"] == k_true), None) if k_true else None
    summary = dict(
        run=name, frames=len(rows), in_view=sum(r["inside"] for r in rows), found=len(found),
        correct=len(good), wrong=len(found) - len(good),
        err_median_px=round(float(np.median(errs)), 2) if errs else None,
        err_max_px=round(float(max(errs)), 2) if errs else None,
        modes=dict(Counter(r["mode"] for r in rows)),
        ms_median=round(float(np.median([r["ms"] for r in rows])), 1),
        ms_roi_median=round(float(np.median([r["ms"] for r in rows if r["mode"] == "roi"])), 1)
        if any(r["mode"] == "roi" for r in rows) else None,
        id_frames_accepted=sum(1 for r in rows if r["k"] != ""),
        id_frames_wrong=sum(1 for r in rows if r["k"] not in ("", k_true)) if k_true else None,
        id_vote_final=rows[-1]["vote"], id_vote_correct_from_frame=first_vote,
        longest_gap_frames=max((len(s) for s in "".join("x" if not r["found"] else "." for r in rows).split(".")), default=0),
    )
    return rows, summary


def overlay(img, c_true, d, mode):
    o = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    cv2.drawMarker(o, tuple(int(round(v)) for v in c_true), (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
    if d is not None:
        for e in d.ellipses:
            cv2.ellipse(o, ((e.cx, e.cy), (2 * e.a, 2 * e.b), e.angle_deg), (0, 0, 255), 2)
    cv2.putText(o, mode, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 2)
    return o


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sequence", type=Path)
    ap.add_argument("--k", type=int, default=None, help="true payload ID (sector count); default from pose.json rings")
    ap.add_argument("--out", type=Path, default=None)
    a = ap.parse_args()
    seq = a.sequence.resolve()
    fdirs = sorted(p for p in seq.glob("f[0-9][0-9][0-9][0-9]") if (p / "3_mjpeg.png").is_file())
    if not fdirs:
        raise SystemExit(f"no rendered frames in {seq}")
    poses = [json.loads((p / "pose.json").read_text()) for p in fdirs]
    k_true = a.k
    if k_true is None and "@k" in poses[0].get("rings", ""):
        k_true = int(poses[0]["rings"].split("@k")[1].split(",")[0])
    frames = [(p.name, cv2.imread(str(p / "3_mjpeg.png"), cv2.IMREAD_GRAYSCALE)) for p in fdirs]
    truths = [from_pose_json(ps) for ps in poses]
    out = (a.out or HERE / "results" / seq.name).resolve()
    out.mkdir(parents=True, exist_ok=True)

    all_rows, summaries = [], []
    for name, trk in (("tracker", Tracker()), ("tracker_cv", CVTracker()), ("per_frame", PerFrame())):
        rows, s = run(name, trk, frames, truths, k_true)
        all_rows += rows
        summaries.append(s)
    with (out / "frames.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(all_rows[0]))
        w.writeheader()
        w.writerows(all_rows)
    meta = dict(sequence=seq.name, frames=len(frames), t_s=[poses[0]["t_s"], poses[-1]["t_s"]],
                height_m=[poses[0]["height_m"], poses[-1]["height_m"]], k_true=k_true, bad_px=BAD_PX,
                spp=poses[0].get("spp"), rings=poses[0].get("rings"))
    (out / "summary.json").write_text(json.dumps(dict(meta=meta, runs=summaries), indent=2))

    # overlays from the shipped tracker: contact sheet (versioned, small) + video (in the render folder)
    trk = Tracker()
    tiles, vw = [], None
    for (fname, img), (c_true, _) in zip(frames, truths):
        d = trk.update(img)
        o = overlay(img, c_true, d, f"{fname} {trk.last_mode}")
        if vw is None:
            vw = cv2.VideoWriter(str(seq / "overlay.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 5, (o.shape[1], o.shape[0]))
        vw.write(o)
        tiles.append(cv2.resize(o, (320, 200), interpolation=cv2.INTER_AREA))
    vw.release()
    cols = 8
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    sheet = np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])
    cv2.imwrite(str(out / "contact_sheet.png"), sheet)

    md = [f"# Frame following: {seq.name}", "",
          f"{len(frames)} frames, t {meta['t_s'][0]:.2f}-{meta['t_s'][1]:.2f} s, height {meta['height_m'][0]:.1f} -> "
          f"{meta['height_m'][1]:.1f} m, {meta['spp']} spp, rings `{meta['rings']}`, true ID k = {k_true}. "
          f"A found centre more than {BAD_PX:.0f} px from truth counts as wrong.", "",
          "| run | found / frames | wrong | centre error median / max px | modes | ms median (ROI) | ID frames accepted (wrong) | vote final | vote right from frame | longest gap |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for s in summaries:
        md.append(f"| {s['run']} | {s['found']} / {s['frames']} | {s['wrong']} | {s['err_median_px']} / {s['err_max_px']} | "
                  f"{s['modes']} | {s['ms_median']} ({s['ms_roi_median']}) | {s['id_frames_accepted']} ({s['id_frames_wrong']}) | "
                  f"{s['id_vote_final']} | {s['id_vote_correct_from_frame']} | {s['longest_gap_frames']} |")
    md += ["", "![contact sheet](contact_sheet.png)", ""]
    (out / "report.md").write_text("\n".join(md))
    print("\n".join(md[:len(summaries) + 6]))


if __name__ == "__main__":
    main()
