"""Videos of the rendered descent_mounted_light_s1 (prompt 09), CPU only, one frame in memory at a time.

    <sim2real>/.venv/Scripts/python.exe results/flight_noise_mounted/scripts/make_videos.py [--crf30 20] [--crf100 18]

Writes results/flight_noise_mounted/video/:
  mounted_descent_raw_realtime.mp4        100 fps, the 3_mjpeg.png frames only.
  mounted_descent_annotated_labelled.mp4  30 fps (slowed), same layout as flight_noise/video/
                                          noisy_descent_annotated_labelled.mp4: truth ring, labelled centre (orange X),
                                          faint plain Detection.centre (light-blue +), strip with time / height / roll /
                                          pitch / error / ID / mode, timeline, centre method.
Re-tracks exactly as accuracy_pass_2/scripts/evaluate.py --labelled --attitude (gravity_cam from each pose.json's
camera_to_m) and asserts the found pattern and every per-frame error against data/eval_mounted_lab_att.json.
Adapted from the (uncommitted) script that made flight_noise/video/noisy_descent_annotated_labelled.mp4.
"""
import argparse
import json
import math
import sys
from dataclasses import replace
from pathlib import Path

import av
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FF = Path(__file__).resolve().parents[3]
AP2 = FF / 'results/accuracy_pass_2'
sys.path.insert(0, str(AP2 / 'scripts'))
import common as C  # noqa: E402  (puts frame_following on sys.path)
from proto_parallax import CAM  # noqa: E402
from payload_vision import DetectorConfig, Tracker, decode_id  # noqa: E402

SEQ = 'descent_mounted_light_s1'
OUT = FF / 'results/flight_noise_mounted/video'
REF = AP2 / 'data/eval_mounted_lab_att.json'
K_TRUE = 7

W, H, STRIP, BAR = 1280, 800, 52, 36
TL = H - STRIP - BAR
F_B = ImageFont.truetype('C:/Windows/Fonts/consolab.ttf', 24)
F_M = ImageFont.truetype('C:/Windows/Fonts/consola.ttf', 18)
F_BIG = ImageFont.truetype('C:/Windows/Fonts/consolab.ttf', 30)
GREEN, ORANGE, RED, WHITE, GREY = (60, 230, 90), (255, 150, 30), (235, 60, 50), (255, 255, 255), (190, 190, 190)
FAINT = (120, 200, 255, 150)
MODE = {'roi': 'tracking (ROI)', 'full': 'full-frame search', 'none': 'NO LOCK - searching'}


class Writer:
    def __init__(self, name, fps, crf):
        self.c = av.open(str(OUT / name), 'w', options={'movflags': '+faststart'})
        s = self.c.add_stream('libx264', rate=fps)
        s.width, s.height, s.pix_fmt = W, H, 'yuv420p'
        s.options = {'crf': str(crf), 'preset': 'slow', 'profile': 'high'}
        self.s = s

    def write(self, a, fmt):
        for p in self.s.encode(av.VideoFrame.from_ndarray(a, format=fmt)):
            self.c.mux(p)

    def release(self):
        for p in self.s.encode():
            self.c.mux(p)
        self.c.close()


def truth_marker(dr, x, y):
    if 0 <= x < W and 0 <= y < TL:
        R, gap, L = 14, 18, 12
        dr.ellipse([x - R, y - R, x + R, y + R], outline=GREEN, width=2)
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            dr.line([x + dx * gap, y + dy * gap, x + dx * (gap + L), y + dy * (gap + L)], fill=GREEN, width=2)
        return
    cx, cy = min(max(x, 30), W - 30), min(max(y, 30), TL - 30)
    ang = math.atan2(y - cy, x - cx) if (x, y) != (cx, cy) else -math.pi / 2
    tip = (cx + 22 * math.cos(ang), cy + 22 * math.sin(ang))
    lft = (cx + 10 * math.cos(ang + 2.5), cy + 10 * math.sin(ang + 2.5))
    rgt = (cx + 10 * math.cos(ang - 2.5), cy + 10 * math.sin(ang - 2.5))
    dr.polygon([tip, lft, rgt], fill=GREEN)
    dr.text((cx + 30, cy + 8), 'payload out of view', font=F_M, fill=GREEN, stroke_width=2, stroke_fill=(0, 0, 0))


def main_marker(dr, x, y):          # labelled centre: orange X
    a = 9
    for w, col in ((5, (0, 0, 0, 160)), (2, ORANGE)):
        dr.line([x - a, y - a, x + a, y + a], fill=col, width=w)
        dr.line([x - a, y + a, x + a, y - a], fill=col, width=w)


def faint_marker(dr, x, y):         # unlabelled Detection.centre: faint light-blue +
    a = 7
    dr.line([x - a, y, x + a, y], fill=FAINT, width=1)
    dr.line([x, y - a, x, y + a], fill=FAINT, width=1)


def banner(dr, text, col):
    tw = dr.textlength(text, font=F_BIG)
    x0, y0 = (W - tw) / 2 - 18, TL - 66
    dr.rectangle([x0, y0, x0 + tw + 36, y0 + 46], fill=(0, 0, 0, 190), outline=col, width=3)
    dr.text((x0 + 18, y0 + 7), text, font=F_BIG, fill=col)


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    ap = argparse.ArgumentParser()
    ap.add_argument('--crf30', type=int, default=20)
    ap.add_argument('--crf100', type=int, default=18)
    a = ap.parse_args()
    OUT.mkdir(exist_ok=True)
    ref = json.loads(REF.read_text())['sequences'][SEQ]['tracker']
    ref_err = ref['errors']
    fdirs, poses = C.load_sequence(SEQ)
    last = len(fdirs) - 1
    assert len(ref_err) == last + 1, (len(ref_err), last + 1)
    found_all = [e is not None for e in ref_err]
    inview_all = []
    for p in poses:
        x, y = (float(v) for v in C.truth_px(p))
        inview_all.append(0 <= x < W and 0 <= y < H)
    losses = [i for i in range(1, last + 1) if found_all[i - 1] and not found_all[i]]
    reacqs = [i for i in range(1, last + 1) if not found_all[i - 1] and found_all[i]]

    def timeline(dr, i, method, fallback):
        dr.rectangle([0, TL, W, TL + BAR], fill=(0, 0, 0, 175))
        dr.ellipse([12, TL + 10, 28, TL + 26], outline=GREEN, width=2)
        dr.text((34, TL + 8), 'truth', font=F_M, fill=WHITE)
        main_marker(dr, 108, TL + 18)
        dr.text((124, TL + 8), 'labelled', font=F_M, fill=WHITE)
        faint_marker(dr, 228, TL + 18)
        dr.text((242, TL + 8), 'centre', font=F_M, fill=(170, 215, 255))
        x0, x1, y0, y1 = 325, 975, TL + 10, TL + 24
        sx = lambda f: x0 + (x1 - x0) * f / last  # noqa: E731
        for f in range(last + 1):
            col = (40, 170, 70) if found_all[f] else ((150, 30, 25) if not inview_all[f] else RED)
            if f in fallback:
                col = ORANGE
            dr.rectangle([sx(f), y0, sx(f + 1), y1], fill=col)
        for f in losses + reacqs:
            dr.line([sx(f), y0 - 4, sx(f), y1 + 4], fill=WHITE, width=1)
        px = sx(i)
        dr.polygon([(px - 6, y1 + 9), (px + 6, y1 + 9), (px, y1 + 1)], fill=WHITE)
        dr.line([px, y0 - 3, px, y1 + 1], fill=WHITE, width=2)
        if method is None:
            txt, col = 'centre: --', GREY
        elif method == 'none':
            txt, col = 'centre: FALLBACK', ORANGE
        else:
            txt, col = f'centre: labelled ({method})', GREEN
        dr.text((W - 14, TL + 8), txt, font=F_M, fill=col, anchor='ra')

    # pass 1: track (needed first so the timeline can show every frame's fallback state)
    trk = Tracker(replace(DetectorConfig(), label_rings=True), camera=CAM)
    recs, maxdiff, meth_count = [], 0.0, {}
    for i, (fd, pose) in enumerate(zip(fdirs, poses)):
        assert int(pose['frame']) == i and pose.get('optics_image_scale', 1) == 1, i
        g = C.read(fd)
        grav = C.cam(pose)[0] @ np.array([0.0, 0.0, -1.0])
        d = trk.update(g, gravity_cam=grav)
        tx, ty = (float(v) for v in C.truth_px(pose))
        assert (d is not None) == found_all[i], i
        rec = dict(tx=tx, ty=ty, mode=trk.last_mode, d=None, main=None, e=None, meth=None, k=None)
        if d is not None:
            main = d.centre_labelled if d.centre_labelled is not None else d.centre
            e = math.dist(main, (tx, ty))
            maxdiff = max(maxdiff, abs(e - ref_err[i]))
            meth_count[d.centre_labelled_method] = meth_count.get(d.centre_labelled_method, 0) + 1
            r = decode_id(g, d)
            rec.update(d=tuple(d.centre), main=tuple(main), e=e, meth=d.centre_labelled_method,
                       k=r.k if r.accepted else None)
        recs.append(rec)
    assert maxdiff < 1e-3, maxdiff
    fallback = {i for i, r in enumerate(recs) if r['meth'] == 'none'}

    # pass 2: write both videos
    raw = Writer('mounted_descent_raw_realtime.mp4', 100, a.crf100)
    ann = Writer('mounted_descent_annotated_labelled.mp4', 30, a.crf30)
    for i, (fd, pose, rec) in enumerate(zip(fdirs, poses, recs)):
        g = C.read(fd)
        raw.write(g, 'gray')
        im = Image.fromarray(g).convert('RGB')
        dr = ImageDraw.Draw(im, 'RGBA')
        truth_marker(dr, rec['tx'], rec['ty'])
        if rec['d'] is not None:
            faint_marker(dr, *rec['d'])
            main_marker(dr, *rec['main'])
        timeline(dr, i, rec['meth'], fallback)
        lost_since = max([f for f in losses if f <= i], default=None)
        back_at = min([f for f in reacqs if lost_since is not None and f > lost_since], default=None)
        if lost_since is not None and (back_at is None or i < back_at):
            banner(dr, f'LOCK LOST at frame {lost_since}', RED)
        elif lost_since is not None and back_at is not None and back_at <= i < back_at + 45:
            banner(dr, f'RE-ACQUIRED at frame {back_at}', GREEN)
        elif i in fallback:
            banner(dr, 'no rings labelled - fallback to plain centre', ORANGE)
        dr.rectangle([0, H - STRIP, W, H], fill=(0, 0, 0, 200))
        err = f"{rec['e']:.2f} px" if rec['e'] is not None else '  --   '
        k = rec['k'] if rec['k'] is not None else '-'
        txt = (f"t {i/100:4.2f} s  h {pose['height_m']:5.2f} m  roll {pose.get('cam_roll_deg', 0):+5.1f}\u00b0 "
               f"pitch {pose.get('cam_pitch_deg', 0):+5.1f}\u00b0  err {err}  ID {k}")
        dr.text((14, H - STRIP + 13), txt, font=F_B, fill=WHITE)
        mcol = {'roi': GREEN, 'full': ORANGE, 'none': RED}[rec['mode']]
        dr.text((W - 14, H - STRIP + 6), MODE[rec['mode']], font=F_M, fill=mcol, anchor='ra')
        dr.text((W - 14, H - STRIP + 28), f'frame {i:3d}/{last}', font=F_M, fill=GREY, anchor='ra')
        ann.write(np.asarray(im), 'rgb24')
    raw.release()
    ann.release()
    errs = [r['e'] for r in recs if r['e'] is not None]
    summ = dict(sequence=SEQ, frames=last + 1, found=len(errs), losses=losses, reacquisitions=reacqs,
                methods=meth_count, fallback_frames=sorted(fallback),
                id_accepted=sum(1 for r in recs if r['k'] is not None),
                id_wrong=sum(1 for r in recs if r['k'] is not None and r['k'] != K_TRUE),
                max_abs_diff_vs_eval_px=maxdiff,
                err=dict(med=float(np.median(errs)), p95=float(np.percentile(errs, 95)), max=float(max(errs))),
                crf30=a.crf30, crf100=a.crf100)
    (OUT / 'video_summary.json').write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ))
    for n in ('mounted_descent_raw_realtime.mp4', 'mounted_descent_annotated_labelled.mp4'):
        p = OUT / n
        c = av.open(str(p))
        s = c.streams.video[0]
        print(n, f'{p.stat().st_size/1e6:.2f} MB', s.frames, 'frames', s.average_rate, 'fps',
              f'{c.duration/1e6:.2f} s', s.codec_context.profile, s.format.name)
        c.close()


if __name__ == '__main__':
    main()
