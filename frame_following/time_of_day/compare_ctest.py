"""Compare two render folders of the same frames (sim2real docs/pipelining.md, E2).

    python compare_ctest.py <dirA> <dirB>

Per frame fNNNN present in both: 2_sensor_dn.png and 3_mjpeg.png pixel equality (count of differing
pixels, max |diff|), 1_scene_radiance.png likewise, and pose.json exposure_s (relative difference).
Prints one line per frame and a verdict: IDENTICAL (every DN image equal), else DIFFERENT.
"""
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image


def img(p):
    return np.asarray(Image.open(p)).astype(np.int32)


def main(a, b):
    a, b = Path(a), Path(b)
    frames = sorted({p.name for p in a.glob("f*") if p.is_dir()} & {p.name for p in b.glob("f*") if p.is_dir()})
    if not frames:
        sys.exit(f"no common frames in {a} and {b}")
    same = True
    for f in frames:
        parts = []
        for name in ("2_sensor_dn.png", "3_mjpeg.png", "1_scene_radiance.png"):
            pa, pb = a / f / name, b / f / name
            if not (pa.is_file() and pb.is_file()):
                parts.append(f"{name} missing"); same = False; continue
            x, y = img(pa), img(pb)
            d = np.abs(x - y)
            n = int((d > 0).sum())
            parts.append(f"{name.split('.')[0]} {n} px differ (max {int(d.max())})")
            if n and name != "1_scene_radiance.png":
                same = False
        ea = json.loads((a / f / "pose.json").read_text())["exposure_s"]
        eb = json.loads((b / f / "pose.json").read_text())["exposure_s"]
        parts.append(f"exposure rel diff {abs(ea - eb) / abs(ea):.2e}")
        print(f"{f}: " + "; ".join(parts))
    print(f"{len(frames)} frames: {'IDENTICAL' if same else 'DIFFERENT'} (sensor DN and MJPEG)")


if __name__ == "__main__":
    main(*sys.argv[1:3])
