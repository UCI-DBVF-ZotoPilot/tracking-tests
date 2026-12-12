"""Labelled contact sheets of the 10 m detector-eval overlays (poses; camera-setting extremes)."""
import json
import sys
from pathlib import Path

import cv2
import numpy as np

out_dir = Path(r"%USERPROFILE%/projects/dbvf_studies/tracking_tests/detector_eval/out")
dst = Path(sys.argv[1])
rows = json.load(open(out_dir / "eval_results.json"))["rows"]
by = {f"{r['set']}__{r['pose']}": r for r in rows}


def tile(name):
    img = cv2.imread(str(out_dir / "overlays" / f"{name}.png"))
    img = cv2.resize(img, (480, 300), interpolation=cv2.INTER_AREA)
    r = by.get(name)
    set_, pose = name.split("__")
    if r is None:
        lab2 = "no result row"
        col = (128, 128, 128)
    else:
        if r["found"]:
            lab2 = f"err {r['err_px']:.2f} px ({r['err_cm']:.1f} cm)"
            if r.get("truth_k"):
                lab2 += f"  ID {r['id_k'] if r['id_accepted'] else '-'} (true {r['truth_k']})"
            col = (0, 200, 0)
        else:
            lab2 = "NOT FOUND"
            col = (0, 0, 255)
        if r.get("expected_fail"):
            lab2 += "  [expected fail]"
            col = (0, 165, 255)
        lab2 += f"  off-nadir {r['off_nadir_deg']:.0f} deg"
    bar = np.zeros((52, 480, 3), np.uint8)
    cv2.putText(bar, f"{set_.replace('payload_', '')}  {pose}", (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.putText(bar, lab2, (6, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
    return np.vstack([bar, img])


def sheet(names, path, title, cols=4):
    tiles = [tile(n) for n in names]
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    grid = np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])
    head = np.zeros((40, grid.shape[1], 3), np.uint8)
    cv2.putText(head, title, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    cv2.imwrite(str(path), np.vstack([head, grid]))
    print(path)


ov = sorted(p.stem for p in (out_dir / "overlays").glob("*h10.00*.png"))
poses = [n for n in ov if n.startswith(("payload_grass", "payload_id_A7", "payload_shadow"))]
extremes = [n for n in ov if n.startswith("payload_idx_extremes__A7")]
sheet(poses, dst / "detector_10m_poses.png",
      "Detector at 10 m: payload across the frame (u,v = position in frame, +-0.97 = edge), IDs, drone shadow")
sheet(extremes, dst / "detector_10m_camera_extremes.png",
      "Detector at 10 m, payload A7 (k=7): exposure target, gain, gamma and linear-output extremes")
