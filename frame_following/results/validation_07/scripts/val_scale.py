"""validation_07: check_render_scale.py's band-edge scale fit on the validation sets (CPU).
Radial scale k of detected band-edge centres vs exact predictions, with the render scale applied (truth uses
each pose's optics_image_scale) and without it. Expected: k ~ 0 with it on every set; the original-code set
a shows ~ +3e-3 without it (its 0.3 % magnification), sets b and c the same k either way (scale 1).

    python val_scale.py   -> data/scale_check.json
"""
import json
import sys
from pathlib import Path

V = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(V.parent / "accuracy_pass_2" / "scripts"))
import common as C  # noqa: E402
import check_render_scale as K  # noqa: E402

sys.stdout.reconfigure(encoding="utf-8")
out = {}
for s in ("a_orig_e76f256", "a1_origsettings_tilt", "b_current", "c_ref1024"):
    res = {}
    for on in (True, False):
        C.RENDER_SCALE = on
        k, n = K.scale_fit("validation_07/" + s, 1)
        res["k_with_scale" if on else "k_without_scale"] = float(k)
        res["edges"] = int(n)
    C.RENDER_SCALE = True
    out[s] = res
    print(f"{s}: k with render scale {1e3 * res['k_with_scale']:+.2f}e-3, without {1e3 * res['k_without_scale']:+.2f}e-3 "
          f"({res['edges']} edges)")
(V / "data" / "scale_check.json").write_text(json.dumps(out, indent=1))
