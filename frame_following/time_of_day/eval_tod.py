"""Score time-of-day / drone-shadow renders with payload_vision (CPU only), re-using accuracy_pass_2's
evaluate.run_seq (same truth, same bands, same ID decode) so the numbers compare with earlier sequences.

    <sim2real>/.venv/Scripts/python.exe time_of_day/eval_tod.py <out.json> <render dir name under renders/> ...

Per sequence: the shipped Tracker and per-frame detection, scored three ways: plain centre, labelled
centre with gravity_cam (attitude), and ID (decode_id, k = 7). Height bands as accuracy_pass_2.
"""
import json
import sys
from dataclasses import replace
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "results" / "accuracy_pass_2" / "scripts"))
import evaluate as E  # noqa: E402
from payload_vision import DetectorConfig  # noqa: E402


def main():
    out = Path(sys.argv[1]); names = sys.argv[2:]
    res = json.loads(out.read_text()) if out.is_file() else {}
    for n in names:
        res[n] = {"plain": E.run_seq(n, DetectorConfig(), per_frame=True),
                  "labelled_attitude": E.run_seq(n, replace(DetectorConfig(), label_rings=True), per_frame=True, labelled=True, attitude=True)}
        for k, v in res[n].items():
            for run, r in v.items():
                a = r["all"]
                print(f"{n:34s} {k:18s} {run:9s} found {a.get('found')}/{a.get('n')}  "
                      f"err med {a.get('med')} p95 {a.get('p95')} max {a.get('max')}  ID ok {r.get('id_ok', r.get('ids'))}")
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(res, indent=1, default=str))


if __name__ == "__main__":
    main()
