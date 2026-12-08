"""Where tracking_tests finds its inputs: the sim2real digital twin (renders, intrinsics, scene
writers) and the payload_vision package (flight detector, installed into the venv).

sim2real is found at $SIM2REAL_ROOT, else as the sibling folder ../sim2real. PAYLOAD_RENDERS and
PAYLOAD_INTRINSICS override single paths."""
from __future__ import annotations

import os
from pathlib import Path

HERE = Path(__file__).resolve().parent
SIM2REAL = Path(os.environ.get("SIM2REAL_ROOT") or HERE.parent / "sim2real")

_RENDERS = ("work/renders",)
_INTRINSICS = ("assets/camera/calibration/combined/intrinsics.json",)


def _first(env: str, candidates: tuple[str, ...], probe: str = "") -> Path | None:
    if os.environ.get(env):
        return Path(os.environ[env])
    for c in candidates:
        p = SIM2REAL / c
        if (p / probe).exists() if probe else p.exists():
            return p
    return None


def renders_dir() -> Path | None:
    """sim2real's render folder holding payload_id_A5/, payload_grass/, ... (env PAYLOAD_RENDERS)."""
    return _first("PAYLOAD_RENDERS", _RENDERS, probe="payload_id_A5")


def intrinsics_file() -> Path | None:
    """Calibrated camera intrinsics JSON (env PAYLOAD_INTRINSICS)."""
    return _first("PAYLOAD_INTRINSICS", _INTRINSICS)
