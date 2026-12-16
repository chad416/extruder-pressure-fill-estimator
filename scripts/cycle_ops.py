"""Worst-case operations per call of the controller FBs, from the SCL source itself.

    python scripts/cycle_ops.py

Runs plc/FB_PressureRST.scl (polynomial) and plc/FB_PressGPC.scl (matrix) through the
translator with its operation counters (src/xtrude/scl.py): once with the coefficients the
pipeline designs from the demo log, once with every array at its full length (the worst
case the block can be loaded with). Costed at the datasheet times of the CPU 1513-1 PN [P1]
as an upper bound; the S7-1517F target is a faster CPU (its times are not re-checked here).
Not measured on a PLC: PLCSIM / RUNTIME was not run. Writes results/cycle_ops.md.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from xtrude import scl  # noqa: E402
from xtrude.logfit import read_log  # noqa: E402
from xtrude.pipeline import design_all, identify_from_log  # noqa: E402

f32 = np.float32
T_NS = {"real": 256, "cmp": 256, "math": 256 * 20, "mov": 48, "int": 64}  # CPU 1513-1 PN [P1]


def count(fb) -> dict:
    fb.Enable = False
    fb()
    fb.Enable = True
    fb()
    scl.reset_ops()
    fb.Setpoint, fb.Pv = f32(24.0), f32(20.0)
    fb()
    return dict(scl.OPS)


def main() -> None:
    FB = scl.load([ROOT / "plc" / "FB_PressureRST.scl", ROOT / "plc" / "FB_PressGPC.scl"])
    fit, _ = identify_from_log(read_log(ROOT / "results" / "logfit_demo_log.csv"), batches=[1, 4, 7])
    d = design_all(fit, 0.14, 3.5)
    c, g = d["poly"], d["gpc"]
    rows = []
    for label, full in (("designed", False), ("worst case, all arrays full", True)):
        r = FB["FB_PressureRST"]()
        polys = {"R": c.R, "S": c.S, "T": c.T, "Ao": c.Ao}
        for nm, v in polys.items():
            arr = getattr(r, nm)
            vals = np.ones(8) * 0.01 if full else np.asarray(v)
            if nm in ("S", "Ao"):
                vals = np.r_[1.0, vals[1:]]
            for i in range(8):
                arr[i] = f32(vals[i] if i < len(vals) else 0.0)
        for nm, v in (("Bm", c.Bm), ("Am", c.Am)):
            arr = getattr(r, nm)
            for i in range(3):
                arr[i] = f32(v[i] if i < len(v) else 0.0)
        r.nR, r.nS, r.nT, r.nAo = (7, 7, 7, 7) if full else (len(c.R) - 1, len(c.S) - 1, len(c.T) - 1, len(c.Ao) - 1)
        rows.append(("FB_PressureRST (polynomial), " + label, count(r)))
        s = FB["FB_PressGPC"]()
        s.Kr, s.Fa = f32(g.Kr), f32(g.fa)
        n_y, n_u = (8, 8) if full else (len(g.GY), len(g.GU))
        for i in range(8):
            s.GY[i] = f32(g.GY[i] if i < len(g.GY) else 0.01)
            s.GU[i] = f32(g.GU[i] if i < len(g.GU) else 0.01)
        s.nY, s.nU = n_y, n_u
        rows.append(("FB_PressGPC (matrix), " + label, count(s)))
    lines = ["| Block | Real ops | Real compares | EXP/LN | Integer and loop | Moves | Estimate, µs (CPU 1513 times) |",
             "|---|---|---|---|---|---|---|"]
    for name, ops in rows:
        us = sum(ops.get(k, 0) * t for k, t in T_NS.items()) / 1e3
        lines.append(f"| {name} | {ops.get('real', 0)} | {ops.get('cmp', 0)} | {ops.get('math', 0)} | "
                     f"{ops.get('int', 0)} | {ops.get('mov', 0)} | {us:.0f} |")
    text = f"""# Operations per call of the controller FBs

Written by `scripts/cycle_ops.py`. One enabled call with a setpoint error, counted by the SCL
translator (`src/xtrude/scl.py`): every Real +,-,*,/ is a Real op, every explicit Real
comparison a compare (the translator does not count the comparisons inside LIMIT), every
assignment a move, every integer op and loop pass an integer op. "Designed" uses the coefficients the pipeline designs from the demo log
(RST degrees R/S/T/Ao = {len(c.R) - 1}/{len(c.S) - 1}/{len(c.T) - 1}/{len(c.Ao) - 1}; GPC {len(g.GY)} + {len(g.GU)} coefficients).

{chr(10).join(lines)}

Cost: the CPU 1513-1 PN datasheet times [P1] (256 ns per Real operation, 64 ns per integer
operation, 48 ns per move) as an upper bound; the S7-1517F of the target line is a faster CPU
and its datasheet times are not re-checked here. Either block uses well under 0.1 % of the
100 ms OB30 cycle. **Not measured**: no PLCSIM or RUNTIME measurement was run; the TIA V18
compile (0 errors, 0 warnings) is in `results/tia_compile_polygpc.txt`.
"""
    (ROOT / "results" / "cycle_ops.md").write_text(text, encoding="utf-8")
    print("wrote results/cycle_ops.md")


if __name__ == "__main__":
    main()
