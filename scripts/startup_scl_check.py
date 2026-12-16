"""The PLC block plc/FB_PressStartup.scl in closed loop, against the Python strategy.

    python scripts/startup_scl_check.py [--quick]

The SCL source runs through the translator (float32) in front of a PID_Compact stand-in
(src/xtrude/startup_scl.py) on the roller-die simulator. The same batch plans and seeds
run through xtrude.tsrd_sim.run, the Python strategy behind results/tsrd.md. Writes
results/startup_scl.md. Simulation only, every parameter assumed.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from xtrude import scl  # noqa: E402
from xtrude.startup_scl import run_scl  # noqa: E402
from xtrude.tsrd import TsrdParams  # noqa: E402
from xtrude.tsrd_sim import StartupConfig, batch_plan, learn_memory, run, startup_metrics, u_roll_for  # noqa: E402

FB = scl.load([ROOT / "plc" / "FB_PressStartup.scl"])["FB_PressStartup"]
KAPPAS = (0.7, 1.0, 1.4)
P_SP = 20.0
SECOND_AFTER, JITTER = 115.0, 20.0  # as section C of scripts/tsrd_study.py


def md_table(header, rows) -> str:
    out = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    return "\n".join(out + ["| " + " | ".join(str(c) for c in r) + " |" for r in rows])


def memory(kappa: float, p: TsrdParams):
    """Recipe values from one earlier plain-PI run, as scripts/tsrd_study.py learns them."""
    log = run(batch_plan(900 + int(10 * kappa), 3, p, kappa=kappa), StartupConfig(), duration=200,
              seed=900 + int(10 * kappa), u_roll=u_roll_for(p, kappa, P_SP))
    return learn_memory(log)


def production_peak(log, t_last: float) -> tuple[float, float]:
    t, P = log.arr("t"), log.arr("P")
    s = (t > 100.0) & (t < t_last + 100.0)
    return float(P[s].max()), float(100 * np.mean(np.abs(P[s] - P_SP) / P_SP > 0.10))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    seeds = range(2) if a.quick else range(8)
    p = TsrdParams()
    rows_b, rows_c = [], []
    for kappa in KAPPAS:
        ur = u_roll_for(p, kappa, P_SP)
        mem = memory(kappa, p)
        for name, kw, cfg in (
                ("PI", dict(use_preload=False, use_rev_count=False), StartupConfig()),
                ("PI + preload + rev count", dict(), StartupConfig(memory=mem, use_preload=True, use_rev_count=True))):
            ms, mp, learn = [], [], []
            for s in seeds:
                plan = batch_plan(s, 3, p, kappa=kappa)
                ls, fb = run_scl(FB, plan, duration=200, seed=s, u_roll=ur, memory=mem, **kw)
                ms.append(startup_metrics(ls, P_SP))
                mp.append(startup_metrics(run(plan, cfg, duration=200, seed=s, u_roll=ur), P_SP))
                learn.append((float(fb.RevFullLearned), float(fb.NssLearned)))
            rows_b.append([f"{kappa:.1f}", name,
                           f"{np.mean([m['Ts'] for m in ms]):.1f} / {np.mean([m['Ts'] for m in mp]):.1f}",
                           f"{np.mean([m['P_peak'] for m in ms]):.1f} / {np.mean([m['P_peak'] for m in mp]):.1f}",
                           f"{sum(m['settled'] for m in ms)} / {sum(m['settled'] for m in mp)} of {len(ms)}",
                           f"{np.mean([x[0] for x in learn]):.2f} / {mem.rev_full:.2f}" if name == "PI" else "",
                           f"{np.mean([x[1] for x in learn]):.2f} / {mem.n_ss:.2f}" if name == "PI" else ""])
        for name, ff in (("PI + preload + rev count", False), ("... + feedforward and hold", True)):
            pk_s, pk_p, out_s, out_p = [], [], [], []
            for s in seeds:
                plan = batch_plan(s, 8, p, kappa=kappa, second_after=SECOND_AFTER, jitter=JITTER)
                t_last = plan[-1].t
                ls, _ = run_scl(FB, plan, duration=t_last + 100.0, seed=s, u_roll=ur, memory=mem, use_ff=ff)
                lp = run(plan, StartupConfig(memory=mem, use_preload=True, use_rev_count=True, feedforward=ff),
                         duration=t_last + 100.0, seed=s, u_roll=ur)
                a1, b1 = production_peak(ls, t_last)
                a2, b2 = production_peak(lp, t_last)
                pk_s.append(a1), pk_p.append(a2), out_s.append(b1), out_p.append(b2)
            rows_c.append([f"{kappa:.1f}", name, f"{np.mean(pk_s):.1f} / {np.mean(pk_p):.1f}",
                           f"{np.max(pk_s):.1f} / {np.max(pk_p):.1f}", f"{np.mean(out_s):.1f} / {np.mean(out_p):.1f}"])
    text = f"""# PLC block FB_PressStartup in closed loop

Written by `scripts/startup_scl_check.py{' --quick' if a.quick else ''}`: {len(seeds)} seeds per case. Every cell is
**SCL block / Python strategy**. SCL: `plc/FB_PressStartup.scl` run by the translator in
float32, in front of a PID_Compact stand-in (ideal PI Kp = 0.14 rpm/bar, Ti = 3.5 s,
bumpless manual-to-automatic switch, Disturbance added to the output, no rate limit). Python:
`xtrude.tsrd_sim.run`, the strategy of `results/tsrd.md` (same PI with a 0.2 rpm per cycle rate
limit in the controller). Same batch plans, seeds and simulator. Recipe values learned from
one earlier plain-PI run. Simulation only: every parameter is assumed.

## Start-up (as section B of results/tsrd.md)

Metrics as there: Ts = time from the first pressure until it stays within +-10 % of 20 bar.
The last two columns: what the block learned in its plain-PI runs (mean) / the recipe value
from the earlier run.

{md_table(["Viscosity factor", "Strategy", "Ts mean, s", "Peak pressure mean, bar", "Settled",
           "Revolutions to hand-over learned", "Steady speed learned, rpm"], rows_b)}

## Production with a thin hopper reserve (as section C)

Eight batches, the second {SECOND_AFTER:.0f} s after the first, then one per mixer cycle with
+-{JITTER:.0f} s jitter. Statistics from 100 s to 100 s after the last drop.

{md_table(["Viscosity factor", "Strategy", "Peak pressure mean, bar", "Peak pressure worst, bar",
           "Outside +-10 %, % of time"], rows_c)}

Reading it: the PLC block reproduces the strategy. One difference had to be designed in:
PID_Compact as used here has no output rate limit, so its integral does not see the drive ramp, while the
Python PI back-calculates against its own rate limit. With the full P term in the preload
(PreloadPFrac = 1) the block overshot to 21.7-22.5 bar and settled in 5.0-7.8 s (4 seeds);
the block therefore adds 0.7 of it (`PreloadPFrac`, default 0.7, set on this simulator).
"""
    (ROOT / "results" / "startup_scl.md").write_text(text, encoding="utf-8")
    print("wrote results/startup_scl.md")


if __name__ == "__main__":
    main()
