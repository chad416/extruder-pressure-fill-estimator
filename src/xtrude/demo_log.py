"""Synthetic 1 s plant log of the batch-fed roller-die unit, and the simulator's true
small-signal dynamics, for the demos of scripts/fit_from_logs.py and xtrude.pipeline.

8 start-ups with the machine's plain PI, three viscosity factors, logged at 1 s in the
Czech Excel format (`;`, decimal comma, hh:mm:ss), the columns of the thesis [T1].
Every simulator parameter is assumed.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from .control import PIDRuntime
from .ident import TS
from .logfit import fit_fopdt, write_log
from .tsrd import RPM, Tsrd, TsrdParams
from .tsrd_sim import KP_ROBUST, TI_ROBUST, StartupConfig, batch_plan, run, u_roll_for

P_SP = 20.0
DEMO_KAPPAS = [1.0, 0.7, 1.4, 1.0, 0.7, 1.4, 1.0, 1.4]  # one start-up per BatchNum
SEG_LEN = 240.0  # s of log per batch: start-up from empty plus three mixer drops


def true_dynamics(kappa: float, p: TsrdParams) -> dict:
    """Small-signal N -> P model at the 20 bar running point, and the steady speed there."""
    e = Tsrd(p, seed=0)
    e.u_roll = u_roll_for(p, kappa, P_SP)
    e.steady(m_h=1e7, kappa=kappa)
    pid = PIDRuntime(KP_ROBUST, TI_ROBUST, 0.0, p.N_min_rpm, p.N_max_rpm, p.ramp_rpm_s * TS)
    u = e.N / RPM
    pid.init(P_SP, e.P / 1e5, u)
    for _ in range(3000):
        u = pid.step(P_SP, e.P / 1e5, 0.0)
        e.step(u, TS)
    n0 = e.N / RPM
    for _ in range(300):
        e.step(n0, TS)
    T, Nn, Pp = [], [], []
    for k in range(600):
        e.step(n0 + 0.3, TS)
        T.append(k * TS)
        Nn.append(e.N / RPM)
        Pp.append(e.P / 1e5)
    m = fit_fopdt(np.array(T), np.array(Nn), np.array(Pp), thetas=np.arange(0.0, 1.01, 0.05))
    return {"K": m.K, "tau": m.tau, "theta": m.theta, "n_ss": n0}


def make_demo_log(path: Path, p: TsrdParams) -> list[dict]:
    """Writes the log; returns per-batch truth (kappa, revolutions to the hand-over)."""
    t_all, cols = [], {c: [] for c in ("PressAct", "PressSP", "RevAct", "CalAct", "BatchNum")}
    truth, t_off = [], 0.0
    rng = np.random.default_rng(7)
    for i, kappa in enumerate(DEMO_KAPPAS):
        seed = 500 + i
        log = run(batch_plan(seed, 3, p, kappa=kappa), StartupConfig(), duration=SEG_LEN, seed=seed,
                  u_roll=u_roll_for(p, kappa, P_SP), log_every=1)
        t, Pm, N, u, revs = (log.arr(k) for k in ("t", "P_meas", "N", "u", "revs"))
        ih = int(np.argmax(Pm > 3.0))
        truth.append({"batch": i + 1, "kappa": kappa, "rev_full": float(revs[ih])})
        k1 = np.arange(0, len(t), int(round(1.0 / TS)))  # the PLC log samples once a second
        t_all += list(t[k1] + t_off)
        cols["PressAct"] += list(Pm[k1])
        cols["PressSP"] += [P_SP] * len(k1)
        cols["RevAct"] += list(N[k1] + rng.normal(0, 0.01, len(k1)))
        cols["CalAct"] += list(u[k1])
        cols["BatchNum"] += [i + 1] * len(k1)
        t_off += SEG_LEN
    write_log(path, np.array(t_all), {k: np.array(v) for k, v in cols.items()}, czech=True)
    return truth
