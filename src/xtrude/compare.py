"""Scenarios for the controller comparison on the batch-fed roller-die simulator (xtrude.tsrd).

Every controller is an object with init(r, y, u) and step(r, y, u_ff) -> u (speed setpoint,
rpm). The plant adds the drive ramp and the drive lag after it. Same seeds, batch plans and
measurement noise for every controller.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .ident import TS
from .tsrd import RPM, Tsrd, TsrdParams
from .tsrd_sim import batch_plan, u_roll_for

P_SP = 20.0
N_FILL, P_THR = 16.0, 3.0


@dataclass
class Trace:
    t: np.ndarray
    P: np.ndarray  # true pressure, bar
    u: np.ndarray  # speed setpoint, rpm
    r: np.ndarray


def _travel(u: np.ndarray) -> float:
    return float(np.sum(np.abs(np.diff(u))))


def setpoint_step(make, kappa: float = 1.0, *, step_bar: float = 4.0, seed: int = 0,
                  p: TsrdParams | None = None, t_before: float = 5.0, t_after: float = 40.0) -> tuple[dict, Trace]:
    """Running unit (hopper kept full) at 20 bar, then a setpoint step of step_bar."""
    p = p or TsrdParams()
    e = Tsrd(p, seed=seed)
    e.u_roll = u_roll_for(TsrdParams(), kappa, P_SP)  # roller speed set for the nominal plant
    e.steady(m_h=1e7, kappa=kappa)
    # settle at 20 bar with the controller itself, then log
    c = make()
    y = e.measure()["P_bar"]
    c.init(P_SP, y, e.N / RPM)
    for _ in range(int(60 / TS)):
        u = c.step(P_SP, e.measure()["P_bar"])
        e.step(u, TS)
        e.m_h = 1e7
    n = int((t_before + t_after) / TS)
    t, P, U, Rr = (np.zeros(n) for _ in range(4))
    for k in range(n):
        r = P_SP + (step_bar if k * TS >= t_before else 0.0)
        u = c.step(r, e.measure()["P_bar"])
        e.step(u, TS)
        e.m_h = 1e7
        t[k], P[k], U[k], Rr[k] = k * TS, e.truth()["P_bar"], u, r
    tr = Trace(t, P, U, Rr)
    return step_metrics(tr, t_before, step_bar), tr


def step_metrics(tr: Trace, t0: float, step: float) -> dict:
    s = tr.t >= t0
    t, P = tr.t[s] - t0, tr.P[s]
    y0 = float(np.mean(tr.P[(tr.t > t0 - 3) & (tr.t < t0)]))
    rel = (P - y0) / step
    i10 = int(np.argmax(rel >= 0.1))
    i90 = int(np.argmax(rel >= 0.9)) if np.any(rel >= 0.9) else len(rel) - 1
    out = np.abs(rel - 1.0) > 0.05
    last = int(np.max(np.nonzero(out)[0])) + 1 if np.any(out) else 0
    return {"rise": float(t[i90] - t[i10]), "overshoot": float(max(0.0, 100 * (rel.max() - 1.0))),
            "settle": float(t[min(last, len(t) - 1)]), "iae": float(np.sum(np.abs(tr.r[s] - P)) * TS),
            "travel": _travel(tr.u[s])}


def batch_run(make, kappa: float = 1.0, *, seed: int = 0, n_batches: int = 3, duration: float = 200.0,
              second_after: float | None = None, jitter: float = 12.0, p: TsrdParams | None = None,
              kappa_design: float = 1.0) -> Trace:
    """From an empty unit: filling at 16 rpm, automatic from the first 3 bar reading
    (bumpless), then production with the batch plan."""
    p = p or TsrdParams()
    e = Tsrd(p, seed=seed)
    e.u_roll = u_roll_for(TsrdParams(), kappa, P_SP)
    kw = {"second_after": second_after} if second_after is not None else {}
    plan = batch_plan(seed, n_batches, p, kappa=kappa, jitter=jitter, **kw)
    c = make()
    auto, u = False, p.N_min_rpm
    n = int(duration / TS)
    t, P, U, Rr = (np.zeros(n) for _ in range(4))
    for k in range(n):
        while plan and plan[0].t <= k * TS:
            b = plan.pop(0)
            e.drop_batch(b.m, b.kappa)
        y = e.measure()["P_bar"]
        if not auto:
            u = N_FILL if e.m_in > 0 else p.N_min_rpm
            if y > P_THR:
                auto = True
                c.init(y, y, u)  # reference starts at the reading (PI: see PIDCompactRuntime.init)
        if auto:
            u = c.step(P_SP, y)
        e.step(u, TS)
        t[k], P[k], U[k], Rr[k] = k * TS, e.truth()["P_bar"], u, P_SP
    return Trace(t, P, U, Rr)


def startup_metrics(tr: Trace, band: float = 0.10) -> dict:
    i0 = int(np.argmax(tr.P > 0.05))
    err = (tr.P[i0:] - P_SP) / P_SP
    out = np.abs(err) > band
    last = int(np.max(np.nonzero(out)[0])) + 1 if np.any(out) else 0
    w = slice(i0, i0 + int(60 / TS))
    return {"Ts": float(last * TS), "peak": float(tr.P.max()), "iae": float(np.sum(np.abs(tr.P[w] - P_SP)) * TS),
            "travel": _travel(tr.u[w])}


def production_metrics(tr: Trace, t_from: float = 100.0, t_to: float | None = None) -> dict:
    s = (tr.t > t_from) & (tr.t < (t_to if t_to is not None else tr.t[-1] + 1))
    P = tr.P[s]
    return {"peak": float(P.max()), "outside": float(100 * np.mean(np.abs(P - P_SP) / P_SP > 0.10)),
            "iae": float(np.sum(np.abs(P - P_SP)) * TS), "travel": _travel(tr.u[s])}
