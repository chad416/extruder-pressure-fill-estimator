"""Closed loop: plc/FB_PressStartup.scl (run by the translator) in front of a PID_Compact
stand-in, on the batch-fed roller-die simulator. Mirrors xtrude.tsrd_sim.run, which holds
the same strategy in Python, so the PLC block can be checked against results/tsrd.md.
"""

from __future__ import annotations

import numpy as np

from .control import PIDRuntime
from .ident import TS
from .tsrd import Tsrd, TsrdParams
from .tsrd_sim import KP_ROBUST, TI_ROBUST, Batch, Log, RecipeMemory

f32 = np.float32


class PidCompactStandIn:
    """What PID_Compact V2 does with the inputs FB_PressStartup writes, as far as it matters
    here: ideal-form PI (Gain (1 + 1 / (Ti s))), output limits, Disturbance added to the
    output, ManualEnable = TRUE gives Output = ManualValue, and the switch back to automatic
    is bumpless (the integral is set so the output continues from the manual value).
    Not modelled: its own tuning, signal scaling, warnings, the derivative part (off)."""

    def __init__(self, gain: float, ti: float, lo: float, hi: float):
        self.pid = PIDRuntime(gain, ti, 0.0, lo, hi, du_max=1e9)
        self.lo, self.hi = lo, hi
        self.manual = True
        self.out = lo

    def __call__(self, sp: float, pv: float, manual: bool, mval: float, dist: float) -> float:
        if manual:
            self.out = min(max(mval, self.lo), self.hi)
            self.manual = True
            return self.out
        if self.manual:  # bumpless manual -> automatic
            self.pid.init(sp, pv, self.out - dist)
            self.manual = False
        self.out = self.pid.step(sp, pv, dist)
        return self.out


def run_scl(fb_cls, batches: list[Batch], *, duration: float, seed: int = 0, p: TsrdParams | None = None,
            u_roll: float = 1.0, memory: RecipeMemory | None = None, use_preload: bool = True,
            use_rev_count: bool = True, use_ff: bool = False, enable: bool = True,
            P_sp: float = 20.0, log_every: int = 10) -> tuple[Log, object]:
    p = p or TsrdParams()
    e = Tsrd(p, seed=seed)
    e.u_roll = u_roll
    fb = fb_cls()
    mem = memory or RecipeMemory()
    for name, val in (("Gain", KP_ROBUST), ("NFill", 16.0), ("NMin", p.N_min_rpm), ("NMax", p.N_max_rpm),
                      ("PThr", 3.0), ("Rho", p.rho), ("VRev", p.V_rev), ("VScrew", p.V_screw), ("VCh", p.V_ch),
                      ("EpsMax", p.eps_max), ("MC", p.m_c), ("QCal", 1.0), ("CycleTime", TS), ("PressSP", P_sp),
                      ("RecNss", mem.n_ss or 0.0), ("RecRevFull", mem.rev_full or 0.0)):
        setattr(fb, name, f32(val))
    fb.RecValid = mem.n_ss is not None and mem.rev_full is not None
    fb.UsePreload, fb.UseRevCount, fb.UseFf, fb.Enable = use_preload, use_rev_count, use_ff, enable
    pid = PidCompactStandIn(KP_ROBUST, TI_ROBUST, p.N_min_rpm, p.N_max_rpm)
    todo = list(batches)
    log = Log()
    for k in range(int(round(duration / TS))):
        t = k * TS
        fb.BatchDrop = False
        while todo and todo[0].t <= t:
            b = todo.pop(0)
            e.drop_batch(b.m, b.kappa)
            fb.BatchDrop, fb.BatchMass = True, f32(b.m)
        meas = e.measure()
        fb.PressAct, fb.RevAct, fb.QOut = f32(meas["P_bar"]), f32(meas["N_rpm"]), f32(e._q_out)
        fb()
        u = pid(float(fb.PidSetpoint), float(fb.PidInput), bool(fb.PidManualEnable), float(fb.PidManualValue),
                float(fb.PidDisturbance))
        e.step(u, TS)
        if k % log_every == 0:
            tr = e.truth()
            log.add(t=t, P=tr["P_bar"], P_meas=meas["P_bar"], u=u, N=tr["N_rpm"], phase=int(fb.Phase),
                    M=tr["M"], m_s=tr["m_s"], M_hat=float(fb.MassTotal), m_s_hat=float(fb.MassScrews),
                    revs=float(fb.Revs))
    return log, fb
