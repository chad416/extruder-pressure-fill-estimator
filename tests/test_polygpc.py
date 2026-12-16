"""Polynomial / GPC design chain (xtrude.polygpc, xtrude.pipeline) and plc/FB_PressGPC.scl."""

from pathlib import Path

import numpy as np
from scipy.signal import lfilter

from xtrude import scl
from xtrude.control import RSTRuntime
from xtrude.ident import TS
from xtrude.logfit import read_log
from xtrude.pipeline import design_all, export_db, identify_from_log, simulate_model
from xtrude.polygpc import (GPCRuntime, PIDCompactRuntime, fopdt_lag_model, gpc_law, identify_arx, ku_hf, ms_of)

ROOT = Path(__file__).resolve().parents[1]
FB = scl.load([ROOT / "plc" / "FB_PressGPC.scl"])["FB_PressGPC"]
f32 = np.float32
M = fopdt_lag_model(4.6, 2.2, 0.2)


def test_arx_recovers_a_first_order_lag_with_fractional_delay():
    # exact ZOH samples of K e^{-1.4 s}/(2.5 s + 1) at 1 s: one whole sample of delay plus 0.4
    K, tau, d, frac = 3.0, 2.5, 1, 0.4
    phi = np.exp(-1.0 / tau)
    b1 = K * (1 - np.exp(-(1 - frac) / tau))
    b2 = K * (np.exp(-(1 - frac) / tau) - phi)
    rng = np.random.default_rng(1)
    u = np.repeat(rng.normal(0, 1, 60), 5)
    y = lfilter(np.r_[np.zeros(d + 1), b1, b2], [1.0, -phi], u) + 7.0
    fit = identify_arx([(u + 10.0, y)])
    assert fit.nk == 2 and fit.excitation_ok
    assert abs(fit.K - K) < 1e-6 and abs(fit.tau - tau) < 1e-6
    assert abs(fit.theta - 1.4) < 1e-6


def test_gpc_law_is_offset_free_and_equals_its_rst_form():
    g = gpc_law(M, 10, 2, 5.0, 0.9, fa=0.9)
    assert abs(g.Kr - g.GY.sum()) < 1e-9
    # unsaturated: the runtime and the RST form give the same output sequence
    rt = GPCRuntime(g, -1e9, 1e9, 1e9)
    rt.init(0.0, 0.0, 0.0)
    c = g.rst()
    rr = RSTRuntime(c, -1e9, 1e9, 1e9)
    rr.init(0.0, 0.0, 0.0)
    rng = np.random.default_rng(3)
    for k in range(300):
        r, y = (1.0 if k > 20 else 0.0), float(rng.normal(0, 0.2))
        assert abs(rt.step(r, y) - rr.step(r, y)) < 1e-9


def _loop(ctrl_step, n=1500, seed=0):
    """Deviation plant M with noise, a load step and a setpoint step; returns the outputs."""
    rng = np.random.default_rng(seed)
    a, b = M.a, M.b
    yh, uh = np.zeros(len(a)), np.zeros(len(b))
    U = []
    for k in range(n):
        sp = 20.0 if k < 700 else 24.0
        d = -1.0 if 300 < k < 600 else 0.0
        y = 20.0 + yh[0] + rng.normal(0, 0.1)
        u = ctrl_step(sp, y)
        uh = np.roll(uh, 1)
        uh[0] = u - 11.0 + d
        yd = float(np.dot(b, uh) - np.dot(a[1:], yh[:len(a) - 1]))
        yh = np.roll(yh, 1)
        yh[0] = yd
        U.append(u)
    return np.array(U)


def test_gpc_scl_matches_reference_with_rate_limit_active():
    g = gpc_law(M, 5, 1, 1.0, 0.5, fa=0.8)  # fast enough that the rate limit acts often
    ref = GPCRuntime(g, 2.0, 30.0, 0.05)
    ref.init(20.0, 20.0, 11.0)
    s = FB()
    s.nY, s.nU, s.Kr, s.Fa = len(g.GY), len(g.GU), f32(g.Kr), f32(g.fa)
    for i, v in enumerate(g.GY):
        s.GY[i] = f32(v)
    for i, v in enumerate(g.GU):
        s.GU[i] = f32(v)
    s.OutLo, s.OutHi, s.RateMax = f32(2.0), f32(30.0), f32(0.05)
    s.Enable, s.Setpoint, s.Pv, s.TrackValue, s.Ff = False, f32(20.0), f32(20.0), f32(11.0), f32(0.0)
    s()
    s.Enable = True
    hit = []

    def st(sp, y):
        s.Setpoint, s.Pv = f32(sp), f32(y)
        s()
        hit.append(bool(s.AtLimit))
        return float(s.Out)

    U1 = _loop(lambda sp, y: ref.step(sp, y))
    U2 = _loop(st)
    assert any(hit)  # the rate limit was active at least once
    assert np.max(np.abs(U1 - U2)) < 2e-3


def test_pipeline_on_the_demo_log_gives_a_usable_design(tmp_path):
    log = read_log(ROOT / "results" / "logfit_demo_log.csv")
    fit, used = identify_from_log(log, batches=[1, 4, 7])  # viscosity factor 1.0
    assert used == [1, 4, 7] and fit.excitation_ok
    assert abs(fit.K - 4.63) / 4.63 < 0.10  # simulator's true small-signal gain
    d = design_all(fit, 0.14, 3.5)
    m = d["model"]
    for name, (c, _) in d["ctrls"].items():
        if name != "PID (plant)":
            assert ms_of(c, m) <= 1.6 + 1e-9 and ku_hf(c, m) <= 0.25 + 1e-9, name
    # better than the plant PID on a 4 bar step on the model, for both advanced laws
    def iae(c):
        y, _ = simulate_model(c, m, noise=0.0)
        return float(np.sum(np.abs(y[10:] - 24.0)) * TS)

    base = iae(PIDCompactRuntime(0.14, 3.5, 2.0, 30.0))
    assert iae(RSTRuntime(d["poly"], 2.0, 30.0, 0.2)) < base
    assert iae(GPCRuntime(d["gpc"], 2.0, 30.0, 0.2)) < base
    p = tmp_path / "PressCtrlParams.scl"
    export_db(p, d["poly"], d["gpc"], fit, "poly")
    txt = p.read_text(encoding="utf-8")
    assert 'DATA_BLOCK "PressCtrlParams"' in txt and f"nY := {len(d['gpc'].GY)};" in txt
    import re
    body = txt.split("BEGIN")[1]
    # every Real start value carries a decimal point (TIA reads "1" as Int and rejects it)
    assert not re.search(r"\b(?:R|S|T|Ao|Bm|Am|GY|GU)\[\d\] := -?\d+;|\b(?:Kr|Fa) := -?\d+;", body)
