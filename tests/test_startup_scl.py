"""plc/FB_PressStartup.scl, run by the translator: the logic and the closed loop on the
roller-die simulator against the Python strategy (xtrude.tsrd_sim)."""

from pathlib import Path

import numpy as np

from xtrude import scl
from xtrude.startup_scl import run_scl
from xtrude.tsrd import TsrdParams
from xtrude.tsrd_sim import StartupConfig, batch_plan, learn_memory, run, startup_metrics, u_roll_for

ROOT = Path(__file__).resolve().parents[1]
FB = scl.load([ROOT / "plc" / "FB_PressStartup.scl"])["FB_PressStartup"]
f32 = np.float32


def _fb():
    b = FB()
    b.PressSP, b.PressAct, b.RevAct = f32(20), f32(0), f32(0)
    return b


def test_disabled_block_passes_the_plant_signals_through():
    b = _fb()
    b.Enable, b.PressAct, b.ManualEnableIn, b.ManualValueIn = False, f32(17.5), True, f32(12.0)
    b.BatchDrop, b.BatchMass = True, f32(200)
    b()
    assert (float(b.PidSetpoint), float(b.PidInput)) == (20.0, 17.5)
    assert b.PidManualEnable and float(b.PidManualValue) == 12.0
    assert float(b.PidDisturbance) == 0.0 and int(b.Phase) == 0
    assert float(b.MassTotal) == 200.0  # the material model runs anyway (HMI display)


def test_operator_manual_wins_in_every_phase():
    b = _fb()
    b.Enable, b.BatchDrop, b.BatchMass = True, True, f32(200)
    b.ManualEnableIn, b.ManualValueIn = True, f32(7.0)
    b()
    assert int(b.Phase) == 1 and b.PidManualEnable and float(b.PidManualValue) == 7.0


def test_starved_screws_hold_the_pi():
    b = _fb()
    b.Enable, b.UseFf, b.FfDelay = True, True, f32(0.05)
    b.BatchDrop, b.BatchMass = True, f32(200)
    b()  # first drop: filling at NFill
    assert int(b.Phase) == 1 and float(b.PidManualValue) == 16.0
    b.BatchDrop, b.PressAct = False, f32(5.0)
    b()  # pressure: hand-over cycle, still manual (bumpless switch in PID_Compact)
    assert int(b.Phase) == 3 and b.PidManualEnable
    for _ in range(3):
        b()  # screws not turning: tip fill 0 -> held
    assert int(b.Phase) == 4 and not b.PidManualEnable
    assert float(b.PidSetpoint) == float(b.PidInput) == 5.0
    assert abs(float(b.PidDisturbance)) <= 30.0


def test_closed_loop_start_up_matches_the_python_strategy():
    p, kappa, seed = TsrdParams(), 1.0, 2
    ur = u_roll_for(p, kappa, 20.0)
    mem = learn_memory(run(batch_plan(910, 3, p, kappa=kappa), StartupConfig(), duration=200, seed=910, u_roll=ur))
    plan = batch_plan(seed, 3, p, kappa=kappa)
    plain, fb = run_scl(FB, plan, duration=200, seed=seed, u_roll=ur, memory=mem, use_preload=False, use_rev_count=False)
    pre, _ = run_scl(FB, plan, duration=200, seed=seed, u_roll=ur, memory=mem)
    ref = run(plan, StartupConfig(memory=mem, use_preload=True, use_rev_count=True), duration=200, seed=seed, u_roll=ur)
    m_plain, m_pre, m_ref = startup_metrics(plain), startup_metrics(pre), startup_metrics(ref)
    assert m_pre["settled"] and m_plain["settled"]
    assert m_pre["Ts"] < 0.5 * m_plain["Ts"]
    assert m_pre["P_peak"] < m_plain["P_peak"] - 3.0
    assert abs(m_pre["P_peak"] - m_ref["P_peak"]) < 1.5
    assert abs(m_pre["Ts"] - m_ref["Ts"]) <= 2.0
    # learning in the plain run reproduces the recipe values of the Python learner
    assert abs(float(fb.RevFullLearned) - mem.rev_full) < 0.5
    assert abs(float(fb.NssLearned) - mem.n_ss) < 0.3
