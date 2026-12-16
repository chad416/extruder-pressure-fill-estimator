"""Tuning from a plant log export (src/xtrude/logfit.py, results/logfit.md)."""

import math

import numpy as np

from xtrude.logfit import fit_fopdt, fit_log, read_log, recipe_table, simc_pi, write_log
from xtrude.tsrd import TsrdParams
from xtrude.tsrd_sim import StartupConfig, batch_plan, run, u_roll_for


def test_reads_czech_excel_export_and_plain_csv(tmp_path):
    cz = tmp_path / "cz.csv"
    cz.write_text("Time;PressAct;PressSP;RevAct;CalAct;BatchNum;Recipe\n"
                  "23:59:59;1,5;20,0;12,25;12,3;7;A\n"
                  "00:00:00;1 234,5;20,0;12,0;12,0;7;A\n", encoding="utf-8")
    log = read_log(cz)
    assert np.allclose(log.t, [0.0, 1.0])  # midnight rollover
    assert np.allclose(log["PressAct"], [1.5, 1234.5])
    assert log.recipe == ["A", "A"]
    en = tmp_path / "en.csv"
    en.write_text("time,pressact,presssp,revact,calact,batchnum\n0,1.5,20,12,12,1\n1.5,2.5,20,12,12,1\n",
                  encoding="utf-8")
    log = read_log(en)
    assert np.allclose(log.t, [0.0, 1.5]) and np.allclose(log["PressAct"], [1.5, 2.5])


def test_writer_and_reader_round_trip(tmp_path):
    t = np.arange(5.0)
    cols = {"PressAct": np.linspace(0, 4, 5), "PressSP": np.full(5, 20.0), "RevAct": np.full(5, 11.5),
            "CalAct": np.full(5, 11.5), "BatchNum": np.array([1, 1, 2, 2, 2])}
    write_log(tmp_path / "x.csv", t, cols, czech=True)
    log = read_log(tmp_path / "x.csv")
    assert np.allclose(log["PressAct"], cols["PressAct"]) and np.allclose(log["BatchNum"], cols["BatchNum"])


def test_fopdt_fit_recovers_a_known_model_from_1s_samples():
    t = np.arange(0.0, 30.0, 1.0)
    u = 12.0 + 4.0 * (t < 8) - 1.5 * (t > 18)  # moves like a hand-over
    tf = np.arange(0.0, 30.0, 0.01)
    uf = np.interp(tf - 0.5, t, u, left=u[0])  # same inter-sample assumption as the fit
    x = np.empty_like(uf)
    x[0] = uf[0]
    for k in range(1, len(tf)):
        x[k] = x[k - 1] + (uf[k - 1] - x[k - 1]) * 0.01 / 2.5
    y = 3.0 + 4.6 * np.interp(t, tf, x)
    m = fit_fopdt(t, u, y)
    assert abs(m.K / 4.6 - 1) < 0.03 and abs(m.tau / 2.5 - 1) < 0.1 and abs(m.theta - 0.5) <= 0.2
    assert m.fit_pct > 95


def test_simc_rule():
    kp, ti = simc_pi(5.0, 2.5, 0.5, 2.0)
    assert math.isclose(kp, 2.5 / (5.0 * 2.5)) and math.isclose(ti, 2.5)


def test_log_from_simulator_gives_recipe_values_and_groups(tmp_path):
    """Two start-ups of different viscosity, logged at 1 s, written and read back."""
    p = TsrdParams()
    t_all, cols, truth, off = [], {c: [] for c in ("PressAct", "PressSP", "RevAct", "CalAct", "BatchNum")}, [], 0.0
    for i, kappa in enumerate((1.0, 1.4, 1.0)):
        log = run(batch_plan(700 + i, 3, p, kappa=kappa), StartupConfig(), duration=180, seed=700 + i,
                  u_roll=u_roll_for(p, kappa, 20.0), log_every=1)
        t, Pm, N, u, revs = (log.arr(k) for k in ("t", "P_meas", "N", "u", "revs"))
        truth.append(float(revs[int(np.argmax(Pm > 3.0))]))
        k1 = np.arange(0, len(t), 10)
        t_all += list(t[k1] + off)
        cols["PressAct"] += list(Pm[k1])
        cols["PressSP"] += [20.0] * len(k1)
        cols["RevAct"] += list(N[k1])
        cols["CalAct"] += list(u[k1])
        cols["BatchNum"] += [i + 1] * len(k1)
        off += 180.0
    write_log(tmp_path / "log.csv", np.array(t_all), {k: np.array(v) for k, v in cols.items()})
    res = fit_log(read_log(tmp_path / "log.csv"))
    assert [r.startup for r in res] == [True, True, True]
    for r, rf in zip(res, truth):
        assert abs(r.rev_full - rf) < 0.4  # revolutions to the hand-over
        assert abs(r.n_ss - 11.58) < 0.3  # steady speed at 20 bar (simulator: 11.58 rpm)
        assert r.fit_pct > 85
    assert res[0].group == res[2].group != res[1].group
    rows = recipe_table(res)
    assert len(rows) == 2 and all(r.Kp > 0 and r.Ti > 0 for r in rows)
