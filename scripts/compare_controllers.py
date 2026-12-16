"""PID baseline vs polynomial (RST) vs matrix (GPC) pressure control on the batch-fed
roller-die simulator.

    python scripts/compare_controllers.py [--quick]

Design: `python -m xtrude.pipeline` on the synthetic 1 s log (src/xtrude/demo_log.py), recipe
group of viscosity factor 1.0, identified from closed-loop data without a test signal. The
same design then runs on plants of viscosity 0.7, 1.0 and 1.4 (a viscosity change the
controller is not retuned for) and with a drive twice as slow as assumed (model error).
Writes results/controllers.md, results/controllers.csv, results/controllers.json and
docs/img/controllers.png. Simulation only: every parameter is assumed.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from xtrude.compare import batch_run, production_metrics, setpoint_step, startup_metrics  # noqa: E402
from xtrude.control import RSTRuntime, margins  # noqa: E402
from xtrude.demo_log import DEMO_KAPPAS, make_demo_log, true_dynamics  # noqa: E402
from xtrude.ident import TS  # noqa: E402
from xtrude.logfit import read_log  # noqa: E402
from xtrude.pipeline import design_all, identify_from_log  # noqa: E402
from xtrude.polygpc import GPCRuntime, PIDCompactRuntime, fopdt_lag_model, ku_hf  # noqa: E402
from xtrude.tsrd import TsrdParams  # noqa: E402

KAPPAS = (0.7, 1.0, 1.4)
NAMES = ("PID (plant)", "PID retuned", "Polynomial (RST)", "GPC")
COLORS = {"PID (plant)": "#7a7a7a", "PID retuned": "#2a6fdb", "Polynomial (RST)": "#e07b00", "GPC": "#3a9e5a"}


def designs():
    p = TsrdParams()
    log_path = ROOT / "results" / "logfit_demo_log.csv"
    if not log_path.exists():
        make_demo_log(log_path, p)
    log = read_log(log_path)
    batches = [i + 1 for i, k in enumerate(DEMO_KAPPAS) if k == 1.0]
    fit, used = identify_from_log(log, batches=batches)
    d = design_all(fit, 0.14, 3.5)
    m, (Kp, Ti), poly, gpc = d["model"], d["pid"], d["poly"], d["gpc"]
    pp, gp = d["ctrls"]["Polynomial (RST)"][1], d["ctrls"]["GPC"][1]
    lo, hi, dm = p.N_min_rpm, p.N_max_rpm, p.ramp_rpm_s * TS
    make = {
        "PID (plant)": lambda: PIDCompactRuntime(0.14, 3.5, lo, hi),
        "PID retuned": lambda: PIDCompactRuntime(Kp, Ti, lo, hi),
        "Polynomial (RST)": lambda: RSTRuntime(poly, lo, hi, dm),
        "GPC": lambda: GPCRuntime(gpc, lo, hi, dm),
    }
    rst = {"PID (plant)": PIDCompactRuntime(0.14, 3.5, lo, hi).rst(), "PID retuned": PIDCompactRuntime(Kp, Ti, lo, hi).rst(),
           "Polynomial (RST)": poly, "GPC": gpc.rst()}
    info = {"fit": fit, "batches": used, "model": m, "pid": (Kp, Ti), "poly": pp, "gpc": gp, "gpc_law": gpc,
            "poly_rst": poly}
    return make, rst, info


def mean(ds: list[dict]) -> dict:
    return {k: float(np.mean([d[k] for d in ds])) for k in ds[0]}


def md_table(header, rows) -> str:
    out = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    return "\n".join(out + ["| " + " | ".join(str(c) for c in r) + " |" for r in rows])


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    seeds = range(2) if a.quick else range(4)
    make, rst, info = designs()
    p = TsrdParams()
    true = {k: fopdt_lag_model(*(true_dynamics(k, p)[x] for x in ("K", "tau", "theta"))) for k in KAPPAS}
    true_slow = fopdt_lag_model(*(true_dynamics(1.0, p)[x] for x in ("K", "tau", "theta")), tau_drive=1.0)
    R: dict = {n: {} for n in NAMES}
    traces = {}
    for n in NAMES:
        mk = make[n]
        for k in KAPPAS:
            R[n][f"step_{k}"] = mean([setpoint_step(mk, k, seed=s)[0] for s in seeds])
            R[n][f"start_{k}"] = mean([startup_metrics(batch_run(mk, k, seed=s)) for s in seeds])
        late = []
        for s in seeds:
            tr = batch_run(mk, 1.0, seed=s, n_batches=8, duration=900.0, second_after=115.0, jitter=20.0)
            late.append(production_metrics(tr, 100.0, 800.0))
        R[n]["late"] = mean(late)
        R[n]["drive_x2"] = mean([setpoint_step(mk, 1.0, seed=s, p=TsrdParams(tau_drive=1.0))[0] for s in seeds])
        R[n]["Ms"] = {str(k): margins(rst[n], true[k]).Ms for k in KAPPAS}
        R[n]["Ms_drive_x2"] = margins(rst[n], true_slow).Ms
        R[n]["Ms_model"] = margins(rst[n], info["model"]).Ms
        R[n]["Ku"] = ku_hf(rst[n], info["model"])
        traces[n] = (setpoint_step(mk, 1.0, seed=0)[1], batch_run(mk, 1.0, seed=0))

    def f(x, d=1):
        return f"{x:.{d}f}"

    rows_step = [[n, f"{k:.1f}", f(R[n][f'step_{k}']['rise']), f(R[n][f'step_{k}']['overshoot']),
                  f(R[n][f'step_{k}']['settle']), f(R[n][f'step_{k}']['iae']), f(R[n][f'step_{k}']['travel'])]
                 for k in KAPPAS for n in NAMES]
    rows_start = [[n, f"{k:.1f}", f(R[n][f'start_{k}']['Ts']), f(R[n][f'start_{k}']['peak']),
                   f(R[n][f'start_{k}']['iae'], 0), f(R[n][f'start_{k}']['travel'])] for k in KAPPAS for n in NAMES]
    rows_late = [[n, f(R[n]["late"]["peak"]), f(R[n]["late"]["outside"]), f(R[n]["late"]["iae"], 0),
                  f(R[n]["late"]["travel"], 0)] for n in NAMES]
    rows_rob = [[n, f(R[n]["Ms_model"], 2), *(f(R[n]["Ms"][str(k)], 2) for k in KAPPAS), f(R[n]["Ms_drive_x2"], 2),
                 f(R[n]["drive_x2"]["overshoot"]), f(R[n]["drive_x2"]["settle"]), f(R[n]["Ku"], 2)] for n in NAMES]
    # headline: viscosity 1.0
    k = 1.0
    rows_head = [[n, f(R[n][f"step_{k}"]["rise"]), f(R[n][f"step_{k}"]["overshoot"]), f(R[n][f"step_{k}"]["settle"]),
                  f(R[n][f"step_{k}"]["iae"]), f(R[n][f"start_{k}"]["Ts"]), f(R[n][f"start_{k}"]["peak"]),
                  f(R[n]["late"]["peak"]), f(R[n]["late"]["outside"]), f(R[n][f"step_{k}"]["travel"]),
                  f(R[n]["Ms"]["1.0"], 2)] for n in NAMES]
    log = read_log(ROOT / "results" / "logfit_demo_log.csv")
    rows_id = []
    for k in KAPPAS:
        fk, used = identify_from_log(log, batches=[i + 1 for i, kk in enumerate(DEMO_KAPPAS) if kk == k])
        tk = true_dynamics(k, p)
        rows_id.append([f"{k:.1f}", ", ".join(map(str, used)), f"{fk.K:.2f} / {tk['K']:.2f} ({100 * (fk.K / tk['K'] - 1):+.0f} %)",
                        f"{fk.tau:.2f} / {tk['tau']:.2f} ({100 * (fk.tau / tk['tau'] - 1):+.0f} %)",
                        f"{fk.theta:.2f} / {tk['theta']:.2f}", f"{fk.fit_pct:.1f}", fk.note])
    fit, pp, gp = info["fit"], info["poly"], info["gpc"]
    Kp, Ti = info["pid"]
    text = f"""# PID baseline vs polynomial (RST) vs matrix (GPC) control

Written by `scripts/compare_controllers.py{' --quick' if a.quick else ''}`: {len(seeds)} seeds per case, means.
Plant: the batch-fed roller-die simulator `xtrude.tsrd` (nonlinear, drive ramp 2 rpm/s,
drive lag 0.5 s, 0.1 bar noise, +-1 % screw ripple). Simulation only: every parameter is assumed.

**Design, once, from a log.** `python -m xtrude.pipeline` on the synthetic 1 s log
(`results/logfit_demo_log.csv`), batches {", ".join(map(str, info['batches']))} (viscosity factor 1.0), {fit.n} samples
after the hand-overs, no test signal. ARX(1,2,{fit.nk}): K = {fit.K:.2f} bar/rpm, tau = {fit.tau:.2f} s,
theta = {fit.theta:.2f} s, one-step fit {fit.fit_pct:.1f} %, excitation {fit.note}. The simulator's
true small-signal values at this point: K = {true_dynamics(1.0, p)['K']:.2f} bar/rpm, tau = {true_dynamics(1.0, p)['tau']:.2f} s.

All three designs meet the same limits on the design model: Ms <= 1.6, Ms <= 2.0 with the
gain x1.5 and /1.5, and a speed response to measurement noise above the screw-ripple
frequency (2.4 rad/s) of at most 0.25 rpm/bar. Among those, each has the lowest load IAE.
- **PID (plant):** Kp = 0.14 rpm/bar, Ti = 3.5 s, conditional-integration anti-windup, no
  output rate limit (PID_Compact as modelled here). The reference.
- **PID retuned:** the same structure retuned by SIMC [C9] from the same model:
  Kp = {Kp:.3f} rpm/bar, Ti = {Ti:.2f} s. Included so that the polynomial and GPC results are not
  only a comparison with a slow PI.
- **Polynomial (RST):** pole placement through the Diophantine equation, integrator in S,
  Hr = (1 + q^-1)/2, observer anti-windup: w0 = {pp['w0']:.3f} rad/s, zeta = {pp['zeta']}, auxiliary poles
  {pp['aux']}, reference model critically damped at wm = {pp['wm']:.3f} rad/s (chosen by the pipeline
  from a 4 bar step under the drive ramp on the identified model).
- **GPC:** matrix form on the CARIMA model, N2 = {gp['N2']}, Nu = {gp['Nu']}, lambda = {gp['lam']:.3g},
  measurement filter {gp['t_filt']:.1f} s in the prediction model, reference trajectory
  alpha = {gp['alpha']:.3f}. The PLC does {len(info['gpc_law'].GY)} + {len(info['gpc_law'].GU)} multiplications and one for the setpoint.

Identification per recipe group of the same log, ARX(1,2,nk) on 60 s after each hand-over,
against the simulator's small-signal truth at 20 bar (identified / true):

{md_table(["Viscosity factor", "Batches", "Gain, bar/rpm", "Time constant, s", "Dead time, s", "One-step fit, %", "Excitation"], rows_id)}

The gain is biased high at 0.7 and 1.4: the hand-over is a large-signal transient of a
nonlinear plant. The design rule tolerates a gain error of x1.5 and /1.5.

## Summary, viscosity factor 1.0

| Controller | Step rise, s | Step overshoot, % | Step settling ±5 %, s | Step IAE, bar s | Start-up: settling ±10 %, s | Start-up peak, bar | Late batch: worst peak, bar | Late batch: outside ±10 %, % | Speed travel in the step, rpm | Ms (true plant) |
|---|---|---|---|---|---|---|---|---|---|---|
{chr(10).join("| " + " | ".join(r) + " |" for r in rows_head)}

## Setpoint step 20 -> 24 bar, design for 1.0 on each viscosity

Rise 10-90 %, overshoot, settling into +-5 % of the step, IAE over 40 s, speed-setpoint travel.

{md_table(["Controller", "Viscosity factor", "Rise, s", "Overshoot, %", "Settling, s", "IAE, bar s", "Speed travel, rpm"], rows_step)}

## Start-up after the first batch drop (from empty, filling at 16 rpm, automatic from 3 bar)

Settling = from the first pressure until the pressure stays within +-10 % of 20 bar. IAE and
travel over the first 60 s. No recipe preload (the v0.4.0 add-on) in any of them.

{md_table(["Controller", "Viscosity factor", "Settling, s", "Peak, bar", "IAE, bar s", "Speed travel, rpm"], rows_start)}

## Late batch: eight batches, the second 115 s after the first, +-20 s mixer jitter (viscosity 1.0)

Feedback only (no hold, no feedforward: those are the v0.4.0 add-ons). From 100 s to 800 s.

{md_table(["Controller", "Worst peak, bar", "Outside +-10 %, % of time", "IAE, bar s", "Speed travel, rpm"], rows_late)}

## Robustness

Ms on the design model and on the simulator's true small-signal model at each viscosity
(drive lag 0.5 s), and with the drive lag doubled to 1.0 s (model error). The step columns
are the 4 bar step on the simulator with that slower drive.

{md_table(["Controller", "Ms design model", "Ms true 0.7", "Ms true 1.0", "Ms true 1.4", "Ms drive x2",
           "Step overshoot, drive x2, %", "Step settling, drive x2, s", "Noise to speed above ripple, rpm/bar"], rows_rob)}
"""
    (ROOT / "results" / "controllers.md").write_text(text, encoding="utf-8")
    with open(ROOT / "results" / "controllers.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["controller", "case", "metric", "value"])
        for n in NAMES:
            for case, d in R[n].items():
                for kk, v in (d.items() if isinstance(d, dict) else [("value", d)]):
                    w.writerow([n, case, kk, f"{v:.4g}"])
    (ROOT / "results" / "controllers.json").write_text(json.dumps(
        {"source": "results/controllers.md", "summary_columns": ["controller", "step_rise_s", "step_overshoot_pct",
                                                                  "step_settle_s", "step_iae", "startup_settle_s",
                                                                  "startup_peak_bar", "late_peak_bar", "late_outside_pct",
                                                                  "step_travel_rpm", "Ms_true"],
         "summary": rows_head, "results": R}, indent=1), encoding="utf-8")
    fig, ax = plt.subplots(2, 1, figsize=(8.0, 6.0), constrained_layout=True)
    for n in NAMES:
        st, su = traces[n]
        ax[0].plot(st.t - 5.0, st.P, color=COLORS[n], lw=1.8, label=n)
        i0 = int(np.argmax(su.P > 0.05))
        ax[1].plot(su.t - su.t[i0], su.P, color=COLORS[n], lw=1.8, label=n)
    ax[0].set_xlim(-2, 30)
    ax[0].set_ylabel("Pressure, bar")
    ax[0].set_title("Setpoint step 20 -> 24 bar (simulator, viscosity 1.0, assumed parameters)", loc="left", fontsize=10)
    ax[1].set_xlim(-5, 40)
    ax[1].axhspan(18, 22, color="#cccccc", alpha=0.35, lw=0, zorder=0)
    ax[1].set_ylabel("Pressure, bar")
    ax[1].set_xlabel("Time, s")
    ax[1].set_title("Start-up after the first batch drop (no recipe preload)", loc="left", fontsize=10)
    ax[0].legend(fontsize=8, frameon=False, loc="lower right")
    for x in ax:
        x.grid(color="#e6e6e6", lw=0.6)
        x.spines[["top", "right"]].set_visible(False)
    fig.savefig(ROOT / "docs" / "img" / "controllers.png", dpi=140)
    plt.close(fig)
    print("wrote results/controllers.md, .csv, .json and docs/img/controllers.png")


if __name__ == "__main__":
    main()
