"""Send us a log export, get tuning back: fit recipe values and a PI from a 1 s plant log.

    python scripts/fit_from_logs.py LOG.csv|LOG.xlsx [--out results/logfit] [--p-thr 3]
                                    [--tau-c 2] [--n-max 30]
    python scripts/fit_from_logs.py --demo     # synthetic log from the simulator, with errors

The log needs the columns of the source thesis [T1]: Time, PressAct, PressSP, RevAct,
CalAct, BatchNum (a Recipe column is optional). Output: <out>_batches.csv,
<out>_recipes.csv, <out>.md and <out>.png. See src/xtrude/logfit.py for the method.

Demo: 8 start-ups of the batch-fed roller-die unit (src/xtrude/tsrd.py) with the plain PI
of the machine, three viscosity factors, logged at 1 s in the Czech Excel format (`;`,
decimal comma, hh:mm:ss). The fit runs on that file only. The truth comes from the
simulator: a +0.3 rpm step at the 20 bar running point for gain and time constant, the
speed that holds 20 bar with a full hopper, and the revolutions to the hand-over counted
at 0.1 s. Every parameter of the simulator is assumed.
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from xtrude.control import PIDRuntime  # noqa: E402
from xtrude.ident import TS  # noqa: E402
from xtrude.logfit import (as_dicts, fit_fopdt, fit_log, read_log, recipe_table, segments,  # noqa: E402
                           write_log)
from xtrude.tsrd import RPM, Tsrd, TsrdParams  # noqa: E402
from xtrude.tsrd_sim import KP_ROBUST, TI_ROBUST, StartupConfig, batch_plan, run, u_roll_for  # noqa: E402

P_SP = 20.0
DEMO_KAPPAS = [1.0, 0.7, 1.4, 1.0, 0.7, 1.4, 1.0, 1.4]  # one start-up per BatchNum
SEG_LEN = 240.0  # s of log per batch: start-up from empty plus three mixer drops


def _fmt(x, d=2):
    return "n/a" if x is None or not np.isfinite(x) else f"{x:.{d}f}"


def md_table(header, rows) -> str:
    out = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


# ------------------------------------------------------------------ truth from the simulator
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


# ------------------------------------------------------------------ demo log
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


# ------------------------------------------------------------------ report
def write_outputs(out: Path, res, rows, *, tau_c: float, n_max: float, log=None, truth=None, dyn=None) -> str:
    out.parent.mkdir(parents=True, exist_ok=True)
    for name, data in ((f"{out.name}_batches.csv", as_dicts(res)), (f"{out.name}_recipes.csv", as_dicts(rows))):
        with open(out.parent / name, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(data[0].keys()))
            w.writeheader()
            w.writerows(data)
    tb = md_table(["Batch", "Group", "Start-up", "Hand-over, s", "Gain, bar/rpm", "Time constant, s",
                   "Dead time, s", "Fit, %", "Steady speed, rpm", "Revolutions to hand-over"],
                  [[r.batch, r.group, "yes" if r.startup else "no", _fmt(r.t_handover, 0), _fmt(r.K), _fmt(r.tau, 1),
                    _fmt(r.theta, 1), _fmt(r.fit_pct, 0), _fmt(r.n_ss), _fmt(r.rev_full, 1)] for r in res])
    tr = md_table(["Group", "Batches", "Gain, bar/rpm", "Time constant, s", "Dead time, s", "Steady speed, rpm",
                   "Revolutions to hand-over", "Worst fit, %", "PI Kp, rpm/bar", "PI Kp, %/bar", "PI Ti, s"],
                  [[r.group, ", ".join(map(str, r.batches)), _fmt(r.K), _fmt(r.tau, 1), _fmt(r.theta, 1), _fmt(r.n_ss),
                    _fmt(r.rev_full, 1), _fmt(r.fit_pct_min, 0), _fmt(r.Kp, 3), _fmt(r.Kp_pct, 2), _fmt(r.Ti, 1)]
                   for r in rows])
    text = f"""## Per batch

{tb}

## Per recipe group, with the suggested PI

PI by the SIMC rule [C9]: Kp = tau / (K (tau_c + theta)), Ti = min(tau, 4 (tau_c + theta)),
with the closed-loop time tau_c = {tau_c:g} s (chosen for a 1 s log and the drive ramp). For
PID_Compact the gain is also given in % per bar with 100 % = {n_max:g} rpm [assumed scaling].
Medians over the batches of a group.

{tr}
"""
    fig_rows = 3 if truth is not None else 2
    fig, ax = plt.subplots(fig_rows, 1, figsize=(8.0, 2.6 * fig_rows), constrained_layout=True)
    # first batch with a start-up: log and fit
    r0 = next(r for r in res if r.startup)
    a, b = segments(log["BatchNum"])[[r.batch for r in res].index(r0.batch)]
    t = log.t[a:b] - log.t[a]
    P, N = log["PressAct"][a:b], log["RevAct"][a:b]
    sw = (t >= r0.t_handover) & (t <= r0.t_handover + 20.0)
    m = fit_fopdt(t[sw], N[sw], P[sw])
    ax[0].plot(t, P, color="#2a6fdb", lw=1.4, label="PressAct, log at 1 s")
    ax[0].plot(t[sw], m.yhat, color="#e07b00", lw=2.0, ls="--", label=f"fitted model, {m.fit_pct:.0f} % fit")
    ax[0].axvline(r0.t_handover, color="#888", lw=1)
    ax[0].set_ylabel("Pressure, bar")
    ax[0].set_title(f"Batch {r0.batch}: start-up, hand-over at {r0.t_handover:.0f} s, model fitted on the 20 s after it",
                    fontsize=9, loc="left")
    ax[0].legend(fontsize=8, frameon=False)
    ax[1].plot(t, N, color="#2a6fdb", lw=1.4, label="RevAct")
    ax[1].axvline(r0.t_handover, color="#888", lw=1)
    ax[1].set_ylabel("Screw speed, rpm")
    ax[1].set_xlabel("Time from the start of the batch, s")
    for x in ax[:2]:
        x.set_xlim(0, min(t[-1], r0.t_handover + 120))
        x.grid(alpha=0.25)
    if truth is not None:
        labels, errs = ["gain", "time constant", "steady speed", "revolutions"], []
        for r in rows:
            k = dyn[r.group]
            errs.append([100 * (r.K / k["K"] - 1), 100 * (r.tau / k["tau"] - 1), 100 * (r.n_ss / k["n_ss"] - 1),
                         100 * (r.rev_full / k["rev_full"] - 1)])
        errs = np.array(errs)
        x = np.arange(len(labels))
        colors = ["#2a6fdb", "#e07b00", "#3a9e5a"]
        w = 0.8 / len(rows)
        for j, r in enumerate(rows):
            ax[2].bar(x + (j - (len(rows) - 1) / 2) * w, errs[j], w * 0.9, color=colors[j % 3],
                      label=f"{r.group} (viscosity factor {dyn[r.group]['kappa']:.1f})")
        ax[2].axhline(0, color="#444", lw=0.8)
        ax[2].set_xticks(x, labels)
        ax[2].set_ylabel("Error against the simulator, %")
        ax[2].legend(fontsize=8, frameon=False)
        ax[2].grid(axis="y", alpha=0.25)
    fig.savefig(out.parent / f"{out.name}.png", dpi=130)
    plt.close(fig)
    return text


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("log", nargs="?")
    ap.add_argument("--demo", action="store_true")
    ap.add_argument("--out", default=None)
    ap.add_argument("--p-thr", type=float, default=3.0)
    ap.add_argument("--tau-c", type=float, default=2.0)
    ap.add_argument("--n-max", type=float, default=30.0)
    a = ap.parse_args()
    if not a.demo and not a.log:
        ap.error("give a log file or --demo")
    p = TsrdParams()
    truth = dyn = None
    if a.demo:
        src = ROOT / "results" / "logfit_demo_log.csv"
        truth = make_demo_log(src, p)
        out = Path(a.out) if a.out else ROOT / "results" / "logfit"
    else:
        src = Path(a.log)
        out = Path(a.out) if a.out else src.with_suffix("")
    log = read_log(src)
    res = fit_log(log, P_thr=a.p_thr)
    rows = recipe_table(res, tau_c=a.tau_c, n_max=a.n_max)
    body = ""
    if truth is not None:
        kap = {t["batch"]: t["kappa"] for t in truth}
        dyn = {}
        for r in rows:
            ks = {kap[b] for b in r.batches}
            k = ks.pop() if len(ks) == 1 else float("nan")
            d = true_dynamics(k, p) if np.isfinite(k) else {"K": np.nan, "tau": np.nan, "n_ss": np.nan}
            d["kappa"] = k
            d["rev_full"] = float(np.mean([t["rev_full"] for t in truth if t["batch"] in r.batches]))
            dyn[r.group] = d
        ref = next(r for r in rows if dyn[r.group]["kappa"] == 1.0)
        errs = []
        for r in rows:
            d = dyn[r.group]
            rel_fit, rel_true = r.K / ref.K, d["K"] / dyn[ref.group]["K"]
            errs.append([r.group, f"{d['kappa']:.1f}", ", ".join(map(str, r.batches)),
                         f"{r.K:.2f} / {d['K']:.2f} ({100 * (r.K / d['K'] - 1):+.0f} %)",
                         f"{rel_fit:.2f} / {rel_true:.2f} ({100 * (rel_fit / rel_true - 1):+.0f} %)",
                         f"{r.tau:.1f} / {d['tau']:.1f} ({100 * (r.tau / d['tau'] - 1):+.0f} %)",
                         f"{r.n_ss:.2f} / {d['n_ss']:.2f} ({100 * (r.n_ss / d['n_ss'] - 1):+.1f} %)",
                         f"{r.rev_full:.1f} / {d['rev_full']:.1f} ({r.rev_full - d['rev_full']:+.2f} rev)"])
        grouping_ok = all(len({kap[b] for b in r.batches}) == 1 for r in rows) and len(rows) == 3
        body = f"""## Recovery against the simulator

The fit saw only the CSV file. "Fitted / true (error)". Gain and time constant: true values
from a +0.3 rpm step at the 20 bar running point of the simulator (small signal). Relative
gain: gain of the group divided by the gain of the viscosity-factor-1.0 group, which is
what gain scheduling uses. Steady speed: the speed that holds 20 bar with a full hopper.
Revolutions: counted at 0.1 s in the simulator to the first reading above {a.p_thr:g} bar.
Grouping on gain, time constant and revolution count (no Recipe column) {"put every batch with its own viscosity factor" if grouping_ok else "MIXED viscosity factors in a group"}.

{md_table(["Group", "Viscosity factor", "Batches", "Gain, bar/rpm", "Relative gain", "Time constant, s",
           "Steady speed, rpm", "Revolutions to hand-over"], errs)}

Reading it: the steady speed and the revolution count, which the start-up strategy needs,
come out of a plain production log within a few per cent. The gain from the hand-over reads
high: the hand-over is a large-signal transient (3 to about 26 bar) and the plant there is
not the small-signal plant at the setpoint. A gain that reads high gives a smaller PI gain,
the safe direction. The fit is not corrected by the simulator's bias, which would only be
true for this simulator.
"""
    text = write_outputs(out, res, rows, tau_c=a.tau_c, n_max=a.n_max, log=log, truth=truth, dyn=dyn)
    head = f"# Tuning from a log export\n\nWritten by `scripts/fit_from_logs.py{' --demo' if a.demo else ''}`. Input: `{src.name}`"
    if a.demo:
        head += (f" (8 start-ups, viscosity factors {sorted(set(DEMO_KAPPAS))}, {SEG_LEN:.0f} s each, the PI of the "
                 f"machine Kp = {KP_ROBUST} rpm/bar, Ti = {TI_ROBUST} s, no test signal). Simulation only: every "
                 "parameter of the simulator is assumed.")
    (out.parent / f"{out.name}.md").write_text(head + "\n\n" + body + "\n" + text, encoding="utf-8")
    print(f"wrote {out}.md, {out}_batches.csv, {out}_recipes.csv, {out}.png")


if __name__ == "__main__":
    main()
