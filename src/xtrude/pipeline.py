"""One command from a plant log to PLC parameters for a polynomial (RST) or matrix (GPC)
pressure controller, checked against the plant's PID.

    python -m xtrude.pipeline --log their_log.csv --method poly|gpc|both [--out pipeline_out]
                              [--batches 1,4,7] [--window 60] [--pid-kp 0.14 --pid-ti 3.5]
    python -m xtrude.pipeline --demo --method both      # synthetic log from the simulator

Steps:
1. Load the 1 s log (CSV with ; or , and decimal comma, or XLSX; columns Time, PressAct,
   PressSP, RevAct, CalAct, BatchNum; xtrude.logfit.read_log).
2. Clean and segment: one segment per BatchNum; find the hand-over (first PressAct > p_thr)
   and keep `window` s from there (the large speed move of the hand-over is the excitation;
   production stretches alone fail the excitation check).
3. ARX(1,2,nk) identification from these closed-loop data, no test signal; fit and the
   excitation check are reported (xtrude.polygpc.identify_arx).
4. Design: design model at 0.1 s, then the retuned PI, the RST and the GPC under the same
   margins and noise limit (xtrude.polygpc).
5. Simulate against the PID on the identified model: a 4 bar setpoint step and a 1 rpm
   load step, with the output range, the drive ramp and 0.1 bar measurement noise.
6. Export per recipe group: <out>/PressCtrlParams_<group>.scl (an SCL DATA_BLOCK with the
   coefficients for FB_PressureRST and FB_PressGPC), pipeline_<group>.png, design_<group>.json,
   and one <out>/report.md.

The model, not the plant, is simulated in step 5: on a real line these numbers are a
prediction. All parameters of the demo simulator are assumed.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from .control import RST, RSTRuntime, design_rst, margins
from .ident import TS, Model
from .logfit import PlantLog, analyse_segment, fit_log, read_log, segments
from .polygpc import (GPC, HR_ROLL, KU_MAX, MS_NOM, ArxFit, GPCRuntime, PIDCompactRuntime, design_gpc, design_model,
                      design_pid, design_poly, identify_arx, ku_hf, load_iae)

N_LO, N_HI, RAMP = 2.0, 30.0, 2.0  # rpm, rpm, rpm/s (assumed drive limits)


# ---------------------------------------------------------------- 1-3 load, segment, identify
def identify_from_log(log: PlantLog, *, batches: list[int] | None = None, window: float = 60.0,
                      p_thr: float = 3.0) -> tuple[ArxFit, list[int]]:
    """ARX on `window` s after each hand-over of the given batches (one recipe at a time:
    pooling recipes with different gains gives a model that fits none of them)."""
    data, used = [], []
    dt = float(np.median(np.diff(log.t)))
    for i0, i1 in segments(log["BatchNum"]):
        b = int(log["BatchNum"][i0])
        if batches and b not in batches:
            continue
        P, N = log["PressAct"][i0:i1], log["RevAct"][i0:i1]
        ok = np.isfinite(P) & np.isfinite(N)
        if ok.sum() < 20:
            continue
        r = analyse_segment(log, i0, i1, P_thr=p_thr)
        if r is None or not math.isfinite(r.t_handover):
            continue
        j0 = i0 + int(round(r.t_handover / dt))
        j1 = min(i1, j0 + int(round(window / dt)))
        if j1 - j0 >= 20:
            data.append((log["RevAct"][j0:j1], log["PressAct"][j0:j1]))
            used.append(b)
    if not data:
        raise SystemExit("no batch with a hand-over above the threshold: nothing to identify from")
    return identify_arx(data, dt=dt), used


# ---------------------------------------------------------------- 4 design
TRACK_RATIOS = (0.5, 0.75, 1.0, 1.5, 2.0)  # tracking speed relative to the regulation poles


def _track_score(c, m: Model) -> tuple[float, float]:
    ys, us = simulate_model(c, m, noise=0.0)
    s = sim_metrics(ys, us, 4.0)
    return s["iae"], s["overshoot"]


def design_all(fit: ArxFit, pid_kp: float, pid_ti: float) -> dict:
    """Feedback parts by the margin and noise rules (xtrude.polygpc); then the tracking part
    (reference model of the RST, reference trajectory of the GPC) by a 4 bar step simulated
    on the identified model under the drive ramp: lowest IAE with at most 5 % overshoot."""
    m = design_model(fit)
    Kp, Ti, tau_c = design_pid(m, fit)
    poly, pp = design_poly(m, wm_ratio=1.0)
    best = None
    for ratio in TRACK_RATIOS:
        c = design_rst(m, pp["w0"], zeta=pp["zeta"], aux=pp["aux"], wm=ratio * pp["w0"], zm=1.0, notch_hr=HR_ROLL)
        iae, ovs = _track_score(RSTRuntime(c, N_LO, N_HI, RAMP * TS), m)
        if ovs <= 5.0 and (best is None or iae < best[0]):
            best = (iae, c, ratio)
    if best is not None:
        poly, pp = best[1], pp | {"wm": best[2] * pp["w0"]}
    best = None
    for ratio in TRACK_RATIOS:
        try:
            g, gp_ = design_gpc(m, alpha_tc=1.0 / (ratio * pp["w0"]))
        except RuntimeError:
            continue
        iae, ovs = _track_score(GPCRuntime(g, N_LO, N_HI, RAMP * TS), m)
        key = (ovs > 5.0, iae)
        if best is None or key < best[0]:
            best = (key, g, gp_)
    gpc, gp = best[1], best[2]
    ctrls = {
        "PID (plant)": (PIDCompactRuntime(pid_kp, pid_ti, N_LO, N_HI).rst(), {"Kp": pid_kp, "Ti": pid_ti}),
        "PID retuned": (PIDCompactRuntime(Kp, Ti, N_LO, N_HI).rst(), {"Kp": Kp, "Ti": Ti, "tau_c": tau_c}),
        "Polynomial (RST)": (poly, pp),
        "GPC": (gpc.rst(), gp),
    }
    return {"model": m, "poly": poly, "gpc": gpc, "pid": (Kp, Ti), "ctrls": ctrls}


# ---------------------------------------------------------------- 5 simulate on the model
def _runtime(name: str, d: dict, pid_kp: float, pid_ti: float):
    if name == "PID (plant)":
        return PIDCompactRuntime(pid_kp, pid_ti, N_LO, N_HI)
    if name == "PID retuned":
        return PIDCompactRuntime(*d["pid"], N_LO, N_HI)
    if name == "Polynomial (RST)":
        return RSTRuntime(d["poly"], N_LO, N_HI, RAMP * TS)
    return GPCRuntime(d["gpc"], N_LO, N_HI, RAMP * TS)


def simulate_model(c, m: Model, *, r_step: float = 4.0, d_rpm: float = 0.0, n: int = 600, seed: int = 0,
                   noise: float = 0.1) -> tuple[np.ndarray, np.ndarray]:
    """Deviation model around 20 bar / 11 rpm: plant m, drive ramp, range, noise."""
    rng = np.random.default_rng(seed)
    y0, u0 = 20.0, 11.0
    na, nb = len(m.a) - 1, len(m.b) - 1
    yh, uh = np.zeros(na + 1), np.zeros(nb + 1)
    c.init(y0, y0, u0)
    us, ys = np.zeros(n), np.zeros(n)
    ramped = u0
    for k in range(n):
        y = y0 + yh[0]
        r = y0 + (r_step if k >= 10 else 0.0)
        u = c.step(r, y + rng.normal(0, noise))
        ramped += max(-RAMP * TS, min(RAMP * TS, u - ramped))
        uh = np.roll(uh, 1)
        uh[0] = ramped - u0 + (d_rpm if k >= 10 else 0.0)
        ynew = -float(np.dot(m.a[1:], yh[:na])) + float(np.dot(m.b, uh))
        yh = np.roll(yh, 1)
        yh[0] = ynew
        us[k], ys[k] = u, y0 + ynew
    return ys, us


def sim_metrics(y: np.ndarray, u: np.ndarray, r_step: float) -> dict:
    t = np.arange(len(y)) * TS
    s = t >= 1.0
    rel = (y[s] - 20.0) / r_step if r_step else None
    out = {"iae": float(np.sum(np.abs(y[s] - 20.0 - r_step)) * TS), "travel": float(np.sum(np.abs(np.diff(u[s]))))}
    if rel is not None:
        i10, i90 = int(np.argmax(rel >= 0.1)), int(np.argmax(rel >= 0.9))
        bad = np.abs(rel - 1) > 0.05
        last = int(np.max(np.nonzero(bad)[0])) + 1 if np.any(bad) else 0
        out |= {"rise": (i90 - i10) * TS, "overshoot": max(0.0, 100 * (rel.max() - 1)), "settle": min(last, len(rel) - 1) * TS}
    else:
        out |= {"peak_dev": float(np.max(np.abs(y[s] - 20.0)))}
    return out


# ---------------------------------------------------------------- 6 export
def _arr(name: str, vals, size: int) -> list[str]:
    v = list(vals)
    if len(v) > size:
        raise ValueError(f"{name}: {len(v)} coefficients, the FB holds {size}")
    return [f"   {name}[{i}] := {_real(x)};" for i, x in enumerate(v)]


def _real(x) -> str:
    """SCL Real literal: always with a decimal point or exponent (TIA reads 1 as Int)."""
    t = f"{float(x):.9g}"
    return t if any(ch in t for ch in ".eEn") else t + ".0"


def export_db(path: Path, poly: RST, gpc: GPC, fit: ArxFit, method: str) -> None:
    lines = [
        "// Written by python -m xtrude.pipeline. Coefficients for FB_PressureRST (polynomial) and",
        "// FB_PressGPC (matrix). Copied into the instance DBs by \"PressCtrl\" on the first call.",
        f"// Model: K = {fit.K:.4g} bar/rpm, tau = {fit.tau:.4g} s, theta = {fit.theta:.3g} s, "
        f"ARX fit {fit.fit_pct:.1f} %, excitation: {fit.note}.",
        'DATA_BLOCK "PressCtrlParams"',
        "{ S7_Optimized_Access := 'TRUE' }",
        "VERSION : 0.1",
        "NON_RETAIN",
        "   VAR",
        f"      Method : Int := {2 if method == 'gpc' else 1};   // 0 PID_Compact only, 1 polynomial, 2 GPC",
        "      nR : Int;", "      nS : Int;", "      nT : Int;", "      nAo : Int;",
        "      R : Array[0..7] of Real;", "      S : Array[0..7] of Real;", "      T : Array[0..7] of Real;",
        "      Ao : Array[0..7] of Real;", "      Bm : Array[0..2] of Real;", "      Am : Array[0..2] of Real;",
        "      nY : Int;", "      nU : Int;", "      Kr : Real;", "      Fa : Real;",
        "      GY : Array[0..7] of Real;", "      GU : Array[0..7] of Real;",
        "   END_VAR",
        "",
        "BEGIN",
        f"   nR := {len(poly.R) - 1};", f"   nS := {len(poly.S) - 1};", f"   nT := {len(poly.T) - 1};",
        f"   nAo := {len(poly.Ao) - 1};",
    ]
    for nm, v, sz in (("R", poly.R, 8), ("S", poly.S, 8), ("T", poly.T, 8), ("Ao", poly.Ao, 8),
                      ("Bm", poly.Bm, 3), ("Am", poly.Am, 3)):
        lines += _arr(nm, v, sz)
    lines += [f"   nY := {len(gpc.GY)};", f"   nU := {len(gpc.GU)};", f"   Kr := {_real(gpc.Kr)};", f"   Fa := {_real(gpc.fa)};"]
    lines += _arr("GY", gpc.GY, 8) + _arr("GU", gpc.GU, 8)
    lines += ["", "END_DATA_BLOCK", ""]
    path.write_text("\n".join(lines), encoding="utf-8")


def _fmt(x, d=2):
    return "n/a" if x is None or not np.isfinite(x) else f"{x:.{d}f}"


def run_group(log: PlantLog, log_name: str, out: Path, tag: str, *, method: str, batches: list[int] | None,
              window: float, pid_kp: float, pid_ti: float) -> dict:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fit, used = identify_from_log(log, batches=batches, window=window)
    d = design_all(fit, pid_kp, pid_ti)
    m = d["model"]
    names = ["PID (plant)", "PID retuned"] + (["Polynomial (RST)"] if method in ("poly", "both") else []) + (
        ["GPC"] if method in ("gpc", "both") else [])
    rows, traces = [], {}
    for nm in names:
        c, par = d["ctrls"][nm]
        ys, us = simulate_model(_runtime(nm, d, pid_kp, pid_ti), m)
        yl, ul = simulate_model(_runtime(nm, d, pid_kp, pid_ti), m, r_step=0.0, d_rpm=-1.0)
        s, ld = sim_metrics(ys, us, 4.0), sim_metrics(yl, ul, 0.0)
        mg = margins(c, m)
        traces[nm] = (ys, yl)
        rows.append({"controller": nm, "Ms": mg.Ms, "Ku_hf": ku_hf(c, m), "rise": s["rise"], "overshoot": s["overshoot"],
                     "settle": s["settle"], "iae_step": s["iae"], "load_peak": ld["peak_dev"], "iae_load": ld["iae"],
                     "travel_step": s["travel"], "load_iae_lin": load_iae(c, m)})
    export_db(out / f"PressCtrlParams_{tag}.scl", d["poly"], d["gpc"], fit, method if method != "both" else "poly")
    design = {"fit": fit.__dict__, "batches": used, "model": {"a": m.a.tolist(), "b": m.b.tolist()},
              "pid_retuned": {"Kp": d["pid"][0], "Ti": d["pid"][1]},
              "poly": {k: np.asarray(getattr(d["poly"], k)).tolist() for k in ("R", "S", "T", "Ao", "Bm", "Am")},
              "poly_par": d["ctrls"]["Polynomial (RST)"][1],
              "gpc": {"Kr": d["gpc"].Kr, "GY": d["gpc"].GY.tolist(), "GU": d["gpc"].GU.tolist(), "fa": d["gpc"].fa},
              "gpc_par": d["ctrls"]["GPC"][1], "rows": rows}
    (out / f"design_{tag}.json").write_text(json.dumps(design, indent=1, default=float), encoding="utf-8")
    t = np.arange(600) * TS
    fig, ax = plt.subplots(2, 1, figsize=(8, 5.4), sharex=True, constrained_layout=True)
    colors = {"PID (plant)": "#7a7a7a", "PID retuned": "#2a6fdb", "Polynomial (RST)": "#e07b00", "GPC": "#3a9e5a"}
    for nm, (ys, yl) in traces.items():
        ax[0].plot(t, ys, color=colors[nm], lw=1.6, label=nm)
        ax[1].plot(t, yl, color=colors[nm], lw=1.6, label=nm)
    ax[0].set_ylabel("Pressure, bar")
    ax[0].set_title(f"{tag}, identified model: 4 bar setpoint step", loc="left", fontsize=10)
    ax[1].set_ylabel("Pressure, bar")
    ax[1].set_title("Identified model: 1 rpm loss of feed (load step)", loc="left", fontsize=10)
    ax[1].set_xlabel("Time, s")
    ax[0].legend(fontsize=8, frameon=False, loc="lower right")
    for a in ax:
        a.grid(color="#e6e6e6", lw=0.6)
        a.spines[["top", "right"]].set_visible(False)
    fig.savefig(out / f"pipeline_{tag}.png", dpi=130)
    plt.close(fig)
    head = ["Controller", "Ms", "|KS| above ripple, rpm/bar", "Rise, s", "Overshoot, %", "Settling ±5 %, s",
            "IAE step, bar s", "Load: peak, bar", "Load: IAE, bar s", "Speed travel, step, rpm"]
    tab = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for r in rows:
        tab.append("| " + " | ".join([r["controller"], _fmt(r["Ms"]), _fmt(r["Ku_hf"]), _fmt(r["rise"], 1),
                                      _fmt(r["overshoot"], 1), _fmt(r["settle"], 1), _fmt(r["iae_step"], 1),
                                      _fmt(r["load_peak"]), _fmt(r["iae_load"], 1), _fmt(r["travel_step"], 1)]) + " |")
    pp, gp = d["ctrls"]["Polynomial (RST)"][1], d["ctrls"]["GPC"][1]
    rep = f"""## {tag}

Log: `{log_name}`, batches used: {", ".join(map(str, used))}, {window:.0f} s from each hand-over.

### Identification (ARX(1,2,nk) at {1.0:.0f} s, closed-loop data, no test signal)

| Gain K, bar/rpm | Time constant, s | Dead time, s | nk | One-step fit, % | Simulation fit, % | Samples | Std of speed steps, rpm | Regressor condition | Excitation |
|---|---|---|---|---|---|---|---|---|---|
| {fit.K:.3f} | {fit.tau:.2f} | {fit.theta:.2f} | {fit.nk} | {fit.fit_pct:.1f} | {fit.sim_fit_pct:.1f} | {fit.n} | {fit.du_std:.3f} | {fit.cond:.0f} | {fit.note} |

Design model at 0.1 s: the FOPDT above times the drive lag (0.5 s, assumed), ZOH.

### Designs (same constraints: Ms <= {MS_NOM} nominal, <= 2.0 with the gain x1.5 and /1.5, |KS| <= {KU_MAX} rpm/bar above the screw ripple)

- PID retuned (SIMC [C9]): Kp = {d['pid'][0]:.3f} rpm/bar, Ti = {d['pid'][1]:.2f} s.
- Polynomial (RST, Diophantine, integrator in S, Hr = (1 + q^-1)/2, observer anti-windup): w0 = {pp['w0']:.3f} rad/s, zeta = {pp['zeta']}, auxiliary poles {pp['aux']}; deg R/S/T = {len(d['poly'].R) - 1}/{len(d['poly'].S) - 1}/{len(d['poly'].T) - 1}.
- GPC (matrix form, CARIMA): N2 = {gp['N2']}, Nu = {gp['Nu']}, lambda = {gp['lam']:.3g}, measurement filter {gp['t_filt']:.1f} s, reference trajectory alpha = {gp['alpha']:.3f}; PLC law: {len(d['gpc'].GY)} + {len(d['gpc'].GU)} coefficients and Kr.

### Simulated on the identified model (drive ramp {RAMP} rpm/s, range {N_LO}-{N_HI} rpm, noise 0.1 bar)

{chr(10).join(tab)}

Files: `PressCtrlParams_{tag}.scl` (load into TIA with the FBs), `design_{tag}.json`, `pipeline_{tag}.png`.
"""
    return {"fit": fit, "design": d, "rows": rows, "text": rep, "batches": used}


def run(log_path: Path, out: Path, *, method: str = "both", batches: list[int] | None = None, group: str | None = None,
        window: float = 60.0, pid_kp: float = 0.14, pid_ti: float = 3.5, p_thr: float = 3.0) -> dict:
    """Groups: the given batches, else one group per recipe (Recipe column, or the clusters of
    xtrude.logfit.group_batches on gain, time constant and revolutions to the hand-over)."""
    out.mkdir(parents=True, exist_ok=True)
    log = read_log(log_path)
    if batches:
        groups = {"selected": batches}
    else:
        res = [r for r in fit_log(log, P_thr=p_thr) if r.startup]
        groups = {}
        for r in res:
            groups.setdefault(r.group, []).append(r.batch)
        if group:
            groups = {group: groups[group]}
    results, texts = {}, []
    for tag, bl in sorted(groups.items()):
        r = run_group(log, Path(log_path).name, out, tag, method=method, batches=bl, window=window,
                      pid_kp=pid_kp, pid_ti=pid_ti)
        results[tag] = r
        texts.append(r["text"])
    head = f"""# Pipeline report

`python -m xtrude.pipeline --log {Path(log_path).name} --method {method}`. One design per recipe
group ({len(groups)} groups). The simulations run on the identified model, not on the plant:
on the line they are a prediction, to be checked with a setpoint step. Parameters of the
drive (ramp {RAMP} rpm/s, lag 0.5 s, range {N_LO}-{N_HI} rpm) are assumed.

"""
    (out / "report.md").write_text(head + "\n".join(texts), encoding="utf-8")
    return results


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(prog="python -m xtrude.pipeline", description=__doc__.split("\n\n")[0])
    ap.add_argument("--log")
    ap.add_argument("--demo", action="store_true", help="make a synthetic 1 s log from the simulator first")
    ap.add_argument("--method", choices=("poly", "gpc", "both"), default="both")
    ap.add_argument("--out", default="pipeline_out")
    ap.add_argument("--batches", default="", help="comma list of BatchNum values (one recipe); default: every recipe group")
    ap.add_argument("--group", default=None, help="only this recipe group (G1, G2, ... or a Recipe value)")
    ap.add_argument("--window", type=float, default=60.0)
    ap.add_argument("--pid-kp", type=float, default=0.14, help="the plant PID's gain, rpm/bar")
    ap.add_argument("--pid-ti", type=float, default=3.5, help="the plant PID's integral time, s")
    a = ap.parse_args(argv)
    out = Path(a.out)
    log = a.log
    if a.demo:
        from .demo_log import make_demo_log
        from .tsrd import TsrdParams

        out.mkdir(parents=True, exist_ok=True)
        log = out / "demo_log.csv"
        make_demo_log(log, TsrdParams())
    if not log:
        ap.error("--log or --demo")
    batches = [int(x) for x in a.batches.split(",") if x.strip()] or None
    res = run(Path(log), out, method=a.method, batches=batches, group=a.group, window=a.window, pid_kp=a.pid_kp,
              pid_ti=a.pid_ti)
    print(out / "report.md")
    for tag in res:
        for f in (f"PressCtrlParams_{tag}.scl", f"pipeline_{tag}.png", f"design_{tag}.json"):
            print(out / f)


if __name__ == "__main__":
    main()
