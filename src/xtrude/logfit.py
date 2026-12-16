"""Tuning from a plant log export, with no test signal.

Input: the 1 s log a line PLC already records, with the column names of the source thesis
[T1]: Time, PressAct (bar), PressSP (bar), RevAct (screw speed, rpm), CalAct (controller
output, rpm) and BatchNum. A Recipe column is used when present. CSV with `;` or `,`
separators and a decimal comma, or XLSX (needs openpyxl).

What it does, per BatchNum segment:
1. finds the start-up (pressure from below 1 bar) and the hand-over (first reading above
   the threshold, 3 bar by default);
2. fits a first-order-plus-dead-time model PressAct <- RevAct on the closed-loop data from
   the hand-over on (output error, input linearly interpolated between the 1 s samples);
3. learns the recipe values the start-up strategy needs: steady speed at the setpoint and
   screw revolutions from the start of filling to the hand-over.
Batches are grouped by recipe (column, or clusters of the fitted gain), and a PI is
suggested per recipe by the SIMC rule [C9] with a stated closed-loop time.

Closed-loop data without a test signal: the fit uses the first 20 s after the hand-over,
where the controller moves the speed by about 4 rpm. Later operating data are dominated by
unmeasured disturbances (fill and viscosity of the next batch) and give no gain information
(a 60 s window halved the gain on the simulator, even without noise). The hand-over is a
large-signal transient, so the fitted gain is that of the transient, not the small-signal
gain at the setpoint: on the simulator it reads about 30 % high (results/logfit.md). A high
gain gives a smaller SIMC gain, the safe direction. `fit_pct` reports the fit per batch.
"""

from __future__ import annotations

import csv
import io
import math
import re
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

REQUIRED = ("Time", "PressAct", "PressSP", "RevAct", "CalAct", "BatchNum")


# ------------------------------------------------------------------ reading
@dataclass
class PlantLog:
    t: np.ndarray  # s from the first sample
    cols: dict[str, np.ndarray]
    recipe: list[str] | None = None

    def __getitem__(self, k: str) -> np.ndarray:
        return self.cols[k]


def _num(s: str) -> float:
    s = str(s).strip().replace(" ", "").replace(" ", "")
    if s == "":
        return float("nan")
    if "," in s and "." not in s:
        s = s.replace(",", ".")
    elif "," in s and "." in s:  # 1.234,5 or 1,234.5
        s = s.replace(".", "").replace(",", ".") if s.rfind(",") > s.rfind(".") else s.replace(",", "")
    return float(s)


_TIME_RE = re.compile(r"(?:(\d{4})[-./](\d{1,2})[-./](\d{1,2})|(\d{1,2})\.\s?(\d{1,2})\.\s?(\d{4}))?[ T]*"
                      r"(\d{1,2}):(\d{2})(?::(\d{2})(?:[.,](\d+))?)?")


def _time_seconds(vals: list) -> np.ndarray:
    """Seconds since the first sample from numbers, 'hh:mm:ss' or dates with times."""
    try:
        x = np.array([_num(v) for v in vals], dtype=float)
        if np.all(np.isfinite(x)):
            return x - x[0]
    except ValueError:
        pass
    out, day, last_raw = [], 0, None
    for v in vals:
        if hasattr(v, "timestamp"):  # datetime from openpyxl
            out.append(v.timestamp())
            continue
        m = _TIME_RE.search(str(v))
        if not m:
            raise ValueError(f"cannot read time {v!r}")
        hh, mm, ss = int(m.group(7)), int(m.group(8)), int(m.group(9) or 0)
        raw = hh * 3600 + mm * 60 + ss + (float("0." + m.group(10)) if m.group(10) else 0.0)
        if m.group(1) or m.group(6):  # the date is in the cell
            y, mo, d = (m.group(1), m.group(2), m.group(3)) if m.group(1) else (m.group(6), m.group(5), m.group(4))
            out.append(raw + 86400 * _days(int(y), int(mo), int(d)))
            continue
        if last_raw is not None and raw < last_raw - 43200:  # time of day only: midnight passed
            day += 1
        last_raw = raw
        out.append(raw + 86400 * day)
    x = np.asarray(out, dtype=float)
    return x - x[0]


def _days(y: int, m: int, d: int) -> int:
    import datetime as _dt
    return (_dt.date(y, m, d) - _dt.date(2000, 1, 1)).days


def read_log(path: str | Path) -> PlantLog:
    path = Path(path)
    if path.suffix.lower() in (".xlsx", ".xlsm"):
        try:
            import openpyxl
        except ImportError as e:  # pragma: no cover
            raise ImportError("reading .xlsx needs openpyxl: pip install openpyxl") from e
        ws = openpyxl.load_workbook(path, read_only=True, data_only=True).active
        rows = [list(r) for r in ws.iter_rows(values_only=True)]
    else:
        text = path.read_text(encoding="utf-8-sig", errors="replace")
        head = text.splitlines()[0]
        sep = ";" if head.count(";") >= head.count(",") and ";" in head else ("\t" if "\t" in head else ",")
        rows = [r for r in csv.reader(io.StringIO(text), delimiter=sep) if any(c.strip() for c in r)]
    header = [str(h).strip() for h in rows[0]]
    idx = {h.lower(): i for i, h in enumerate(header)}
    missing = [c for c in REQUIRED if c.lower() not in idx]
    if missing:
        raise ValueError(f"missing columns {missing}; found {header}")
    body = rows[1:]
    t = _time_seconds([r[idx["time"]] for r in body])
    cols = {c: np.array([_num(r[idx[c.lower()]]) for r in body]) for c in REQUIRED if c != "Time"}
    recipe = [str(r[idx["recipe"]]).strip() for r in body] if "recipe" in idx else None
    return PlantLog(t, cols, recipe)


def write_log(path: str | Path, t, cols: dict, *, czech: bool = True) -> None:
    """Write a log as a Czech-locale Excel CSV export would: `;` and a decimal comma."""
    sep = ";" if czech else ","
    names = ["Time"] + [c for c in REQUIRED if c != "Time"] + [c for c in cols if c not in REQUIRED]
    with open(path, "w", newline="", encoding="utf-8") as f:
        f.write(sep.join(names) + "\n")
        for k in range(len(t)):
            s = int(round(t[k]))
            row = [f"{s // 3600:02d}:{s // 60 % 60:02d}:{s % 60:02d}"]
            for c in names[1:]:
                v = cols[c][k]
                cell = str(v) if isinstance(v, str) else (f"{int(v)}" if c == "BatchNum" else f"{v:.2f}")
                row.append(cell.replace(".", ",") if czech and not isinstance(v, str) else cell)
            f.write(sep.join(row) + "\n")


# ------------------------------------------------------------------ model fit
@dataclass
class Fopdt:
    K: float  # bar per rpm
    tau: float  # s
    theta: float  # s
    fit_pct: float  # 100 (1 - |y - yhat| / |y - mean y|)
    yhat: np.ndarray = field(repr=False, default_factory=lambda: np.zeros(0))


def _fopdt_response(t: np.ndarray, u: np.ndarray, tau: float, theta: float, dt: float = 0.05):
    """Unit-gain first-order lag of u(t - theta) at the sample times, starting at rest at u[0]
    (equilibrium), plus the free decay exp(-t/tau) of an initial state that is fitted."""
    tf = np.arange(t[0], t[-1] + dt / 2, dt)
    uf = np.interp(tf - theta, t, u, left=u[0])
    a = math.exp(-dt / tau)
    x = np.empty_like(uf)
    x[0] = uf[0]
    for k in range(1, len(uf)):
        x[k] = a * x[k - 1] + (1 - a) * uf[k - 1]
    return np.interp(t, tf, x), np.exp(-(t - t[0]) / tau)


def fit_fopdt(t, u, y, *, thetas=None, taus=None) -> Fopdt:
    """Output-error FOPDT fit: grid over (theta, tau), linear least squares for gain, offset
    and the initial state. Robust and cheap for 15-200 samples."""
    t, u, y = (np.asarray(v, float) for v in (t, u, y))
    thetas = np.arange(0.0, 3.01, 0.1) if thetas is None else thetas
    taus = np.geomspace(0.3, 30.0, 70) if taus is None else taus
    best = None
    ss_tot = float(np.sum((y - y.mean()) ** 2)) or 1.0
    for th in thetas:
        for ta in taus:
            x, dec = _fopdt_response(t, u, ta, th)
            A = np.column_stack([x, np.ones_like(x), dec])
            c, *_ = np.linalg.lstsq(A, y, rcond=None)
            r = float(np.sum((A @ c - y) ** 2))
            if best is None or r < best[0]:
                best = (r, th, ta, c, A @ c)
    r, th, ta, c, yh = best
    return Fopdt(K=float(c[0]), tau=float(ta), theta=float(th),
                 fit_pct=float(100 * (1 - math.sqrt(r / ss_tot))), yhat=yh)


# ------------------------------------------------------------------ per batch
@dataclass
class BatchResult:
    batch: int
    recipe: str | None
    t0: float  # segment start, s
    startup: bool
    t_handover: float  # s from segment start (nan if no start-up)
    K: float
    tau: float
    theta: float
    fit_pct: float
    n_ss: float  # steady speed at the setpoint, rpm
    rev_full: float  # revolutions from the start of filling to the hand-over (nan if none)
    group: str = ""


def segments(batch: np.ndarray) -> list[tuple[int, int]]:
    """Contiguous runs of one BatchNum value, as (start, stop) indices."""
    edges = np.nonzero(np.diff(batch) != 0)[0] + 1
    starts = np.concatenate([[0], edges])
    stops = np.concatenate([edges, [len(batch)]])
    return [(int(a), int(b)) for a, b in zip(starts, stops)]


def analyse_segment(log: PlantLog, i0: int, i1: int, *, P_thr: float = 3.0, window: float = 20.0,
                    ss_from: float = 40.0, ss_to: float = 80.0, band: float = 0.10) -> BatchResult | None:
    t = log.t[i0:i1] - log.t[i0]
    P, SP, N, C = (log[c][i0:i1] for c in ("PressAct", "PressSP", "RevAct", "CalAct"))
    recipe = log.recipe[i0] if log.recipe else None
    batch = int(log["BatchNum"][i0])
    above = np.nonzero(P > P_thr)[0]
    if len(above) == 0:
        return None
    ih = int(above[0])
    startup = bool(np.min(P[: ih + 1]) < 1.0 and ih > 0)
    # start of filling: first sample where the controller output leaves its idle value
    if startup:
        idle = C[0]
        moved = np.nonzero(C[: ih + 1] > idle + 1.0)[0]
        i_fill = int(moved[0]) if len(moved) else 0
        # revolutions: trapezoid on the 1 s samples; the step to the fill speed happened
        # somewhere in the sample before i_fill, counted as half
        seg = slice(max(i_fill - 1, 0), ih + 1)
        rev_full = float(np.trapezoid(N[seg], t[seg]) / 60.0) if hasattr(np, "trapezoid") \
            else float(np.trapz(N[seg], t[seg]) / 60.0)
    else:
        rev_full = float("nan")
    sw = (t >= t[ih]) & (t <= t[ih] + window)
    if np.count_nonzero(sw) < 15:
        return None
    m = fit_fopdt(t[sw], N[sw], P[sw])
    sp = float(np.median(SP[sw]))
    ss = (t >= t[ih] + ss_from) & (t <= t[ih] + ss_to) & (np.abs(P - sp) < band * sp)
    if not np.any(ss):
        ss = (t >= t[ih]) & (np.abs(P - sp) < band * sp)
    n_ss = float(np.mean(N[ss])) if np.any(ss) else float("nan")
    return BatchResult(batch, recipe, float(log.t[i0]), startup, float(t[ih]) if startup else float("nan"),
                       m.K, m.tau, m.theta, m.fit_pct, n_ss, rev_full)


# Repeatability of each feature between batches of one recipe (relative), used as its scale
# in the grouping distance: the gain from a hand-over scatters by 10-20 %, the time constant
# less, and the revolution count to the hand-over is a volumetric count that repeats to
# about 1 % (demo: results/logfit.md).
GROUP_SCALES = {"K": 0.15, "tau": 0.20, "rev_full": 0.03}


def group_batches(res: list[BatchResult], threshold: float = 1.5) -> None:
    """Recipe column if there is one. Otherwise single-linkage clusters of
    (ln K, ln tau, ln rev_full), each divided by its scale in GROUP_SCALES, joined while the
    distance is below `threshold`. Batches without a start-up have no revolution count and
    are compared on gain and time constant only. Groups are named G1, G2, ... by gain."""
    if all(r.recipe for r in res):
        for r in res:
            r.group = str(r.recipe)
        return

    def dist(a: BatchResult, b: BatchResult) -> float:
        s = 0.0
        for k, sc in GROUP_SCALES.items():
            va, vb = getattr(a, k), getattr(b, k)
            if math.isfinite(va) and math.isfinite(vb) and va > 0 and vb > 0:
                s += (math.log(va / vb) / sc) ** 2
        return math.sqrt(s)

    label = list(range(len(res)))
    for i in range(len(res)):
        for j in range(i + 1, len(res)):
            if dist(res[i], res[j]) < threshold and label[i] != label[j]:
                old, new = label[j], label[i]
                label = [new if x == old else x for x in label]
    groups = sorted(set(label), key=lambda g: np.median([r.K for r, x in zip(res, label) if x == g]))
    for r, x in zip(res, label):
        r.group = f"G{groups.index(x) + 1}"


@dataclass
class RecipeRow:
    group: str
    batches: list[int]
    K: float
    tau: float
    theta: float
    n_ss: float
    rev_full: float
    fit_pct_min: float
    Kp: float  # rpm per bar
    Ti: float  # s
    Kp_pct: float  # % per bar for PID_Compact with 100 % = N_max


def simc_pi(K: float, tau: float, theta: float, tau_c: float) -> tuple[float, float]:
    """SIMC PI [C9]: Kc = tau / (K (tau_c + theta)), Ti = min(tau, 4 (tau_c + theta))."""
    return tau / (K * (tau_c + theta)), min(tau, 4.0 * (tau_c + theta))


def recipe_table(res: list[BatchResult], *, tau_c: float = 2.0, n_max: float = 30.0) -> list[RecipeRow]:
    rows = []
    for g in sorted({r.group for r in res}, key=lambda s: np.median([r.K for r in res if r.group == s])):
        rs = [r for r in res if r.group == g]
        K = float(np.median([r.K for r in rs]))
        tau = float(np.median([r.tau for r in rs]))
        th = float(np.median([r.theta for r in rs]))
        kp, ti = simc_pi(K, tau, th, tau_c)
        rf = [r.rev_full for r in rs if math.isfinite(r.rev_full)]
        rows.append(RecipeRow(g, [r.batch for r in rs], K, tau, th, float(np.nanmedian([r.n_ss for r in rs])),
                              float(np.median(rf)) if rf else float("nan"), float(min(r.fit_pct for r in rs)),
                              kp, ti, kp * 100.0 / n_max))
    return rows


def fit_log(log: PlantLog, **kw) -> list[BatchResult]:
    out = []
    for a, b in segments(log["BatchNum"]):
        r = analyse_segment(log, a, b, **kw)
        if r is not None:
            out.append(r)
    group_batches(out)
    return out


def as_dicts(rows) -> list[dict]:
    return [{k: v for k, v in asdict(r).items()} for r in rows]
