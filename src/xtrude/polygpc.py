"""Polynomial (RST) and matrix (GPC) pressure control for the batch-fed roller-die unit,
designed from a routine 1 s plant log, against a PID_Compact-like baseline.

Chain (docs/METHODOLOGY.md has the equations):
1. `identify_arx`: ARX(1,2,nk) on RevAct -> PressAct at the log's 1 s sample time, from
   closed-loop operating data (no test signal). Converted exactly to a first-order model
   with dead time (FOPDT) under a zero-order-hold assumption.
2. `design_model`: FOPDT x drive lag (assumed: the log holds the actual speed, the
   controller writes the speed setpoint), discretised with ZOH at the PLC cycle TS = 0.1 s.
3. `design_poly`: RST pole placement through the Diophantine equation (xtrude.control.design_rst,
   integrator in S, observer anti-windup [AW] Sec. 9.4), the fastest dominant poles that keep
   the modulus margin on the nominal and on a gain x1.5 model.
4. `design_gpc`: GPC [CMT] in matrix form on the CARIMA model A Δy = B Δu. The first row of
   (G'G + λI)^-1 G' is folded offline with the free-response matrices into three short
   coefficient vectors, so the PLC does one dot product per call (`GPCRuntime`).
5. `PIDCompactRuntime`: ideal PI with output limits and conditional-integration
   anti-windup, the behaviour of the plant's PID_Compact as modelled here.

[CMT] D. W. Clarke, C. Mohtadi, P. S. Tuffs, "Generalized predictive control. Part I. The
      basic algorithm", Automatica 23(2), 1987, 137-148.
[AW]  Astrom, Wittenmark, Computer-Controlled Systems, 3rd ed., Ch. 5 and Sec. 9.4.
[C9]  Skogestad, "Simple analytic rules for model reduction and PID controller tuning", 2003.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.signal import cont2discrete

from .control import RST, W as W_GRID, design_rst, load_response, margins, peval, pid_as_rst, pmul
from .ident import TS, Model

TAU_DRIVE = 0.5  # s, speed-loop lag of the drive (assumed; read it from the drive on site)


# ---------------------------------------------------------------- identification (1 s log)
@dataclass
class ArxFit:
    nk: int
    a: float  # y(k) = -a y(k-1) + b1 u(k-nk) + b2 u(k-nk-1) + c
    b1: float
    b2: float
    c: float
    K: float  # bar/rpm
    tau: float  # s
    theta: float  # s
    fit_pct: float  # one-step-ahead fit
    sim_fit_pct: float  # simulation fit on the same data
    n: int  # samples used
    du_std: float  # rpm, std of the speed increments (excitation)
    cond: float  # condition number of the regressor matrix
    excitation_ok: bool
    note: str


def identify_arx(segments: list[tuple[np.ndarray, np.ndarray]], dt: float = 1.0,
                 nks: tuple[int, ...] = (1, 2, 3)) -> ArxFit:
    """ARX(1,2,nk) over several closed-loop segments (u = RevAct rpm, y = PressAct bar).

    Least squares on stacked rows; each segment keeps its own offset (the running point
    differs per batch). nk is chosen by the lowest residual. Excitation check: the speed
    must move (std of Δu >= 0.05 rpm) and the regressors must not be collinear (cond < 1e4).
    """
    best = None
    for nk in nks:
        rows, rhs, groups = [], [], []
        for g, (u, y) in enumerate(segments):
            for k in range(nk + 1, len(y)):
                rows.append([-y[k - 1], u[k - nk], u[k - nk - 1]])
                rhs.append(y[k])
                groups.append(g)
        X = np.array(rows)
        G = np.zeros((len(rows), len(segments)))
        G[np.arange(len(rows)), groups] = 1.0
        Xf = np.hstack([X, G])
        th, *_ = np.linalg.lstsq(Xf, np.array(rhs), rcond=None)
        res = np.array(rhs) - Xf @ th
        if best is None or res @ res < best[0]:
            best = (float(res @ res), nk, th, Xf, np.array(rhs))
    _, nk, th, Xf, Y = best
    a, b1, b2 = th[:3]
    phi = min(max(-a, 1e-6), 0.999999)
    tau = -dt / math.log(phi)
    K = (b1 + b2) / (1.0 - phi)
    # fractional delay from the split of b1 and b2 (ZOH of a first-order lag with delay)
    r = 1.0 - b1 / K if K != 0 else 1.0
    f = 1.0 + tau * math.log(r) / dt if 0.0 < r < 1.0 else 0.0
    f = min(max(f, 0.0), 0.999)
    theta = (nk - 1 + f) * dt
    yhat = Xf @ th
    fit = 100 * (1 - np.linalg.norm(Y - yhat) / np.linalg.norm(Y - Y.mean()))
    # simulation fit: run the model on the measured speed
    sims, meas = [], []
    for g, (u, y) in enumerate(segments):
        ys = np.array(y, dtype=float)
        for k in range(nk + 1, len(y)):
            ys[k] = -a * ys[k - 1] + b1 * u[k - nk] + b2 * u[k - nk - 1] + th[3 + g]
        sims.append(ys[nk + 1:])
        meas.append(np.asarray(y)[nk + 1:])
    s, m = np.concatenate(sims), np.concatenate(meas)
    sim_fit = 100 * (1 - np.linalg.norm(m - s) / np.linalg.norm(m - m.mean()))
    du = np.concatenate([np.diff(u) for u, _ in segments])
    cond = float(np.linalg.cond(Xf[:, :3] - Xf[:, :3].mean(axis=0)))
    ok = bool(np.std(du) >= 0.05 and cond < 1e4 and K > 0)
    note = "ok" if ok else "weak excitation or collinear regressors: treat the model with care"
    return ArxFit(nk, float(a), float(b1), float(b2), float(np.mean(th[3:])), float(K), float(tau),
                  float(theta), float(fit), float(sim_fit), len(Y), float(np.std(du)), cond, ok, note)


# ---------------------------------------------------------------- design model (0.1 s)
def fopdt_lag_model(K: float, tau: float, theta: float, tau_drive: float = TAU_DRIVE, ts: float = TS) -> Model:
    """K e^{-theta s} / ((tau s + 1)(tau_drive s + 1)), ZOH at ts, delay rounded to ts."""
    num = [K]
    den = np.polymul([tau, 1.0], [tau_drive, 1.0]) if tau_drive > 0 else np.array([tau, 1.0])
    nd, dd, _ = cont2discrete((num, den), ts, method="zoh")
    b = np.trim_zeros(np.ravel(nd), "f")
    a = np.ravel(dd) / dd[0]
    nk = 1 + int(round(theta / ts))
    b = np.concatenate([np.zeros(nk), b / dd[0]])
    return Model(np.asarray(a, float), np.asarray(b, float))


def design_model(fit: ArxFit, tau_drive: float = TAU_DRIVE) -> Model:
    return fopdt_lag_model(fit.K, fit.tau, fit.theta, tau_drive)


def scaled(m: Model, gain: float) -> Model:
    return Model(m.a.copy(), m.b * gain)


# ---------------------------------------------------------------- baseline: PID_Compact-like PI
class PIDCompactRuntime:
    """u = Kp (b r - y) + I + ff, I += Kp TS/Ti e; output limits; the integral is held while
    the output sits at a limit and the error drives it further (conditional integration).
    No output rate limit: the drive ramp acts after the controller."""

    def __init__(self, Kp: float, Ti: float, u_lo: float, u_hi: float, b: float = 1.0):
        self.Kp, self.Ti, self.b, self.u_lo, self.u_hi = Kp, Ti, b, u_lo, u_hi
        self.I = 0.0

    def init(self, r: float, y: float, u: float) -> None:
        self.I = u - self.Kp * (self.b * r - y)

    def step(self, r: float, y: float, u_ff: float = 0.0) -> float:
        e = r - y
        I_new = self.I + self.Kp * TS / self.Ti * e
        v = self.Kp * (self.b * r - y) + I_new + u_ff
        if (v > self.u_hi and e > 0) or (v < self.u_lo and e < 0):
            v = self.Kp * (self.b * r - y) + self.I + u_ff
        else:
            self.I = I_new
        return min(max(v, self.u_lo), self.u_hi)

    def rst(self) -> RST:
        return pid_as_rst(self.Kp, self.Ti, 0.0, b=self.b)


def simc_pi(K: float, tau: float, theta: float, tau_c: float) -> tuple[float, float]:
    """SIMC PI [C9] on the design model's FOPDT plus drive lag (half rule: theta + tau_drive/2)."""
    th = theta + TAU_DRIVE / 2
    tu = tau + TAU_DRIVE / 2
    return tu / (K * (tau_c + th)), min(tu, 4 * (tau_c + th))


# ---------------------------------------------------------------- robustness helpers
MS_NOM, MS_ROB, GAIN_ROB = 1.6, 2.0, 1.5


def ms_of(c: RST, m: Model) -> float:
    mg = margins(c, m)
    return mg.Ms if mg.stable else float("inf")


# Noise and screw ripple: the reading carries 0.1 bar noise and a +-1 % ripple at two pulses
# per screw revolution (2.4 rad/s at 11.6 rpm, inside the bandwidth a margin rule alone
# allows). The control sensitivity |K S| = |u / measurement noise| above that frequency is
# capped so that a 0.2 bar ripple moves the speed by at most about 0.05 rpm, a quarter of
# the drive ramp per cycle (assumed values).
W_RIPPLE = 2 * 2 * math.pi * 11.6 / 60  # rad/s
KU_MAX = 0.25  # rpm/bar


def ku_hf(c: RST, m: Model, w_from: float = W_RIPPLE) -> float:
    """max |K S| for w >= w_from, K = R/S, S = 1/(1 + G K)."""
    w = W_GRID[W_GRID >= w_from]
    z = np.exp(1j * w * TS)
    A, B = peval(m.a, z), peval(m.b, z)
    R, S = peval(c.R, z), peval(c.S, z)
    return float(np.max(np.abs(A * R / (A * S + B * R))))


def robust_ok(c: RST, m: Model) -> bool:
    return (ms_of(c, m) <= MS_NOM and ms_of(c, scaled(m, GAIN_ROB)) <= MS_ROB
            and ms_of(c, scaled(m, 1 / GAIN_ROB)) <= MS_ROB and ku_hf(c, m) <= KU_MAX)


def load_iae(c: RST, m: Model) -> float:
    """IAE (bar s) of the pressure after a 1 rpm step input disturbance, linear, 60 s."""
    return float(np.sum(np.abs(load_response(c, m, n=600))) * TS)


def design_pid(m: Model, fit: ArxFit) -> tuple[float, float, float]:
    """Retuned PI: SIMC [C9], tau_c with the lowest load IAE among those meeting the
    constraints (the same rule as for the RST and the GPC)."""
    best = None
    for tau_c in np.geomspace(0.1, 20, 80):
        Kp, Ti = simc_pi(fit.K, fit.tau, fit.theta, tau_c)
        c = pid_as_rst(Kp, Ti, 0.0)
        if robust_ok(c, m):
            j = load_iae(c, m)
            if best is None or j < best[0]:
                best = (j, float(Kp), float(Ti), float(tau_c))
    if best is None:
        raise RuntimeError("no SIMC PI meets the constraints")
    return best[1:]


# ---------------------------------------------------------------- polynomial (RST) design
HR_ROLL = np.array([0.5, 0.5])  # fixed part of R: zero at the Nyquist frequency [LZ]


def design_poly(m: Model, zeta: float = 0.9, wm_ratio: float = 2.0) -> tuple[RST, dict]:
    """RST pole placement (integrator in S, Hr = (1 + q^-1)/2 in R). Search: dominant pair
    w0 (rad/s, damping zeta), auxiliary pole aux; the design with the lowest load IAE that
    meets the constraints. Reference model: critically damped at wm = wm_ratio w0, so the
    setpoint tracking has no overshoot by design and is set apart from the regulation (two
    degrees of freedom; the reference model is outside the loop and changes no margin)."""
    best = None
    for aux in (0.6, 0.7, 0.8, 0.85, 0.9):
        for w0 in np.geomspace(0.1, 5.0, 50):
            try:
                c = design_rst(m, w0, zeta=zeta, aux=aux, wm=wm_ratio * w0, zm=1.0, notch_hr=HR_ROLL)
            except np.linalg.LinAlgError:
                continue
            if robust_ok(c, m):
                j = load_iae(c, m)
                if best is None or j < best[0]:
                    best = (j, c, {"w0": float(w0), "zeta": zeta, "aux": aux, "wm": float(wm_ratio * w0)})
    if best is None:
        raise RuntimeError("no pole placement meets the constraints")
    _, c, par = best
    c.name = f"poly w0={par['w0']:.2f} aux={par['aux']}"
    return c, par


# ---------------------------------------------------------------- GPC (matrix form)
@dataclass
class GPC:
    Kr: float  # Δu(k) = Kr r - GY . [y(k), y(k-1), ...] - GU . [Δu(k-1), Δu(k-2), ...]
    GY: np.ndarray
    GU: np.ndarray
    N2: int
    Nu: int
    lam: float
    alpha: float
    k1: np.ndarray  # first row of (G'G + λI)^-1 G'
    fa: float = 0.0  # measurement filter y_f = fa y_f + (1 - fa) y, part of the prediction model

    def rst(self) -> RST:
        """The same law as S u = T r - R y (for the margin analysis)."""
        flt = np.array([1.0, -self.fa])
        S = pmul(np.concatenate([[1.0], self.GU]), np.array([1.0, -1.0]), flt)
        R = np.array(self.GY, float) * (1.0 - self.fa)
        return RST(R, S, self.Kr * flt, Ao=S.copy(), name=f"gpc lam={self.lam:g}")  # Ao = S: no observer


def gpc_matrices(m: Model, N2: int, Nu: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Prediction ŷ = G Δu_future + Fy y_past + Fu Δu_past for j = 1..N2 on A Δy = B Δu.

    y_past = [y(k), ..., y(k-na)], Δu_past = [Δu(k-1), ..., Δu(k-nb)]. Built column by
    column by running the incremental model with one unit entry (the map is linear).
    """
    At = pmul(m.a, np.array([1.0, -1.0]))
    B = m.b
    na, nb = len(At) - 1, len(B) - 1

    def predict(yp, dup, duf):
        y = {-i: yp[i] for i in range(na)}
        du = {-1 - i: dup[i] for i in range(nb)}
        for j in range(Nu):
            du[j] = duf[j]
        out = []
        for j in range(1, N2 + 1):
            acc = -sum(At[i] * y.get(j - i, 0.0) for i in range(1, na + 1))
            acc += sum(B[i] * du.get(j - i, 0.0) for i in range(nb + 1))
            y[j] = acc
            out.append(acc)
        return np.array(out)

    zy, zu, zf = np.zeros(na), np.zeros(nb), np.zeros(Nu)
    G = np.column_stack([predict(zy, zu, np.eye(Nu)[i]) for i in range(Nu)])
    Fy = np.column_stack([predict(np.eye(na)[i], zu, zf) for i in range(na)])
    Fu = np.column_stack([predict(zy, np.eye(nb)[i], zf) for i in range(nb)])
    return G, Fy, Fu


def gpc_law(m: Model, N2: int, Nu: int, lam: float, alpha: float, fa: float = 0.0) -> GPC:
    if fa > 0:  # predict the filtered measurement: model x first-order filter, unit gain
        m = Model(pmul(m.a, np.array([1.0, -fa])), m.b * (1.0 - fa))
    G, Fy, Fu = gpc_matrices(m, N2, Nu)
    k1 = np.linalg.solve(G.T @ G + lam * np.eye(Nu), G.T)[0]
    aj = alpha ** np.arange(1, N2 + 1)  # reference trajectory w(k+j) = r - alpha^j (r - y(k))
    Kr = float(k1 @ (1 - aj))
    GY = k1 @ Fy
    GY[0] -= float(k1 @ aj)
    GU = k1 @ Fu
    return GPC(Kr, GY, GU, N2, Nu, lam, alpha, k1, fa)


def design_gpc(m: Model, alpha_tc: float, N2s: tuple[int, ...] = (5, 10, 20, 40),
               Nus: tuple[int, ...] = (1, 2, 3), t_filts: tuple[float, ...] = (0.0, 0.4, 0.8, 1.2, 1.6)) -> tuple[GPC, dict]:
    """Search over the horizon N2, control horizon Nu and move weight λ: the law with the
    lowest load IAE that meets the same constraints as the RST, with a first-order
    measurement filter (time constant t_filt) inside the prediction model. The reference trajectory
    w(k+j) = r - alpha^j (r - y(k)), alpha = exp(-TS / alpha_tc), sets the tracking speed."""
    alpha = math.exp(-TS / alpha_tc) if alpha_tc > 0 else 0.0
    best = None
    for tf in t_filts:
        fa = math.exp(-TS / tf) if tf > 0 else 0.0
        for N2 in N2s:
            for Nu in Nus:
                for lam in np.geomspace(1e-2, 1e5, 36):
                    g = gpc_law(m, N2, Nu, float(lam), alpha, fa)
                    c = g.rst()
                    if robust_ok(c, m):
                        j = load_iae(c, m)
                        if best is None or j < best[0]:
                            best = (j, g, tf)
    if best is None:
        raise RuntimeError("no GPC law meets the constraints")
    g = best[1]
    return g, {"N2": g.N2, "Nu": g.Nu, "lam": g.lam, "alpha": g.alpha, "t_filt": best[2]}


class GPCRuntime:
    """Float64 reference of plc/FB_PressGPC.scl. Incremental law with the applied (clipped)
    increment fed back into the history: saturation handling without a QP."""

    def __init__(self, g: GPC, u_lo: float, u_hi: float, du_max: float):
        self.g, self.u_lo, self.u_hi, self.du_max = g, u_lo, u_hi, du_max
        self.hy = np.zeros(len(g.GY))
        self.yf = 0.0
        self.hdu = np.zeros(len(g.GU))
        self.uc = 0.0
        self.u_last = 0.0

    def init(self, r: float, y: float, u: float) -> None:
        self.yf = y
        self.hy[:] = y
        self.hdu[:] = 0.0
        self.uc = u
        self.u_last = u

    def step(self, r: float, y: float, u_ff: float = 0.0) -> float:
        g = self.g
        self.yf = g.fa * self.yf + (1.0 - g.fa) * y
        self.hy = np.roll(self.hy, 1)
        self.hy[0] = self.yf
        du = g.Kr * r - float(g.GY @ self.hy) - float(g.GU @ self.hdu)
        u = self.uc + du + u_ff
        u = min(max(u, self.u_last - self.du_max), self.u_last + self.du_max)
        u = min(max(u, self.u_lo), self.u_hi)
        du_app = (u - u_ff) - self.uc
        self.uc = u - u_ff
        if len(self.hdu):
            self.hdu = np.roll(self.hdu, 1)
            self.hdu[0] = du_app
        self.u_last = u
        return u
