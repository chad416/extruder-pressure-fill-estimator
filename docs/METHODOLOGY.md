# Methodology: polynomial and matrix pressure control for the batch-fed roller-die unit

This document describes the chain from a plant log to PLC code. It covers the model, the
identification, the polynomial (RST) design, the matrix (GPC) design, anti-windup, sample
times and the SCL structure. Code: `src/xtrude/polygpc.py`, `src/xtrude/pipeline.py`,
`plc/FB_PressureRST.scl`, `plc/FB_PressGPC.scl` and `plc/tia/PressCtrl_OB.scl`. Results:
`results/controllers.md` and `results/cycle_ops.md`.

**Everything here is simulation.** The plant is the structural model `xtrude.tsrd` of the
machine described in [T1], and every parameter is assumed. No plant data has been used.

## 1. Signals and sample times

| Signal | Source | Use |
|---|---|---|
| PressAct, bar | head pressure transducer, in the 1 s log | controlled variable |
| PressSP, bar | setpoint, in the log | reference |
| RevAct, rpm | actual screw speed, in the log | input for identification |
| CalAct, BatchNum | in the log | start-up and batch segmentation |
| speed setpoint, rpm | written by the controller to the drive | controller output (not logged) |

- **PLC sample time: TS = 0.1 s** (cyclic-interrupt OB30).
  - The identified time constant is about 2 s and the drive lag about 0.5 s.
  - So 0.1 s gives at least 5 samples per drive time constant and about 20 per plant time
    constant. Discretisation errors are small compared with the model errors.
- **Log sample time: 1 s.**
  - Identification runs at 1 s, because interpolating to 0.1 s would invent data.
  - The model is then converted exactly to continuous time and sampled again at 0.1 s (§3).

## 2. Identification from closed-loop data (no test signal)

**Data.**
- One segment per BatchNum. The hand-over is the first PressAct above 3 bar.
- From each start-up, the 60 s after the hand-over are kept.
- At the hand-over the running PI moves the speed by several rpm: this is the excitation.
- Stretches of steady production alone fail the excitation check (§2.3). They are not used.

**One model per recipe.** Recipes are taken from the Recipe column, or else from the
clusters of `xtrude.logfit.group_batches`. Pooling recipes with different gains gave a model
that fitted none of them (dead time 2.2 s instead of about 0).

### 2.1 ARX(1,2,nk) at 1 s

    y(k) = -a y(k-1) + b1 u(k-nk) + b2 u(k-nk-1) + c_s

- u = RevAct, y = PressAct.
- c_s is a separate offset for each segment, because each batch has its own running point.
- Solved by linear least squares over all segments of a recipe.
- nk in {1, 2, 3} is chosen by the lowest residual.
- This is the direct closed-loop method. It is consistent when the regressor is excited
  and the equation error is white. Batch disturbances are not white, so a bias remains,
  and it is reported (§2.3).

### 2.2 Exact conversion to a first-order model with dead time (FOPDT)

Under a zero-order hold, K e^{-θs}/(τs + 1) with θ = (nk - 1 + f)·1 s gives exactly the
model above:

    φ = e^{-1/τ},   b1 = K (1 - e^{-(1-f)/τ}),   b2 = K (e^{-(1-f)/τ} - φ)

Inverting:

    τ = -1 / ln(-a),   K = (b1 + b2) / (1 + a),   f = 1 + τ ln(1 - b1/K),
    θ = (nk - 1 + f) s

`tests/test_polygpc.py` checks the inversion on exact data: K, τ and a fractional θ are
recovered to 1e-6.

### 2.3 Reported with every fit

- One-step fit and simulation fit, in %.
- Number of samples.
- Standard deviation of the speed increments (excitation; at least 0.05 rpm required).
- Condition number of the regressor matrix (collinearity; below 1e4 required).

**Result on the synthetic log** (`results/controllers.md`, identification table; the same
fits are in `results/pipeline_demo/report.md`):

| Viscosity factor | K identified / true (bar/rpm) | τ identified / true (s) | One-step fit |
|---|---|---|---|
| 0.7 | 4.90 / 2.93 (+68 %) | 1.06 / 1.82 (−42 %) | 87.8 % |
| 1.0 | 4.69 / 4.63 (+1 %) | 1.87 / 2.22 (−16 %) | 86.7 % |
| 1.4 | 8.42 / 5.41 (+56 %) | 2.33 / 2.90 (−20 %) | 89.0 % |

- At factor 1.0 the gain is within 1 %.
- At factors 0.7 and 1.4 the gain is biased high. The hand-over is a large-signal transient
  of a nonlinear plant, the same bias seen in `results/logfit.md`.
- The designs tolerate a ×1.5 gain error by construction (§4). A biased-high gain gives a
  gentler loop, not an unstable one.

## 3. Design model at 0.1 s

    G(s) = K e^{-θ s} / ((τ s + 1)(τ_d s + 1)),   τ_d = 0.5 s

- The log holds the **actual** speed, but the controller writes the **setpoint**. The
  drive's speed loop between the two is a first-order lag τ_d. It is assumed here; read it
  from the drive's parameters on site.
- G is sampled with ZOH at 0.1 s: A(q^-1) has degree 2, and B(q^-1) carries 1 + round(θ/TS)
  leading zeros.
- The drive's ramp (2 rpm/s, assumed) is a rate limit, not part of the linear model.
  - The RST and GPC blocks clip to it, and their anti-windup sees it.
  - The plant's PID_Compact does not (§5).

## 4. Common design rule (fair comparison)

All three designs (retuned PI, RST, GPC) must meet the same limits on the design model:
- Ms ≤ 1.6. A modulus margin ≥ 0.625 [LZ].
- Ms ≤ 2.0 with the model gain multiplied by 1.5 and divided by 1.5. This covers the
  viscosity range and the identification bias.
- |K S| ≤ 0.25 rpm/bar for ω ≥ 2.4 rad/s (noise and screw ripple).
  - The reading carries 0.1 bar noise and a ±1 % ripple at two pulses per screw revolution:
    2.4 rad/s at 11.6 rpm.
  - A margin rule alone allowed designs that chased this ripple and kept the drive ramp
    saturated (tried first: 35–70 % overshoot on the simulator).
  - The cap keeps the speed movement from the ripple near 0.05 rpm.

Among the designs that meet these limits, each controller gets the tuning with the **lowest
IAE for a 1 rpm input load step** on the design model. The tracking part (reference model,
reference trajectory) is then chosen separately. A 4 bar step is simulated on the
identified model under the drive ramp, and the setting with the lowest IAE and at most 5 %
overshoot is kept.

## 5. Baseline: PID_Compact as modelled here

    u = Kp (b r - y) + I + ff,      I(k) = I(k-1) + Kp TS/Ti (r - y)

- Output limits 2–30 rpm.
- **Anti-windup by conditional integration.** The integral is held while the output sits at a
  limit and the error would drive it further.
- No output rate limit, b = 1, no derivative.
- The plant's tuning (assumed): Kp = 0.14 rpm/bar, Ti = 3.5 s.
- The **retuned PI** uses the same structure. Its tuning comes from SIMC [C9] on the same
  model, with τ_c by the rule of §4: Kp = 0.209 rpm/bar, Ti = 2.12 s.

## 6. Polynomial controller (RST, pole placement)

### 6.1 Structure

    S(q^-1) u(k) = T(q^-1) r*(k) - R(q^-1) y(k),      Am(q^-1) r*(k) = Bm r(k)

Fixed parts:
- **Hs = 1 - q^-1 in S:** an integrator, so there is no offset for a load step.
- **Hr = (1 + q^-1)/2 in R:** a zero at the Nyquist frequency, so the loop is open there and
  noise is not amplified [LZ].

### 6.2 Diophantine equation [AW, Ch. 5]

    A Hs S' + B Hr R' = P,    S = Hs S',  R = Hr R'

- Minimal-degree solution through the Sylvester matrix (`xtrude.control.solve_diophantine`).
- P = (dominant pair from ω0, ζ = 0.9, sampled) × (1 - a_x q^-1)^k, with auxiliary poles a_x.
- Search grid: ω0 from 0.1 to 5 rad/s, a_x in {0.6, 0.7, 0.8, 0.85, 0.9}.
- Result for factor 1.0: ω0 = 0.935 rad/s, a_x = 0.85, degrees R/S/T = 3/3/5.

### 6.3 Tracking: two degrees of freedom

    T = P / B(1)

- Without saturation, y = (B/B(1)) r*.
- Am/Bm is a critically damped second-order reference model at ωm. It sits outside the loop,
  so it changes no margin. ωm = 0.70 rad/s was chosen under the drive ramp (§4).
- A faster reference model (2 ω0) was tried. It demanded more speed rate than the ramp gives,
  and the response dipped before rising. That is why tracking is chosen by simulation
  under the ramp.

### 6.4 Anti-windup in observer form [AW, Sec. 9.4]

    Ao v = T r* - R y + (Ao - S) u_s,     u = sat_rate,range(v + ff),     u_s = u - ff

- Ao = (1 - 0.6 q^-1)^{deg S}.
- With no saturation this reduces to S u = T r* - R y. During saturation the controller
  states follow the applied output.

## 7. Matrix controller (GPC) [CMT]

### 7.1 Model: CARIMA with a measurement filter

    A(q^-1) Δy_f(k) = B(q^-1) Δu(k-1) + e(k),     y_f = (1 - f_a) / (1 - f_a q^-1) · y

The first-order measurement filter (time constant 0.4–1.6 s in the search) is part of the
model. So the law predicts the filtered reading and stays offset-free (Kr = ΣGY, tested).
It plays the role of Clarke's T polynomial: without it, the noise limit of §4 forced
λ = 10^4.

### 7.2 Prediction (matrix form)

    ŷ = G Δu_f + F_y y_past + F_u Δu_past
    y_past = [y_f(k) … y_f(k-n_a)],   Δu_past = [Δu(k-1) … Δu(k-n_b)]

- G (N2 × Nu) is built from the step response.
- F_y and F_u come from the free response.
- All three are computed by running the incremental model with one unit entry per column
  (`xtrude.polygpc.gpc_matrices`; the map is linear).

### 7.3 Cost and law

    J = Σ_{j=1..N2} (w(k+j) - ŷ(k+j))² + λ Σ_{j=0..Nu-1} Δu(k+j)²
    w(k+j) = r - α^j (r - y_f(k))                  (reference trajectory)
    Δu(k) = k1 (w - F_y y_past - F_u Δu_past),     k1 = first row of (GᵀG + λI)^-1 Gᵀ

Folded offline into three short vectors:

    Δu(k) = Kr r - Σ_i GY_i y_f(k-i) - Σ_j GU_j Δu(k-1-j)
    Kr = k1·(1 - α^j),   GY = k1 F_y - (k1·α^j) e_0,   GU = k1 F_u

**The PLC does one dot product per call and holds no matrix.** For factor 1.0 that is
N2 = 5, Nu = 1, λ = 2.5, a 1.2 s filter and α = 0.954, which gives 4 + 2 coefficients.

### 7.4 Saturation (no QP)

- The new output is clipped to the rate and range limits.
- The **applied** increment goes into the Δu history. The predictions therefore stay
  consistent with what the drive received.

### 7.5 Analysis form

For the margins, the law is written as an RST:

    S = (1 + GU(q^-1)) (1 - q^-1)(1 - f_a q^-1),   R = (1 - f_a) GY(q^-1),   T = Kr (1 - f_a q^-1)

The runtime and this RST form give the same output to 1e-9 (tested).

## 8. SCL structure (TIA Portal V18, S7-1517F)

| Block | Content |
|---|---|
| `FB_PressureRST` | Observer-form RST. Arrays [0..7] for R, S, T and Ao, [0..2] for Bm and Am; fixed-length FOR loops; histories as arrays; no dynamic memory. Enable = FALSE tracks TrackValue (bumpless). |
| `FB_PressGPC` | The folded GPC law: GY[0..7], GU[0..7], Kr, Fa; one filter, one dot product, rate and range clipping, applied increment into the history. Same Enable/TrackValue interface. |
| `PressCtrlParams` (DB) | The coefficients. Written by `python -m xtrude.pipeline` as an SCL source (`PressCtrlParams_<group>.scl`). Method: 0 PID_Compact, 1 RST, 2 GPC. |
| `PressCtrl` (FB) | Multi-instances of PID_Compact (the existing loop), the RST and the GPC. Copies the coefficients on the first call or on Reload. The inactive blocks track the active output, so switching is bumpless. |
| OB30 `Cyclic_Pressure` | 100 ms cyclic interrupt, calls `PressCtrl`. |

**Cycle time** (`results/cycle_ops.md`): the worst case per call, with every array full, is
122 Real operations for the RST and 44 for the GPC. At CPU 1513 datasheet times [P1] that
is 41 µs and 17 µs, as an upper bound. **Not measured on a PLC**: PLCSIM is not installed
on the build machine. The compile result is in `results/tia_compile_polygpc.txt`.

## 9. Verification

| What | Where |
|---|---|
| ARX inversion recovers K, τ and a fractional θ exactly | `tests/test_polygpc.py` |
| GPC law is offset-free and equals its RST form | `tests/test_polygpc.py` |
| `FB_PressGPC.scl` (float32, through the translator) equals the Python law in closed loop, rate limit active | `tests/test_polygpc.py` |
| `FB_PressureRST.scl` equals the Python RST in closed loop | `tests/test_scl.py` |
| Pipeline on the synthetic log: K within 10 %, all designs meet §4, both laws beat the plant PI on the model | `tests/test_polygpc.py` |
| Comparison on the nonlinear simulator | `scripts/compare_controllers.py` → `results/controllers.md` |

## 10. Limits

- **Simulation only.** On a real line, the pipeline's simulated numbers are a prediction on
  the identified model. The first check on site is one setpoint step with each method.
- **Identification bias.** It is large at viscosities 0.7 and 1.4 (§2.3). A short setpoint
  step during production would give cleaner data than the hand-over transient.
- **Assumed values.** The drive lag, the ramp and the PID_Compact scaling (100 % = 30 rpm)
  are assumed.
- **GPC model error.** The GPC's set-point overshoot grows with model error: 13 % with a
  drive twice as slow as assumed (`results/controllers.md`).

## References

- [AW] K. J. Åström, B. Wittenmark, *Computer-Controlled Systems*, 3rd ed., Prentice Hall 1997, Ch. 5 and Sec. 9.4.
- [LZ] I. D. Landau, G. Zito, *Digital Control Systems*, Springer 2006, Ch. 2–3.
- [CMT] D. W. Clarke, C. Mohtadi, P. S. Tuffs, "Generalized predictive control. Part I. The basic algorithm", *Automatica* 23(2), 1987, 137–148.
- [C9] S. Skogestad, "Simple analytic rules for model reduction and PID controller tuning", *J. Process Control* 13, 2003.
- [P1], [T1]: see `docs/sources/REFERENCES.md`.
