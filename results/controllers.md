# PID baseline vs polynomial (RST) vs matrix (GPC) control

Written by `scripts/compare_controllers.py`: 4 seeds per case, means.
Plant: the batch-fed roller-die simulator `xtrude.tsrd` (nonlinear, drive ramp 2 rpm/s,
drive lag 0.5 s, 0.1 bar noise, +-1 % screw ripple). Simulation only: every parameter is assumed.

**Design, once, from a log.** `python -m xtrude.pipeline` on the synthetic 1 s log
(`results/logfit_demo_log.csv`), batches 1, 4, 7 (viscosity factor 1.0), 174 samples
after the hand-overs, no test signal. ARX(1,2,1): K = 4.69 bar/rpm, tau = 1.87 s,
theta = 0.00 s, one-step fit 86.7 %, excitation ok. The simulator's
true small-signal values at this point: K = 4.63 bar/rpm, tau = 2.22 s.

All three designs meet the same limits on the design model: Ms <= 1.6, Ms <= 2.0 with the
gain x1.5 and /1.5, and a speed response to measurement noise above the screw-ripple
frequency (2.4 rad/s) of at most 0.25 rpm/bar. Among those, each has the lowest load IAE.
- **PID (plant):** Kp = 0.14 rpm/bar, Ti = 3.5 s, conditional-integration anti-windup, no
  output rate limit (PID_Compact as modelled here). The reference.
- **PID retuned:** the same structure retuned by SIMC [C9] from the same model:
  Kp = 0.209 rpm/bar, Ti = 2.12 s. Included so that the polynomial and GPC results are not
  only a comparison with a slow PI.
- **Polynomial (RST):** pole placement through the Diophantine equation, integrator in S,
  Hr = (1 + q^-1)/2, observer anti-windup: w0 = 0.935 rad/s, zeta = 0.9, auxiliary poles
  0.85, reference model critically damped at wm = 0.701 rad/s (chosen by the pipeline
  from a 4 bar step under the drive ramp on the identified model).
- **GPC:** matrix form on the CARIMA model, N2 = 5, Nu = 1, lambda = 2.51,
  measurement filter 1.2 s in the prediction model, reference trajectory
  alpha = 0.954. The PLC does 4 + 2 multiplications and one for the setpoint.

Identification per recipe group of the same log, ARX(1,2,nk) on 60 s after each hand-over,
against the simulator's small-signal truth at 20 bar (identified / true):

| Viscosity factor | Batches | Gain, bar/rpm | Time constant, s | Dead time, s | One-step fit, % | Excitation |
|---|---|---|---|---|---|---|
| 0.7 | 2, 5 | 4.90 / 2.93 (+68 %) | 1.06 / 1.82 (-42 %) | 0.00 / 0.00 | 87.8 | ok |
| 1.0 | 1, 4, 7 | 4.69 / 4.63 (+1 %) | 1.87 / 2.22 (-16 %) | 0.00 / 0.00 | 86.7 | ok |
| 1.4 | 3, 6, 8 | 8.42 / 5.41 (+56 %) | 2.33 / 2.90 (-20 %) | 0.00 / 0.00 | 89.0 | ok |

The gain is biased high at 0.7 and 1.4: the hand-over is a large-signal transient of a
nonlinear plant. The design rule tolerates a gain error of x1.5 and /1.5.

## Summary, viscosity factor 1.0

| Controller | Step rise, s | Step overshoot, % | Step settling ±5 %, s | Step IAE, bar s | Start-up: settling ±10 %, s | Start-up peak, bar | Late batch: worst peak, bar | Late batch: outside ±10 %, % | Speed travel in the step, rpm | Ms (true plant) |
|---|---|---|---|---|---|---|---|---|---|---|
| PID (plant) | 10.1 | 0.0 | 15.9 | 18.5 | 16.3 | 32.3 | 34.4 | 16.2 | 6.9 | 1.09 |
| PID retuned | 2.6 | 1.5 | 4.0 | 9.2 | 7.7 | 32.7 | 33.7 | 6.8 | 10.5 | 1.17 |
| Polynomial (RST) | 4.6 | 1.1 | 6.1 | 14.2 | 4.9 | 25.4 | 34.2 | 5.1 | 3.8 | 1.37 |
| GPC | 3.5 | 3.4 | 5.1 | 12.8 | 6.3 | 29.3 | 35.9 | 6.2 | 7.8 | 1.43 |

## Setpoint step 20 -> 24 bar, design for 1.0 on each viscosity

Rise 10-90 %, overshoot, settling into +-5 % of the step, IAE over 40 s, speed-setpoint travel.

| Controller | Viscosity factor | Rise, s | Overshoot, % | Settling, s | IAE, bar s | Speed travel, rpm |
|---|---|---|---|---|---|---|
| PID (plant) | 0.7 | 13.7 | 0.0 | 20.8 | 23.3 | 6.8 |
| PID retuned | 0.7 | 3.9 | 0.5 | 6.6 | 11.0 | 10.6 |
| Polynomial (RST) | 0.7 | 5.7 | 0.7 | 7.6 | 15.8 | 3.9 |
| GPC | 0.7 | 4.4 | 0.4 | 6.5 | 14.0 | 7.9 |
| PID (plant) | 1.0 | 10.1 | 0.0 | 15.9 | 18.5 | 6.9 |
| PID retuned | 1.0 | 2.6 | 1.5 | 4.0 | 9.2 | 10.5 |
| Polynomial (RST) | 1.0 | 4.6 | 1.1 | 6.1 | 14.2 | 3.8 |
| GPC | 1.0 | 3.5 | 3.4 | 5.1 | 12.8 | 7.8 |
| PID (plant) | 1.4 | 6.5 | 0.1 | 10.4 | 14.5 | 6.8 |
| PID retuned | 1.4 | 2.0 | 6.8 | 5.8 | 9.0 | 10.6 |
| Polynomial (RST) | 1.4 | 4.0 | 1.9 | 5.6 | 13.3 | 3.9 |
| GPC | 1.4 | 3.1 | 13.1 | 8.3 | 13.4 | 7.9 |

## Start-up after the first batch drop (from empty, filling at 16 rpm, automatic from 3 bar)

Settling = from the first pressure until the pressure stays within +-10 % of 20 bar. IAE and
travel over the first 60 s. No recipe preload (the v0.4.0 add-on) in any of them.

| Controller | Viscosity factor | Settling, s | Peak, bar | IAE, bar s | Speed travel, rpm |
|---|---|---|---|---|---|
| PID (plant) | 0.7 | 17.4 | 30.8 | 126 | 16.8 |
| PID retuned | 0.7 | 8.5 | 31.0 | 63 | 25.4 |
| Polynomial (RST) | 0.7 | 4.8 | 24.9 | 29 | 9.3 |
| GPC | 0.7 | 6.4 | 28.1 | 43 | 15.2 |
| PID (plant) | 1.0 | 16.3 | 32.3 | 127 | 17.1 |
| PID retuned | 1.0 | 7.7 | 32.7 | 65 | 26.1 |
| Polynomial (RST) | 1.0 | 4.9 | 25.4 | 31 | 9.7 |
| GPC | 1.0 | 6.3 | 29.3 | 49 | 16.0 |
| PID (plant) | 1.4 | 15.3 | 33.9 | 130 | 17.6 |
| PID retuned | 1.4 | 6.9 | 34.9 | 70 | 28.0 |
| Polynomial (RST) | 1.4 | 4.9 | 25.8 | 32 | 10.1 |
| GPC | 1.4 | 7.9 | 30.6 | 57 | 16.8 |

## Late batch: eight batches, the second 115 s after the first, +-20 s mixer jitter (viscosity 1.0)

Feedback only (no hold, no feedforward: those are the v0.4.0 add-ons). From 100 s to 800 s.

| Controller | Worst peak, bar | Outside +-10 %, % of time | IAE, bar s | Speed travel, rpm |
|---|---|---|---|---|
| PID (plant) | 34.4 | 16.2 | 846 | 153 |
| PID retuned | 33.7 | 6.8 | 483 | 242 |
| Polynomial (RST) | 34.2 | 5.1 | 401 | 72 |
| GPC | 35.9 | 6.2 | 466 | 173 |

## Robustness

Ms on the design model and on the simulator's true small-signal model at each viscosity
(drive lag 0.5 s), and with the drive lag doubled to 1.0 s (model error). The step columns
are the 4 bar step on the simulator with that slower drive.

| Controller | Ms design model | Ms true 0.7 | Ms true 1.0 | Ms true 1.4 | Ms drive x2 | Step overshoot, drive x2, % | Step settling, drive x2, s | Noise to speed above ripple, rpm/bar |
|---|---|---|---|---|---|---|---|---|
| PID (plant) | 1.09 | 1.06 | 1.09 | 1.09 | 1.13 | 0.0 | 13.9 | 0.15 |
| PID retuned | 1.17 | 1.11 | 1.17 | 1.19 | 1.28 | 9.3 | 7.0 | 0.24 |
| Polynomial (RST) | 1.39 | 1.24 | 1.37 | 1.43 | 1.58 | 2.1 | 5.5 | 0.23 |
| GPC | 1.40 | 1.26 | 1.43 | 1.54 | 1.67 | 13.3 | 12.4 | 0.19 |
