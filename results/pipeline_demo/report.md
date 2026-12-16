# Pipeline report

`python -m xtrude.pipeline --log logfit_demo_log.csv --method both`. One design per recipe
group (3 groups). The simulations run on the identified model, not on the plant:
on the line they are a prediction, to be checked with a setpoint step. Parameters of the
drive (ramp 2.0 rpm/s, lag 0.5 s, range 2.0-30.0 rpm) are assumed.

## G1

Log: `logfit_demo_log.csv`, batches used: 2, 5, 60 s from each hand-over.

### Identification (ARX(1,2,nk) at 1 s, closed-loop data, no test signal)

| Gain K, bar/rpm | Time constant, s | Dead time, s | nk | One-step fit, % | Simulation fit, % | Samples | Std of speed steps, rpm | Regressor condition | Excitation |
|---|---|---|---|---|---|---|---|---|---|
| 4.902 | 1.06 | 0.00 | 1 | 87.8 | 86.5 | 116 | 0.190 | 48 | ok |

Design model at 0.1 s: the FOPDT above times the drive lag (0.5 s, assumed), ZOH.

### Designs (same constraints: Ms <= 1.6 nominal, <= 2.0 with the gain x1.5 and /1.5, |KS| <= 0.25 rpm/bar above the screw ripple)

- PID retuned (SIMC [C9]): Kp = 0.184 rpm/bar, Ti = 1.31 s.
- Polynomial (RST, Diophantine, integrator in S, Hr = (1 + q^-1)/2, observer anti-windup): w0 = 1.771 rad/s, zeta = 0.9, auxiliary poles 0.85; deg R/S/T = 3/3/5.
- GPC (matrix form, CARIMA): N2 = 5, Nu = 1, lambda = 25.1, measurement filter 0.4 s, reference trajectory alpha = 0.838; PLC law: 4 + 2 coefficients and Kr.

### Simulated on the identified model (drive ramp 2.0 rpm/s, range 2.0-30.0 rpm, noise 0.1 bar)

| Controller | Ms | |KS| above ripple, rpm/bar | Rise, s | Overshoot, % | Settling ±5 %, s | IAE step, bar s | Load: peak, bar | Load: IAE, bar s | Speed travel, step, rpm |
|---|---|---|---|---|---|---|---|---|---|
| PID (plant) | 1.11 | 0.16 | 13.2 | 0.4 | 18.5 | 20.0 | 2.76 | 24.9 | 9.7 |
| PID retuned | 1.23 | 0.24 | 1.6 | 1.2 | 2.4 | 6.2 | 2.31 | 7.8 | 13.2 |
| Polynomial (RST) | 1.38 | 0.24 | 3.3 | 1.2 | 4.7 | 9.9 | 2.55 | 7.7 | 2.8 |
| GPC | 1.39 | 0.19 | 2.4 | 11.6 | 7.2 | 10.8 | 2.84 | 10.3 | 11.5 |

Files: `PressCtrlParams_G1.scl` (load into TIA with the FBs), `design_G1.json`, `pipeline_G1.png`.

## G2

Log: `logfit_demo_log.csv`, batches used: 1, 4, 7, 60 s from each hand-over.

### Identification (ARX(1,2,nk) at 1 s, closed-loop data, no test signal)

| Gain K, bar/rpm | Time constant, s | Dead time, s | nk | One-step fit, % | Simulation fit, % | Samples | Std of speed steps, rpm | Regressor condition | Excitation |
|---|---|---|---|---|---|---|---|---|---|
| 4.691 | 1.87 | 0.00 | 1 | 86.7 | 82.3 | 174 | 0.217 | 42 | ok |

Design model at 0.1 s: the FOPDT above times the drive lag (0.5 s, assumed), ZOH.

### Designs (same constraints: Ms <= 1.6 nominal, <= 2.0 with the gain x1.5 and /1.5, |KS| <= 0.25 rpm/bar above the screw ripple)

- PID retuned (SIMC [C9]): Kp = 0.209 rpm/bar, Ti = 2.12 s.
- Polynomial (RST, Diophantine, integrator in S, Hr = (1 + q^-1)/2, observer anti-windup): w0 = 0.935 rad/s, zeta = 0.9, auxiliary poles 0.85; deg R/S/T = 3/3/5.
- GPC (matrix form, CARIMA): N2 = 5, Nu = 1, lambda = 2.51, measurement filter 1.2 s, reference trajectory alpha = 0.954; PLC law: 4 + 2 coefficients and Kr.

### Simulated on the identified model (drive ramp 2.0 rpm/s, range 2.0-30.0 rpm, noise 0.1 bar)

| Controller | Ms | |KS| above ripple, rpm/bar | Rise, s | Overshoot, % | Settling ±5 %, s | IAE step, bar s | Load: peak, bar | Load: IAE, bar s | Speed travel, step, rpm |
|---|---|---|---|---|---|---|---|---|---|
| PID (plant) | 1.09 | 0.15 | 12.4 | 0.2 | 18.0 | 20.9 | 2.49 | 24.9 | 9.6 |
| PID retuned | 1.17 | 0.24 | 2.9 | 0.8 | 4.7 | 8.8 | 2.03 | 10.6 | 14.6 |
| Polynomial (RST) | 1.39 | 0.23 | 4.9 | 1.0 | 7.1 | 14.2 | 2.17 | 8.6 | 2.4 |
| GPC | 1.40 | 0.19 | 3.9 | 2.1 | 5.7 | 13.5 | 2.42 | 10.8 | 11.8 |

Files: `PressCtrlParams_G2.scl` (load into TIA with the FBs), `design_G2.json`, `pipeline_G2.png`.

## G3

Log: `logfit_demo_log.csv`, batches used: 3, 6, 8, 60 s from each hand-over.

### Identification (ARX(1,2,nk) at 1 s, closed-loop data, no test signal)

| Gain K, bar/rpm | Time constant, s | Dead time, s | nk | One-step fit, % | Simulation fit, % | Samples | Std of speed steps, rpm | Regressor condition | Excitation |
|---|---|---|---|---|---|---|---|---|---|
| 8.420 | 2.33 | 0.00 | 1 | 89.0 | 86.0 | 174 | 0.206 | 46 | ok |

Design model at 0.1 s: the FOPDT above times the drive lag (0.5 s, assumed), ZOH.

### Designs (same constraints: Ms <= 1.6 nominal, <= 2.0 with the gain x1.5 and /1.5, |KS| <= 0.25 rpm/bar above the screw ripple)

- PID retuned (SIMC [C9]): Kp = 0.201 rpm/bar, Ti = 2.58 s.
- Polynomial (RST, Diophantine, integrator in S, Hr = (1 + q^-1)/2, observer anti-windup): w0 = 1.097 rad/s, zeta = 0.9, auxiliary poles 0.85; deg R/S/T = 3/3/5.
- GPC (matrix form, CARIMA): N2 = 5, Nu = 1, lambda = 6.31, measurement filter 0.8 s, reference trajectory alpha = 0.947; PLC law: 4 + 2 coefficients and Kr.

### Simulated on the identified model (drive ramp 2.0 rpm/s, range 2.0-30.0 rpm, noise 0.1 bar)

| Controller | Ms | |KS| above ripple, rpm/bar | Rise, s | Overshoot, % | Settling ±5 %, s | IAE step, bar s | Load: peak, bar | Load: IAE, bar s | Speed travel, step, rpm |
|---|---|---|---|---|---|---|---|---|---|
| PID (plant) | 1.15 | 0.16 | 5.7 | 0.7 | 9.8 | 11.8 | 3.42 | 25.1 | 9.7 |
| PID retuned | 1.24 | 0.24 | 1.8 | 2.4 | 2.7 | 6.7 | 2.82 | 13.4 | 14.0 |
| Polynomial (RST) | 1.46 | 0.23 | 4.4 | 1.2 | 6.2 | 12.5 | 3.11 | 11.2 | 2.2 |
| GPC | 1.54 | 0.23 | 2.7 | 8.1 | 7.1 | 11.8 | 3.32 | 13.1 | 13.7 |

Files: `PressCtrlParams_G3.scl` (load into TIA with the FBs), `design_G3.json`, `pipeline_G3.png`.
