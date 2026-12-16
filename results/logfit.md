# Tuning from a log export

Written by `scripts/fit_from_logs.py --demo`. Input: `logfit_demo_log.csv` (8 start-ups, viscosity factors [0.7, 1.0, 1.4], 240 s each, the PI of the machine Kp = 0.14 rpm/bar, Ti = 3.5 s, no test signal). Simulation only: every parameter of the simulator is assumed.

## Recovery against the simulator

The fit saw only the CSV file. "Fitted / true (error)". Gain and time constant: true values
from a +0.3 rpm step at the 20 bar running point of the simulator (small signal). Relative
gain: gain of the group divided by the gain of the viscosity-factor-1.0 group, which is
what gain scheduling uses. Steady speed: the speed that holds 20 bar with a full hopper.
Revolutions: counted at 0.1 s in the simulator to the first reading above 3 bar.
Grouping on gain, time constant and revolution count (no Recipe column) put every batch with its own viscosity factor.

| Group | Viscosity factor | Batches | Gain, bar/rpm | Relative gain | Time constant, s | Steady speed, rpm | Revolutions to hand-over |
|---|---|---|---|---|---|---|---|
| G1 | 0.7 | 2, 5 | 4.20 / 2.93 (+44 %) | 0.77 / 0.63 (+21 %) | 1.9 / 1.8 (+7 %) | 11.63 / 11.58 (+0.5 %) | 15.4 / 15.1 (+0.21 rev) |
| G2 | 1.0 | 1, 4, 7 | 5.49 / 4.63 (+19 %) | 1.00 / 1.00 (+0 %) | 2.2 / 2.2 (+0 %) | 11.63 / 11.58 (+0.5 %) | 16.2 / 16.1 (+0.09 rev) |
| G3 | 1.4 | 3, 6, 8 | 6.86 / 5.41 (+27 %) | 1.25 / 1.17 (+7 %) | 2.7 / 2.9 (-6 %) | 11.63 / 11.58 (+0.5 %) | 17.2 / 17.0 (+0.22 rev) |

Reading it: the steady speed and the revolution count, which the start-up strategy needs,
come out of a plain production log within a few per cent. The gain from the hand-over reads
high: the hand-over is a large-signal transient (3 to about 26 bar) and the plant there is
not the small-signal plant at the setpoint. A gain that reads high gives a smaller PI gain,
the safe direction. The fit is not corrected by the simulator's bias, which would only be
true for this simulator.

## Per batch

| Batch | Group | Start-up | Hand-over, s | Gain, bar/rpm | Time constant, s | Dead time, s | Fit, % | Steady speed, rpm | Revolutions to hand-over |
|---|---|---|---|---|---|---|---|---|---|
| 1 | G2 | yes | 64 | 5.51 | 2.2 | 0.1 | 95 | 11.60 | 16.2 |
| 2 | G1 | yes | 61 | 4.36 | 2.1 | 0.2 | 90 | 11.57 | 15.4 |
| 3 | G3 | yes | 68 | 5.96 | 2.7 | 0.4 | 94 | 11.63 | 17.2 |
| 4 | G2 | yes | 64 | 5.17 | 2.1 | 0.1 | 95 | 11.74 | 16.2 |
| 5 | G1 | yes | 61 | 4.03 | 1.8 | 0.1 | 90 | 11.70 | 15.4 |
| 6 | G3 | yes | 68 | 6.86 | 2.7 | 0.1 | 95 | 11.73 | 17.2 |
| 7 | G2 | yes | 64 | 5.49 | 2.2 | 0.1 | 96 | 11.63 | 16.2 |
| 8 | G3 | yes | 68 | 7.34 | 3.1 | 0.2 | 93 | 11.38 | 17.2 |

## Per recipe group, with the suggested PI

PI by the SIMC rule [C9]: Kp = tau / (K (tau_c + theta)), Ti = min(tau, 4 (tau_c + theta)),
with the closed-loop time tau_c = 2 s (chosen for a 1 s log and the drive ramp). For
PID_Compact the gain is also given in % per bar with 100 % = 30 rpm [assumed scaling].
Medians over the batches of a group.

| Group | Batches | Gain, bar/rpm | Time constant, s | Dead time, s | Steady speed, rpm | Revolutions to hand-over | Worst fit, % | PI Kp, rpm/bar | PI Kp, %/bar | PI Ti, s |
|---|---|---|---|---|---|---|---|---|---|---|
| G1 | 2, 5 | 4.20 | 1.9 | 0.2 | 11.63 | 15.4 | 90 | 0.216 | 0.72 | 1.9 |
| G2 | 1, 4, 7 | 5.49 | 2.2 | 0.1 | 11.63 | 16.2 | 95 | 0.193 | 0.64 | 2.2 |
| G3 | 3, 6, 8 | 6.86 | 2.7 | 0.2 | 11.63 | 17.2 | 93 | 0.180 | 0.60 | 2.7 |
