# PLC block FB_PressStartup in closed loop

Written by `scripts/startup_scl_check.py`: 8 seeds per case. Every cell is
**SCL block / Python strategy**. SCL: `plc/FB_PressStartup.scl` run by the translator in
float32, in front of a PID_Compact stand-in (ideal PI Kp = 0.14 rpm/bar, Ti = 3.5 s,
bumpless manual-to-automatic switch, Disturbance added to the output, no rate limit). Python:
`xtrude.tsrd_sim.run`, the strategy of `results/tsrd.md` (same PI with a 0.2 rpm per cycle rate
limit in the controller). Same batch plans, seeds and simulator. Recipe values learned from
one earlier plain-PI run. Simulation only: every parameter is assumed.

## Start-up (as section B of results/tsrd.md)

Metrics as there: Ts = time from the first pressure until it stays within +-10 % of 20 bar.
The last two columns: what the block learned in its plain-PI runs (mean) / the recipe value
from the earlier run.

| Viscosity factor | Strategy | Ts mean, s | Peak pressure mean, bar | Settled | Revolutions to hand-over learned | Steady speed learned, rpm |
|---|---|---|---|---|---|---|
| 0.7 | PI | 13.8 / 13.1 | 26.1 / 25.6 | 8 / 8 of 8 | 15.15 / 15.36 | 11.64 / 11.67 |
| 0.7 | PI + preload + rev count | 3.0 / 2.9 | 20.5 / 20.8 | 8 / 8 of 8 |  |  |
| 1.0 | PI | 12.8 / 12.4 | 27.0 / 26.5 | 8 / 8 of 8 | 16.08 / 16.16 | 11.62 / 11.72 |
| 1.0 | PI + preload + rev count | 3.2 / 3.0 | 20.8 / 21.2 | 8 / 8 of 8 |  |  |
| 1.4 | PI | 13.0 / 12.4 | 27.9 / 27.4 | 8 / 8 of 8 | 17.00 / 17.22 | 11.61 / 11.63 |
| 1.4 | PI + preload + rev count | 3.9 / 3.8 | 20.9 / 21.3 | 8 / 8 of 8 |  |  |

## Production with a thin hopper reserve (as section C)

Eight batches, the second 115 s after the first, then one per mixer cycle with
+-20 s jitter. Statistics from 100 s to 100 s after the last drop.

| Viscosity factor | Strategy | Peak pressure mean, bar | Peak pressure worst, bar | Outside +-10 %, % of time |
|---|---|---|---|---|
| 0.7 | PI + preload + rev count | 36.5 / 36.6 | 63.4 / 63.5 | 13.7 / 13.8 |
| 0.7 | ... + feedforward and hold | 26.0 / 25.2 | 36.1 / 34.5 | 3.8 / 3.8 |
| 1.0 | PI + preload + rev count | 44.0 / 44.9 | 78.4 / 78.6 | 14.8 / 15.2 |
| 1.0 | ... + feedforward and hold | 29.2 / 28.2 | 44.7 / 41.9 | 4.7 / 4.8 |
| 1.4 | PI + preload + rev count | 52.7 / 53.5 | 94.5 / 96.0 | 16.4 / 16.7 |
| 1.4 | ... + feedforward and hold | 33.2 / 32.2 | 56.4 / 53.7 | 5.8 / 6.2 |

Reading it: the PLC block reproduces the strategy. One difference had to be designed in:
PID_Compact as used here has no output rate limit, so its integral does not see the drive ramp, while the
Python PI back-calculates against its own rate limit. With the full P term in the preload
(PreloadPFrac = 1) the block overshot to 21.7-22.5 bar and settled in 5.0-7.8 s (4 seeds);
the block therefore adds 0.7 of it (`PreloadPFrac`, default 0.7, set on this simulator).
