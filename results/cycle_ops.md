# Operations per call of the controller FBs

Written by `scripts/cycle_ops.py`. One enabled call with a setpoint error, counted by the SCL
translator (`src/xtrude/scl.py`): every Real +,-,*,/ is a Real op, every explicit Real
comparison a compare (the translator does not count the comparisons inside LIMIT), every
assignment a move, every integer op and loop pass an integer op. "Designed" uses the coefficients the pipeline designs from the demo log
(RST degrees R/S/T/Ao = 3/3/5/3; GPC 4 + 2 coefficients).

| Block | Real ops | Real compares | EXP/LN | Integer and loop | Moves | Estimate, µs (CPU 1513 times) |
|---|---|---|---|---|---|---|
| FB_PressureRST (polynomial), designed | 100 | 1 | 0 | 80 | 71 | 34 |
| FB_PressGPC (matrix), designed | 24 | 1 | 0 | 50 | 31 | 11 |
| FB_PressureRST (polynomial), worst case, all arrays full | 122 | 1 | 0 | 86 | 81 | 41 |
| FB_PressGPC (matrix), worst case, all arrays full | 44 | 1 | 0 | 50 | 41 | 17 |

Cost: the CPU 1513-1 PN datasheet times [P1] (256 ns per Real operation, 64 ns per integer
operation, 48 ns per move) as an upper bound; the S7-1517F of the target line is a faster CPU
and its datasheet times are not re-checked here. Either block uses well under 0.1 % of the
100 ms OB30 cycle. **Not measured**: no PLCSIM or RUNTIME measurement was run; the TIA V18
compile (0 errors, 0 warnings) is in `results/tia_compile_polygpc.txt`.
