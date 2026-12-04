# Real pendulum: final (40 runs)

Balanced = captured and held; clean = balanced with no fall. Swing-up, upright, falls and RMS: median over the balanced runs (range of the swing-up time in parentheses). t_c: all valid runs.

| arm | balanced | clean | swing-up [s] | upright [%] | falls | RMS theta2 [deg] | t_c mean / median / p99 / max [ms] | t_c > Ts [%] | QPs or SQP it. | driver [degC] |
|---|---|---|---|---|---|---|---|---|---|---|
| CHRONOS (ESP32), N6 | 9/10 | 8/10 | 0.58 (0.56-10.40) | 100 | 0 | 0.97 | 9.44 / 11.48 / 17.12 / 18.38 | 0.00 | 2.44 | 51-70 |
| CHRONOS (PC), N6 | 10/10 | 9/10 | 0.59 (0.56-6.90) | 100 | 0 | 1.12 | 0.32 / 0.24 / 0.91 / 1.44 | 0.00 | 2.36 | 44-70 |
| CHRONOS (PC), N40 | 9/10 | 5/10 | 0.64 (0.56-1.76) | 100 | 0 | 0.99 | 1.41 / 1.07 / 3.72 / 4.90 | 0.00 | 2.47 | 48-70 |
| acados (PC), N40 | 10/10 | 0/10 | 1.71 (1.54-2.56) | 95 | 2 | 0.95 | 2.19 / 2.20 / 5.06 / 15.13 | 0.00 | 1.00 | 50-71 |

Representative runs: CHRONOS (ESP32), N6 round 1; CHRONOS (PC), N6 round 1; CHRONOS (PC), N40 round 1; acados (PC), N40 round 2.

| round | arm | swing-up [s] | upright [%] | falls | RMS theta2 [deg] | t_c mean / max [ms] | driver start / end [degC] |
|---|---|---|---|---|---|---|---|
| 1 | CHRONOS (ESP32), N6 | 0.58 | 100 | 0 | 0.97 | 8.32 / 16.96 | 53.0 / 58.2 |
| 1 | CHRONOS (PC), N6 | 0.62 | 100 | 0 | 1.07 | 0.30 / 0.98 | 52.0 / 58.0 |
| 1 | CHRONOS (PC), N40 | 0.62 | 100 | 0 | 0.95 | 1.88 / 4.87 | 51.8 / 57.8 |
| 2 | CHRONOS (PC), N6 | 0.56 | 100 | 0 | 1.11 | 0.27 / 1.13 | 43.8 / 52.2 |
| 2 | CHRONOS (PC), N40 | 0.64 | 100 | 0 | 0.99 | 1.89 / 4.38 | 47.5 / 54.5 |
| 2 | acados (PC), N40 | 1.70 | 95 | 2 | 0.98 | 1.45 / 11.53 | 49.5 / 56.0 |
| 3 | CHRONOS (PC), N40 | 0.56 | 100 | 0 | 0.83 | 1.58 / 4.42 | 53.5 / 59.8 |
| 3 | acados (PC), N40 | 2.56 | 89 | 1 | 1.68 | 2.77 / 9.94 | 58.0 / 63.5 |
| 3 | CHRONOS (ESP32), N6 | 0.58 | 100 | 0 | 0.94 | 8.22 / 16.79 | 61.8 / 64.8 |
| 3 | CHRONOS (PC), N6 | 0.60 | 100 | 0 | 1.01 | 0.38 / 1.36 | 62.2 / 66.5 |
| 4 | acados (PC), N40 | 1.70 | 95 | 2 | 0.91 | 2.33 / 10.70 | 64.8 / 68.2 |
| 4 | CHRONOS (ESP32), N6 | 0.58 | 100 | 0 | 1.02 | 8.87 / 17.02 | 65.5 / 68.5 |
| 4 | CHRONOS (PC), N6 | 0.60 | 100 | 0 | 1.07 | 0.34 / 1.08 | 66.0 / 69.5 |
| 5 | CHRONOS (ESP32), N6 | 0.56 | 100 | 0 | 0.69 | 7.32 / 17.07 | 55.8 / 58.0 |
| 5 | CHRONOS (PC), N6 | 0.58 | 100 | 0 | 1.13 | 0.34 / 1.23 | 57.0 / 61.8 |
| 5 | CHRONOS (PC), N40 | NaN | 16 | 6 | 1.41 | 2.14 / 4.47 | 60.8 / 61.0 |
| 5 | acados (PC), N40 | 1.74 | 95 | 2 | 1.06 | 2.18 / 15.13 | 59.5 / 64.5 |
| 6 | CHRONOS (PC), N6 | 0.64 | 100 | 0 | 1.16 | 0.36 / 1.36 | 62.0 / 66.2 |
| 6 | acados (PC), N40 | 1.72 | 95 | 3 | 1.04 | 2.82 / 10.13 | 53.8 / 59.8 |
| 6 | CHRONOS (ESP32), N6 | 0.62 | 100 | 0 | 0.97 | 8.90 / 16.98 | 58.8 / 63.0 |
| 7 | CHRONOS (PC), N40 | 1.76 | 94 | 2 | 1.88 | 1.94 / 4.90 | 61.5 / 66.0 |
| 7 | acados (PC), N40 | 1.70 | 95 | 2 | 0.92 | 2.57 / 12.06 | 63.8 / 67.5 |
| 7 | CHRONOS (ESP32), N6 | 0.62 | 100 | 0 | 0.71 | 6.99 / 17.13 | 65.5 / 66.2 |
| 7 | CHRONOS (PC), N6 | 6.90 | 64 | 8 | 3.62 | 0.48 / 1.44 | 63.8 / 68.0 |
| 8 | acados (PC), N40 | 1.72 | 95 | 3 | 1.00 | 2.52 / 12.09 | 65.2 / 69.0 |
| 8 | CHRONOS (ESP32), N6 | 0.56 | 100 | 0 | 0.99 | 8.60 / 17.85 | 66.2 / 69.2 |
| 8 | CHRONOS (PC), N6 | 0.58 | 100 | 0 | 1.19 | 0.17 / 1.11 | 66.5 / 70.5 |
| 8 | CHRONOS (PC), N40 | 1.62 | 95 | 2 | 1.32 | 0.65 / 2.73 | 67.8 / 70.5 |
| 1 | acados (PC), N40 | 1.54 | 96 | 1 | 0.80 | 1.78 / 7.88 | 67.8 / 71.2 |
| 2 | CHRONOS (ESP32), N6 | 10.40 | 41 | 12 | 5.36 | 13.46 / 18.23 | 68.0 / 70.2 |
| 9 | CHRONOS (ESP32), N6 | 0.58 | 100 | 0 | 0.96 | 8.08 / 16.73 | 50.8 / 56.2 |
| 9 | CHRONOS (PC), N6 | 0.58 | 100 | 0 | 1.11 | 0.22 / 1.19 | 51.0 / 57.8 |
| 9 | CHRONOS (PC), N40 | 1.70 | 93 | 3 | 2.06 | 1.56 / 4.66 | 52.2 / 58.0 |
| 9 | acados (PC), N40 | 1.72 | 95 | 3 | 0.89 | 1.74 / 9.02 | 52.8 / 58.8 |
| 10 | CHRONOS (PC), N6 | 0.58 | 100 | 0 | 1.13 | 0.31 / 1.02 | 53.0 / 59.0 |
| 10 | CHRONOS (PC), N40 | 0.58 | 100 | 0 | 0.81 | 1.49 / 4.17 | 52.5 / 58.8 |
| 10 | acados (PC), N40 | 1.54 | 96 | 1 | 0.79 | 1.70 / 7.83 | 53.2 / 59.0 |
| 10 | CHRONOS (ESP32), N6 | NaN | 14 | 17 | 10.45 | 15.59 / 18.38 | 53.0 / 57.8 |
| 4 | CHRONOS (PC), N40 | 0.56 | 100 | 0 | 0.64 | 0.55 / 2.07 | 51.8 / 58.5 |
| 6 | CHRONOS (PC), N40 | 1.74 | 94 | 2 | 1.84 | 1.04 / 4.24 | 52.5 / 59.2 |

# Campaign "final" (04/12/2026): exclusion criteria and log

Criteria, fixed before the analysis and the same for every arm. A run is excluded only if:

1. it was physically disturbed (someone touched the pendulum or the arm);
2. it never started (homing did not reach READY, so the controller was not switched on);
3. the data link failed (samples lost, or the PC did not answer in time).

A run is never excluded because of its result. A swing-up that fails, falls or spins out counts as a failure of that
arm and stays in the statistics.

| run | arm | reason | criterion |
|---|---|---|---|
| r01 (11:27:40) | acados_pc | homing did not reach READY in 30 s; the controller never ran (no file) | 2 |
| r02_esp32_113124 | esp32 | the pendulum hit a person's hand during the run (moved to `excluded/`) | 1 |
| r04 (11:36:07) | chronos_pc | homing did not reach READY; the controller never ran (no file) | 2 |
| r06 (11:39:26) | chronos_pc | homing did not reach READY; the controller never ran (no file) | 2 |

Runs not started were repeated at the end with the same round number (r01 acados_pc at 11:45:54, r02 esp32 at
11:46:30, r04 and r06 chronos_pc later). Waits between runs: 30 s (rounds 1-2), 10 s (rounds 3-8; the driver reached
71 degC), 30 s after a cool-down below 55 degC (rounds 9-10 and the repeats). Driver temperature is in each .mat.
