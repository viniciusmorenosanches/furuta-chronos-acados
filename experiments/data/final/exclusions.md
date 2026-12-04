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
