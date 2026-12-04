# qLPV-MPC (CHRONOS) x NMPC (acados) in simulation (MATLAB)

16 seeds, 15 s, N = 40, Ts = 0.02 s, Q = [10  100   10    1], Rdu = 750. Balanced: an interval of >= 1 s with |θ2| < 0.35 rad. Capture: median (min–max) over the runs that balanced; upright and falls: median over all runs.
Computation time: wall clock of the MEX call (CHRONOS: rho + ZOH + all QPs; acados: solve()), all samples of all runs. 26.2.0.3433840 (R2026b) Update 1, PCWIN64.

CHRONOS: l_max = 5, eps_rho = 0.001 (iterative), Newton <= 100 per QP (stops at decrement < 1e-4). acados: Gauss-Newton, LM = 1, PARTIAL_CONDENSING_HPIPM (cond_N 20, BALANCE), BLASFEO X64_INTEL_HASWELL; SQP: <= 5 iterations, tol 1e-06. Generated C code compiled with -O3 -march=native -Wa,-muse-unaligned-vector-move (MinGW-w64 GCC).

| solver | balanced | capture [s] | upright [%] | falls | RMS θ2 [°] | t_c mean / median / p99 / max [ms] | t_c > Ts [%] | outer it. | inner it. |
|---|---|---|---|---|---|---|---|---|---|
| CHRONOS frozen | 5/16 | 2.98 (1.58–12.38) | 11 | 12 | 0.17 | 0.902 / 1.003 / 1.88 / 5.69 | 0.00 | 1.00 | 65.9 |
| CHRONOS warm-start | 16/16 | 1.97 (0.62–4.86) | 94 | 1 | 1.16 | 0.304 / 0.150 / 1.56 / 3.13 | 0.00 | 1.00 | 23.3 |
| CHRONOS Taylor | 16/16 | 1.89 (0.66–3.70) | 94 | 1 | 1.75 | 0.301 / 0.153 / 1.55 / 4.90 | 0.00 | 1.00 | 22.9 |
| CHRONOS iterative | 16/16 | 1.52 (1.48–1.54) | 95 | 1 | 1.34 | 0.487 / 0.153 / 5.43 / 8.00 | 0.00 | 1.52 | 38.4 |
| acados RTI | 16/16 | 2.07 (1.70–5.60) | 93 | 2 | 2.04 | 0.610 / 0.437 / 3.35 / 10.52 | 0.00 | 1.03 | 14.7 |
| acados SQP5 | 16/16 | 1.78 (1.74–3.00) | 94 | 1 | 1.89 | 2.440 / 2.148 / 8.57 / 14.29 | 0.00 | 5.00 | 57.9 |
