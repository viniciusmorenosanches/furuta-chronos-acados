# Notes for the paper (simulation study)

Points from the MATLAB simulation to use in *Real-time Nonlinear MPC Benchmark using CHRONOS:
A Low-cost Furuta Pendulum Experimental Validation*. The numbers come from
`results/comparison.md` (16 seeds × 15 s, same plant, same controller loop, same problem).

## 0. Results (both codes compiled with `-O3 -march=native`)

| controller | balanced | capture [s] | upright | RMS θ2 | t_c mean / **median** / p99 / max [ms] | QPs / sample |
|---|---|---|---|---|---|---|
| CHRONOS frozen | 5/16 | 2.98 | 11 % | 0.17° (5 runs) | 0.90 / 1.00 / 1.88 / 5.7 | 1 |
| CHRONOS warm-start | 16/16 | 1.97 (0.62–4.86) | 94 % | 1.16° | **0.30** / **0.15** / 1.56 / 3.1 | 1 |
| CHRONOS Taylor | 16/16 | 1.89 (0.66–3.70) | 94 % | 1.75° | **0.30** / **0.15** / 1.55 / 4.9 | 1 |
| CHRONOS iterative | 16/16 | **1.52** (1.48–1.54) | 95 % | 1.34° | 0.49 / **0.15** / 5.43 / 8.0 | 1.52 |
| acados RTI | 16/16 | 2.07 (1.70–5.60) | 93 % | 2.04° | 0.61 / 0.44 / 3.35 / 10.5 | 1.03 |
| acados SQP5 | 16/16 | 1.78 (1.74–3.00) | 94 % | 1.89° | 2.44 / 2.15 / 8.57 / 14.3 | 5 |

Quick reading:

- **Balancing** (median, ~80 % of the samples): CHRONOS takes ~0.15 ms per sample and
  acados RTI ~0.44 ms, about **2.9× faster**.
- **Mean over the whole run:**
  - CHRONOS warm-start and Taylor are ~2× faster than acados RTI, with a smaller p99;
  - CHRONOS iterative is ~1.25× faster, but its p99 is higher (5.4 vs 3.4 ms) because it
    solves up to 5 QPs during the swing-up.
- **Control quality:** CHRONOS iterative gives the fastest and most repeatable swing-up.
- **Frozen** does not hold the pendulum, as reported in the paper.
- **Real time:** no controller exceeded Ts = 20 ms in any sample.

## 1. What is compared, and why it is fair

- **Same optimisation problem** in both solvers (Sec. 5.1, Table 3):
  - N = 40, Ts = 20 ms;
  - Q = diag(10, 100, 10, 1), R_Δu = 750, |u| ≤ 2.5;
  - DLQR terminal cost;
  - the same L1 slack weights on θ1, the velocities, a and τ.
- **Same plant and closed loop**: acceleration-commanded stepper with the 1 kHz firmware loop,
  one-period delay, 20 ms delay compensation, dθ2 estimator and initial kick. Only the NMPC
  block changes.
- **Different model, by design.** This is the point of the comparison:
  - CHRONOS uses the exact qLPV embedding (8 scheduling parameters, exact ZOH per stage);
  - acados uses the nonlinear model with RK4.
- **acados is used the way a competent user would use it:**
  - SQP_RTI, the real-time mode, plus a 5-iteration SQP;
  - Gauss-Newton, Levenberg-Marquardt tuned by a sweep;
  - partial condensing tuned by a sweep (cond_N = 20);
  - HPIPM BALANCE;
  - BLASFEO built for the CPU (X64_INTEL_HASWELL, AVX2/FMA) with HPIPM AVX.
- **Both generated codes use the same compiler flags**: MinGW-w64 GCC 14.2 with
  `-O3 -march=native` (plus `-Wa,-muse-unaligned-vector-move`, see §6).
- **Tolerances are each method's own**: CHRONOS stops on the Newton decrement (1e-4); acados
  SQP uses tol 1e-6, and RTI has no tolerance (one QP).
- **Timing** is the wall clock of the MEX call:
  - CHRONOS: ρ trajectory, ZOH, outputs and all QPs;
  - acados: `solve()`, plus the cold restart when the QP fails;
  - 1 core of a laptop CPU (Intel Core 7 240H).

  Absolute numbers vary by about ±20 % between sessions. The ratios are stable.
- **Remaining biases.** Both are small and documented:
  - acados solves a slightly richer model (nonlinear), so it does more work per QP by
    construction;
  - CHRONOS's linear algebra is plain C from MATLAB Coder, with no BLAS, so it gains less
    from hand-tuned kernels than HPIPM does.

## 2. Why CHRONOS can be faster than acados here

- One qLPV QP is a convex QP with fixed structure. There is no sensitivity or Jacobian
  evaluation of a nonlinear model; the ZOH of a 5×5 matrix per stage replaces it.
- When the pendulum is balancing, the ρ trajectory barely changes. Warm-start and Taylor then
  need one QP of ~15–20 Newton steps, and iterative converges after 1 QP (‖ΔP‖∞ < 1e-3).
- acados RTI also solves one QP per sample, but it linearises the nonlinear model and
  condenses it every sample.
- The extra cost of the iterative method appears only during the swing-up, where it takes up
  to 5 QPs. That is where its p99 comes from.

## 3. Results to state

- See the table above.
- Median t_c is the steady-state (balancing) regime, about 80 % of the samples.
- Mean, p99 and max t_c include the swing-up.
- No controller exceeded Ts = 20 ms in any sample.
- Frozen does not stabilise the pendulum (5/16 runs balanced briefly, 11 % upright). This
  agrees with the paper.
- The iterative method gives the fastest and most repeatable swing-up: 1.48–1.54 s across
  seeds, against 1.70–5.60 s for acados RTI.

## 4. The Newton iteration cap of CHRONOS (max_iter = 100, not the default 10)

- In canonical CHRONOS, generic/custom constraints (here a and τ) are **soft**, with
  feasibility slacks. In the C port used on the ESP32 (`comum/chronos.c`), output constraints
  are **hard**.
- With heavily weighted soft constraints (q_a = 1e3, q_τ = 1e5), the log-barrier needs more
  Newton steps:
  - with a cap of 10 the QP does not converge and the pendulum falls;
  - without a/τ in the QP, 10 is enough;
  - the C simulator with hard outputs always uses its 10 and works.
- With a cap of 30, iterative works, but warm-start and Taylor still fail.
- Newton stops on the decrement long before 100 (the mean is ~23 per QP). The cap only avoids
  truncating hard QPs, so it does not inflate the timing.
- Suggestion for the paper: one sentence saying that soft actuator constraints need a larger
  iteration budget than hard ones in the barrier method.

## 5. The Taylor method: the text of Sec. 3.4 does not match Morato's method

Source checked: M. M. Morato's PhD thesis, Sec. 3.6, *Approach (iv): Taylor-based
extrapolation scheme*, Eqs. (3.36)–(3.45) and Algorithm 1. The section is the thesis version of
Morato, Normey-Rico and Sename, IEEE TAC 68(6):3182–3193, 2023 (DOI 10.1109/TAC.2022.3183534).

Morato's recursion is Eqs. (3.39)–(3.40), with the Jacobian frozen at k (Assumption 3):

  ρ̂(k+j|k) = ρ̂(k+j−1|k−1) + ∇f(k) · Δx(k+j−1),   Δx(k+j−1) = x(k+j) − x(k+j−1)

Its three ingredients:

- **Base: the previous estimate of the preceding stage, ρ̂(k+j−1|k−1).**
  - The previous vector P̂_{k−1} is *not shifted*; only its first entry is replaced by the
    measured ρ(k) (Eq. 3.44, Γ = [0 I … I], Λ = [I 0 … 0]).
- **Increment: the one-step increment of consecutive predicted states,** not the error
  between the measurement and the prediction.
- **Final step:** the result is clipped to the scheduling set P (Remark 14).

Our code follows this, as does `compute_scheduling_taylor_recursive.m` (CHRONOS branch
`lpv_scheduling_functions`, which produced Table 2):

  ρ_j = sat(f(s_{j−1}) + J_k (s_{j−1} − s_{j−2})),  s_i = x̂(k−1+i|k−1),  s_0 = x(k)

The paper's text (Sec. 3.4) differs in two ways:

1. It defines Δx(k+j) := x(k) − x(k+j|k−1). This is a measurement-to-prediction error, not a
   step increment.
2. It uses the shifted base ρ(k+j|k−1).

Taken literally, ρ(k+j|k−1) + J_k(x(k) − x(k+j|k−1)) ≈ f(x(k)) for every j, i.e. the
**frozen** method, which fails on this plant.

**The text is wrong, not the code.** Suggested wording:

> ρ̂(k+j|k) = sat_P( ρ̂(k+j−1|k−1) + σ_k Δx̂(k+j−1) ),  Δx̂(k+j−1) = x̂(k+j|k−1) − x̂(k+j−1|k−1),
> with ρ̂(k|k−1) := ρ(k) and σ_k = ∂f/∂x evaluated at x(k), j = 1, …, Np−1.

There is one minor implementation difference, which does not need to be in the paper:

- Morato builds the state increments from a fresh rollout from x(k) with the shifted input
  sequence (Eqs. 3.42 and 3.8). The first increment is the measured Δx(k) (Eq. 3.45).
- The CHRONOS code (and ours) reuses the previous prediction directly, so it saves one
  rollout.

## 6. Compiler flags (fairness detail worth a footnote)

- MATLAB Coder compiles MEX files with `-O2` and no AVX by default. acados's linear algebra
  (BLASFEO/HPIPM) was built with hand-written AVX2/FMA kernels. To compare like with like, both
  generated codes were compiled with `-O3 -march=native`.
- **Effect:**
  - CHRONOS mean t_c drops by ~33 % (iterative 0.73 → 0.49 ms; warm-start 0.45 → 0.30 ms);
  - acados is unchanged within noise, since its heavy work was already in the AVX2 kernels;
  - closed-loop results (captures, iterations) are bit-identical; only the timing changes.
- **Windows/MinGW caveat:**
  - With `-march=native`, GCC can emit aligned 32-byte AVX moves to a stack that is only
    16-byte aligned on Win64 (a long-standing GCC bug). The acados solver then crashed at
    creation.
  - `-Wa,-muse-unaligned-vector-move` (binutils ≥ 2.38) fixes it by turning aligned moves into
    unaligned ones, at no measurable cost.
  - On Linux this flag is not needed.
- **On the ESP32 this does not apply:** both use their own toolchain flags there.

## 7. acados RTI tuning (sweep, 4 seeds × 15 s)

| setting | capture | upright | mean t_c |
|---|---|---|---|
| LM 10 | 3.28 s | 86 % | 0.91 ms |
| **LM 1** (chosen) | 1.81 s | 94 % | 0.80 ms |
| LM 0.1 | 2.32 s | 95 % | 1.23 ms |
| cond_N = N (no condensing) | – | – | 0.80 ms |
| **cond_N 20** (chosen, with LM 1) | 2.03 s | 93 % | 0.63 ms |
| cond_N 10 | – | – | 1.16 ms |
| cond_N 5 | – | 85 % | 0.69 ms |
| FULL_CONDENSING_HPIPM | QP fails (MINSTEP) every sample | | |
| hpipm_mode SPEED | – | 68 % | – |

These sweep values were measured with the default `-O2` build of the acados generated code.

## 8. Simulation vs paper vs bench

- The simulation solves the **paper's problem** (Sec. 5.1). The controller currently on the
  bench is a different one, so the simulation does not reproduce it:
  - Np = 6 with move blocking;
  - Q = (10, 500, 5, 1), R_Δu = 1600;
  - exponential stage weights;
  - hard a/τ.
- **Physical parameters** are the ones measured on 01/12/2026:
  - L1 = 73 mm, m2 = 13.3 g, l2 = 84 mm, I2 = 3.3e-5 kg m²;
  - μ2 = 3e-4 in the MPC model, 1.2e-4 in the plant.
- **Left out of the simulated plant by default:** dry friction, encoder and step quantisation,
  table tilt and missed steps. The simulation is therefore easier than the real system.
