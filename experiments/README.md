# Experiments on the real pendulum (Sec. 5 of the paper)

Campaign done at UFSC on 04/12/2026: 4 configurations x 10 interleaved rounds = 40 valid runs, in
`data/final/`. Results: `results/exp_summary.md`, `results/exp_table.tex` (Table 4), figures `exp_states`,
`exp_timing`, `exp_temp`.

| arm | where the NMPC runs | problem |
|---|---|---|
| `esp32` | CHRONOS (C port, float) on the ESP32-S3 | firmware N6: 6 stages of variable length over 0.8 s, Q = diag(10,500,5,1), Rdu 1600, peso_exp 1.5, iterative (l_max 5), **no** a/tau output constraints |
| `chronos_pc6` | CHRONOS (C port, double) on the laptop | the same N6 problem |
| `chronos_pc` | CHRONOS (C port, double) on the laptop | Sec. 4 problem (N40): Q = diag(10,100,10,1), Rdu 750, a_max 300, tau_max 0.41 |
| `acados_pc` | acados RTI (1 SQP iteration, HPIPM) on the laptop | the same N40 problem |

In the PC arms the firmware runs the sensor/motor loop and sends the state at each sample (`furuta -ext`); the
laptop returns the control input, which the board applies at the next sample, as the embedded NMPC does (round
trip 3-5 ms on average, 15 ms at most).

Why not acados on the ESP32: creating the solver needs a contiguous block of 177 kB with N6 (largest free block of
internal RAM: 164 kB, measured on the board) and about 1.37 MB with N40; the board has no double-precision FPU.
Placing it in the PSRAM was not attempted. acados with the N6 problem did not swing the pendulum up (RTI and SQP 5).
Why N6 on the ESP32: bench of N40 on the board, warm-start 9.6 ms mean / 78 of 1500 samples above Ts and divergence
in float; iterative 53.5 ms mean.

## Results (40 runs)

| | ESP32 N6 | PC N6 | PC N40 | acados N40 |
|---|---|---|---|---|
| balanced | 9/10 | 10/10 | 9/10 | 10/10 |
| clean swing-up (no exit) | 8/10 | 9/10 | 5/10 | 0/10 |
| swing-up time (median) | 0.58 s | 0.59 s | 0.64 s | 1.71 s |
| t_c mean / max | 9.44 / 18.4 ms | 0.32 / 1.4 ms | 1.41 / 4.9 ms | 2.19 / 15.1 ms |

Reporting rule agreed for the paper: success rates over all valid runs, other metrics over the balanced runs,
figures show the run with the median swing-up time of each arm. Runs were excluded only if they never started
(homing failed) or the pendulum was touched, and were repeated: see `data/final/exclusions.md`.

Extra: `data/disturbance/` holds a 30 s ESP32 run with manual taps on the balanced pendulum (take 2 is the one in
the video). `data/test*` are the preliminary runs of the same day (firmware settings being fixed).

## Lessons from the lab day (read before running)

- **`ini -reset` restores bad defaults** for this experiment: `ensaio.lado=-1`, `mpc.a_max=300`,
  `mpc.tau_max=0.41`. With the hard a/tau bounds the firmware swing-up fails. `run_campaign.py` sets
  `mpc.a_max=0 mpc.tau_max=0 ensaio.lado=1` for the N6 arms (0 disables the bound).
- `sim.degrau_graus` is the 45 deg step of the arm reference at half the run; only the embedded firmware applies it
  (not `-ext`). Set it to 0 for a pure regulation test.
- The embedded controller has no integral action: after the step the arm settles at 50-64 % of the reference.
- The fastest swing-up uses almost the whole arm travel (|theta1| up to 1.36 rad vs 1.35 rad limit); this caused the
  few CHRONOS failures. The driver heats up (44-71 C during the campaign); the motor seemed to work better warm.
- TraceView holding COM6 gives "Acesso negado": disconnect it before `btp_bridge.py COM6`.
- The bridge session drops after ~1 h idle (empty replies, "list index out of range"): restart `btp_bridge.py`.
- Homing sometimes does not reach READY in 30 s: the run is not started; repeat it.

## How to run

1. Plug the board (native USB). `python experiments/btp_bridge.py COM6` (keep it running).
2. `python experiments/run_campaign.py check`: executables, bridge and `furuta -status`.
3. One test run per arm: `python experiments/run_campaign.py run --runs 1 --tag test`.
4. Campaign: `python experiments/run_campaign.py run --runs 10 --tag <tag>` (default arms
   `esp32,chronos_pc6,chronos_pc,acados_pc`, order rotated each round). Before each run the pendulum must hang
   still; the script waits for Enter (or `--auto 40`). Resume with `--start <round>` and the same tag.
   `--dry-run` prints the settings of each arm.
5. `matlab -batch "make_experiment_figures('<tag>')"`: figures in `paper/LPVS27_Furuta_CHRONOS/img` (+ png in
   `results/`), `results/exp_table.tex` and `results/exp_summary.md`.
6. Video: `python experiments/make_video.py --video {1,2,3}` syncs the phone videos in `video/` with the runs (by the
   frame where the pendulum passes horizontal) and draws the curves; `python experiments/make_film.py` adds the title
   cards and the paper figures. The phone videos are not in git (too large): ask for `primeiro_video.mp4`,
   `segundo_video.mp4` and `perturbacao.mp4` and put them in `video/`. Python packages:
   `pip install numpy scipy matplotlib opencv-python imageio-ffmpeg pillow pymupdf`. `make_film.py` uses the Segoe UI
   fonts of Windows and the paper figures in `paper/LPVS27_Furuta_CHRONOS/img` (paths at the top of the script).
   The sync of a new video is the `SYNC` table of `make_video.py`: video file, run file and the frame where the
   pendulum passes horizontal on the way up.

Data: `experiments/data/<tag>/` (one `.mat` per run and `runs.csv`, with the driver temperature at start/end).

Firmware: Alison's repo, branch `acados` (cloned in `external/`, not in git). If `furuta -ext_cfg 0` is unknown,
flash it (PlatformIO, `C:\git\furuta\firmware`, `pio run -t upload` with BOOT held at reset).

## Rebuilding the PC executables

`ext_ctl.exe` (CHRONOS), `ext_ctl_acados.exe` (acados N6, from `comum/acados/gerado`) and
`ext_ctl_acados_N40.exe`, built with MinGW-w64 GCC 14.2, `-O3 -march=native` and acados v0.6.0 (BLASFEO AVX2):

```
export PATH=/c/ProgramData/MATLAB/SupportPackages/R2026b/3P.instrset/mingw_w64.instrset/bin:$PATH
cd external/furuta_pendulum_with_chronos/ensaio_real
mingw32-make -B ext_ctl.exe ext_ctl_acados_N40.exe ACADOS=../../acados \
  "CFLAGS=-O3 -march=native -Wa,-muse-unaligned-vector-move -std=c99 -Wall -Wextra -I../comum"
```
