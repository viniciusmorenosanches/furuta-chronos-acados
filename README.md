# Real-time nonlinear MPC with CHRONOS on a low-cost Furuta pendulum

Code and data of the paper

> A. de O. Tristão, V. M. Sanches, B. O. Fonseca, A. M. Borrell and M. M. Morato,
> *Real-time Nonlinear MPC using CHRONOS: A Low-cost Furuta Pendulum Experimental Benchmark*,
> submitted to IFAC LPVS 2027.

Video of the experiments: <https://youtu.be/_iGiElRxhYE>.

The swing-up and balancing of a Furuta pendulum is solved by a quasi-LPV (qLPV) nonlinear MPC with the
[CHRONOS](https://github.com/arielmb94/CHRONOS-MPC) interior-point solver and compared with an NMPC solved by
[acados](https://github.com/acados/acados), first in simulation (MATLAB) and then on a pendulum built around an
ESP32-S3 and a stepper motor. On the board, CHRONOS runs embedded in single precision; acados, which does not fit
in the memory of the ESP32-S3, runs on a PC in the loop.

## Layout

| path | contents |
|---|---|
| `config/furuta_config.m` | all parameters of the simulation study: pendulum, MPC problem, solver options, plant |
| `model/` | pendulum model: scheduling functions, exact ZOH, nonlinear ODE, constrained outputs |
| `chronos/` | qLPV NMPC with CHRONOS: problem build, controller step with the four scheduling estimates, C code generation |
| `acados/` | NMPC with acados: OCP, controller class and installer |
| `sim/` | closed-loop simulation of the embedded loop and metrics |
| `compare_chronos_acados.m` | simulation study |
| `make_paper_figures.m` | simulation figures |
| `make_experiment_figures.m` | figures and table of the experiments |
| `make_validation_figure.m` | model identification and validation |
| `embedded/` | firmware of the ESP32-S3 and the C controller shared by the board and the PC ([embedded/README.md](embedded/README.md)) |
| `experiments/` | scripts that run the experiments, and the recorded data |
| `results/` | figures, tables and summaries |

## Requirements

- MATLAB with MATLAB Coder and the Control System Toolbox, and a C compiler for `mex`. Tested with R2026b and
  MinGW-w64 GCC 14.2 on Windows 11.
- CHRONOS and acados v0.6.0 in `external/`:

  ```bash
  git clone https://github.com/arielmb94/CHRONOS-MPC external/CHRONOS-MPC
  git -C external/CHRONOS-MPC checkout fdb0e84
  git clone --branch v0.6.0 --depth 1 https://github.com/acados/acados external/acados
  git -C external/acados submodule update --init --depth 1 external/blasfeo external/hpipm external/jsonlab
  ```

  then, in MATLAB, `setup_furuta` and `install_acados` (builds acados with CMake and downloads CasADi).
- For the experiments: the hardware, [PlatformIO](https://platformio.org/) and Python 3 with `numpy`, `scipy` and
  `pyserial`.

`setup_furuta` puts everything on the path; run it once per MATLAB session.

## Reproducing the results

### Figures from the recorded data

No hardware and no acados needed:

```matlab
setup_furuta
make_experiment_figures('final')   % experiment figures, results/exp_table.tex, results/exp_summary.md
make_validation_figure             % model validation figure, results/validation_summary.md
```

### Simulation study

```matlab
setup_furuta
compare_chronos_acados   % generates both solvers and runs 16 initial conditions per controller (10-15 min)
make_paper_figures       % simulation figures of the paper
```

The tables go to `results/comparison.md` and `results/table.tex`. The options (number of seeds, CHRONOS methods,
whether to regenerate the code) are at the top of `compare_chronos_acados.m`. Computation times were measured on
one core of an Intel Core 7 240H and change with the machine.

The generated code is compiled with `-O3 -march=native` (`cfg.build.cflags` in `config/furuta_config.m`). The extra
flag `-Wa,-muse-unaligned-vector-move` works around a MinGW-w64 bug with AVX; with another compiler or CPU, set
`cfg.build.cflags = ''` if the build fails.

### Experiments on the real pendulum

1. Build the pendulum and flash the firmware: see [embedded/README.md](embedded/README.md).
2. Build the controllers that run on the PC (MinGW-w64, acados built by `install_acados`):

   ```bash
   cd embedded/pc
   mingw32-make ext_ctl.exe ext_ctl_acados_N40.exe ACADOS=../../external/acados \
     "CFLAGS=-O3 -march=native -Wa,-muse-unaligned-vector-move -std=c99 -Wall -Wextra -I../common"
   ```

3. Connect the board through its native USB port and start the bridge between the scripts and the board (keep it
   running):

   ```bash
   python experiments/btp_bridge.py COM6
   ```

4. Check the executables, the bridge and the board: `python experiments/run_campaign.py check`.
5. Run the campaign:

   ```bash
   python experiments/run_campaign.py run --runs 10 --tag my_campaign
   ```

   Each round runs the four configurations below, in an order that rotates every round. Before each run the
   pendulum must hang still: the script waits for Enter, or `--auto <s>` seconds. On Windows the USB link sometimes
   drops after a run; `--fresh-bridge COM6` starts a new bridge for every run (then skip step 3).
6. `make_experiment_figures('my_campaign')` in MATLAB.

| configuration | where the NMPC runs | problem |
|---|---|---|
| `esp32` | CHRONOS on the ESP32-S3 (float) | N6: 6 stages of increasing length over 0.8 s |
| `chronos_pc6` | CHRONOS on the PC (double) | the same N6 problem |
| `chronos_pc` | CHRONOS on the PC | N40 problem of the simulation study |
| `acados_pc` | acados RTI on the PC | N40 problem of the simulation study |

In the PC configurations the board keeps the sensor and motor loop, sends the state at each sample and applies
the control input received from the PC at the next sample, as the embedded controller does.

Other scripts:

- `python experiments/run_validation.py --runs 3`: open-loop multisine of the arm with the pendulum hanging, for
  `make_validation_figure`;
- `python experiments/bench_esp32.py`: computation time of the embedded controller on the board, motor off.

Practical notes:

- the homing sometimes does not reach READY in 30 s; the run is then not started and can simply be repeated;
- the bridge loses the session after about one hour idle: restart it;
- the board talks to one client at a time, so close any other serial terminal before starting the bridge.

## Data

`experiments/data/<tag>/` holds one `.mat` file per run and `runs.csv` with the metrics of each run and the
temperature of the motor driver.

| folder | contents |
|---|---|
| `final/` | the campaign of the paper: 40 valid runs, exclusion criteria and log in `exclusions.md` |
| `disturbance/` | embedded CHRONOS with manual taps on the balanced pendulum (shown in the video only) |
| `validation/` | multisine test used to validate the model |
| `bench_2026-12-04.txt` | output of the computation-time bench on the board |

Each run, sampled at Ts = 20 ms, has:

| field | meaning |
|---|---|
| `t` | time [s] |
| `theta1`, `dtheta1` | arm angle [rad] and velocity [rad/s] |
| `theta2`, `dtheta2` | pendulum angle (0 = hanging) and velocity |
| `theta2_ctl`, `dtheta2_ctl` | pendulum state seen by the controller (0 = upright, not wrapped) |
| `u`, `a` | control input (virtual torque, N m) and arm acceleration sent to the stepper [rad/s²] |
| `n_qp`, `n_it` | QPs and Newton iterations in the sample |
| `t_calc_ms` | computation time of the NMPC [ms] |
| `atraso_ms`, `atrasados` | round-trip delay of the PC configurations [ms] and samples that arrived late |
| `config_placa`, `pares` | board configuration and the settings changed for the run |
| `temp_driver_ini`, `temp_driver_fim` | driver temperature at the start and end of the run [°C] |

## License

MIT, see [LICENSE](LICENSE). CHRONOS, acados and TraceKit keep their own licenses.
