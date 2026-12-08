# Embedded controller and firmware

Firmware of the ESP32-S3 and the C controller used in the experiments. The same C code (`common/`) runs on the
board, in single precision, and on the PC, in double precision, for the PC configurations of the campaign. It was
written by Alison de Oliveira Tristão and is copied here from
[AlisonTristao/furuta_pendulum_with_chronos](https://github.com/AlisonTristao/furuta_pendulum_with_chronos)
(commit `0801484`, the version used in the paper), with comments and messages translated to English. Identifiers,
file names, commands and configuration keys (`ensaio.duracao`, `fisico.L1`, ...) keep their original Portuguese names.

| path | contents |
|---|---|
| `common/` | controller shared by the board and the PC: model, CHRONOS port in C (`chronos.c`), qLPV NMPC (`qlpv_mpc.c`), estimator, acados bridge (`mpc_acados.c`), configuration (`furuta.ini`) |
| `common/acados/` | acados code generator (`gera.py`) and the generated solvers: `generated/` (N6, firmware) and `generated_N40/` (N40, used by `ext_ctl_acados_N40.exe`) |
| `firmware/` | ESP-IDF project for the ESP32-S3 (PlatformIO) |
| `pc/` | PC side of the experiments: `ext_ctl.c` (controller on the PC), `ensaio_ext.py` (one run) and `excita_sim.c` (identification test on the simulated plant) |

## Hardware

| part | |
|---|---|
| board | ESP32-S3 N16R8 (YD-ESP32-S3), native USB to the PC |
| motor | NEMA 17 stepper, 200 steps/rev, 1/16 microstepping, coupled directly to the arm |
| driver | DRV8825 |
| pendulum encoder | AS5600 magnetic encoder (I2C, 12 bits) |
| end stops | one switch at each side of the arm travel |
| driver temperature | type K thermocouple on a MAX6675 module (optional) |
| supply | 12 V, 2 A; a 7805 regulator gives 5 V to the board |

| signal | GPIO | signal | GPIO |
|---|---|---|---|
| STEP | 4 | M0 / M1 / M2 | 15 / 16 / 17 |
| DIR | 5 | end stop − / + | 10 / 11 |
| nENABLE | 6 | SDA / SCL | 8 / 9 |
| nFAULT | 7 | MAX6675 SCK / CS / SO | 12 / 13 / 14 |

The pins are defined in `firmware/components/furuta/config.h`.

## Build and flash

The firmware needs two git submodules, TraceKit (communication with the PC) and acados:

```bash
git submodule update --init embedded/firmware/components/TraceKit
git submodule update --init embedded/firmware/extern/acados
git -C embedded/firmware/extern/acados submodule update --init external/blasfeo external/hpipm
```

PlatformIO downloads the ESP-IDF toolchain (`espressif32 @ 7.0.1`) on the first build:

```bash
cd embedded/firmware
pio run              # build
pio run -t upload    # flash
```

To flash, hold BOOT, press RESET and release BOOT. `common/furuta.ini` is built into the firmware; the experiment
scripts change the keys they need at run time (`ini -set`), so the file does not have to be edited.

## Commands used by the scripts

The scripts in `experiments/` send these commands through the bridge (`experiments/btp_bridge.py`):

| command | what it does |
|---|---|
| `furuta -home` | homing on the end stops |
| `furuta -start` / `-stop` | run with the embedded controller: initial kick, swing-up and balancing / stop |
| `furuta -ext` | the board keeps the sensor and motor loop and takes the control input from the PC |
| `furuta -excita <n>` | open-loop multisine of the arm (model validation) |
| `furuta -bench` | computation time of the embedded controller, motor off |
| `furuta -status` | state of the loop |
| `ini -set key=value` / `ini -reset` | change a configuration key until the next boot / restore `furuta.ini` |
