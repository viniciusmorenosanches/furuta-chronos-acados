/* Floating-point type of the controller (CHRONOS, qlpv_mpc, ρ and ZOH of the model).
 * PC: double. ESP32: float (-DREAL_FLOAT), because the ESP32 only has a single-precision FPU (double is emulated,
 * ~10-20× slower). With float, compile with -Werror=double-promotion: no computation of the controller may go back
 * to double (the literal 0.5 promotes: use (real)0.5). <tgmath.h>: sqrt, exp, log... in the type of the argument. */
#ifndef REAL_H
#define REAL_H

#include <tgmath.h>

#ifdef REAL_FLOAT
typedef float real;
#define REAL_MIN_PASSO 1e-30f   /* smallest step of the line search */
#else
typedef double real;
#define REAL_MIN_PASSO 1e-300
#endif

#endif
