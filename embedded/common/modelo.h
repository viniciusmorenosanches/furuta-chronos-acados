/* Model of the Furuta pendulum: nonlinear dynamics, 8 ρ and discrete qLPV by ZOH.
 * State x = (θ1, θ2, dθ1, dθ2), θ2 = 0 upright; input u = torque on the arm [N·m]. Matrices in column order. */
#ifndef MODELO_H
#define MODELO_H

#include "real.h"

/* Physical parameters (SI). */
typedef struct {
    double m2, L1, l2, I1, I2, mu1, mu2, g;
    double I1_real, mu1_real;   /* REAL arm (motor + arm + pendulum shaft, without m2): only for the motor torque */
} fisico;

/* Lumped parameters + Ts and the velocity limit used in f_ρ. */
typedef struct {
    double alpha, beta, gamma, delta, eta, mu1, mu2, Ts, vmax;
    double alpha_r, mu1_r;   /* real arm: alpha_r = I1_real + m2 L1² (torque the stepper motor delivers) */
    double tc2;   /* dry friction on the pendulum [N·m] (only in the simulated plant; the MPC uses 0) */
    int disc;     /* discretisation of modelo_zoh/_h: MODELO_ZOH (0), MODELO_RK4, MODELO_EULER */
} modelo;

/* Discretisation of the qLPV per stage, x+ = A x + B u with u constant over the stage (M = h·[Ac Bc; 0 0]):
 * ZOH = expm(M) (exact for the frozen model); RK4 = order-4 Taylor of expm(M), which is the RK4 step of a
 * linear system (3 products 5×5 against ~7 + scalings); Euler = I + M (no product, unstable for large steps
 * in the oscillating modes). */
enum { MODELO_ZOH = 0, MODELO_EULER = 1, MODELO_RK4 = 4 };
const char *modelo_disc_nome(int disc);

modelo modelo_de_fisico(fisico f, double Ts, double vmax);

/* ẋ = f(x, u). */
void modelo_ode(const modelo *m, const double x[4], double u, double dx[4]);
/* θ̈1 that the torque u produces at state x: what the stepper motor imposes on the arm. */
double modelo_acel_braco(const modelo *m, const double x[4], double u);
/* Plant: RK4 with nsub substeps in Ts, u constant. */
void modelo_passo(const modelo *m, double x[4], double u, int nsub);
/* Plant as in the hardware: the motor imposes θ̈1 = a (constant) and the pendulum responds. RK4 with nsub substeps in h. */
void modelo_passo_acel(const modelo *m, double x[4], double a, double h, int nsub);
/* Same for the controller (estimator, delay compensation): computations in the real type (float on the ESP32), no dry friction. */
void modelo_passo_acel_ctl(const modelo *m, double x[4], double a, double h, int nsub);

/* ρ and ZOH in the controller type (real.h); the rest in double (simulated plant, estimator, delay compensation).
 * ρ = f_ρ(x) (8 of them), on the Ts scale (ρ·Ts), with dθ saturated at ±vmax. */
void modelo_rho(const modelo *m, const real x[4], real r[8]);
/* Constrained outputs of the MPC, linear in (x, u) with the ρ of state x (qLPV form, dθ saturated as in f_ρ):
 *   a   = θ̈1 imposed on the arm = Ca·x + Da·u   (1st row of the model with the virtual arm: what the firmware sends)
 *   τ   = motor torque           = Ct·x + Dt·u   (1st row of the model with the REAL arm, alpha_r and mu1_r, with that a)
 * τ = κ a + φ1 θ2 + φ3 θ̇1 + φ4 θ̇2, with κ = (alpha_r + β sin²θ2) − γ² cos²θ2 / δ (θ̈2 taken from the 2nd row). */
void modelo_saidas(const modelo *m, const real x[4], real Ca[4], real *Da, real Ct[4], real *Dt);

/* (A, B) of a stage by ZOH: A 4×4 (column), B 4. r on the Ts scale. */
void modelo_zoh(const modelo *m, const real r[8], real A[16], real B[4]);
/* Same with step h (r stays on the Ts scale): stages of different length along the horizon. */
void modelo_zoh_h(const modelo *m, const real r[8], real h, real A[16], real B[4]);

#endif
