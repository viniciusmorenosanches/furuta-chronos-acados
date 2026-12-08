/* qLPV NMPC of the Furuta pendulum with CHRONOS in C:
 * ZOH model with the stage-averaged ρ, iterative estimate of the ρ trajectory (up to l_max QPs, ‖ΔP‖∞ < eps_rho),
 * optional DLQR terminal cost.
 *
 * At each QP of the ρ loop the CHRONOS iterate starts from u = su = U (the last U of the loop; at the 1st QP, the
 * previous U shifted) and s = rollout of U with the dynamics of the QP, with the slacks recomputed (reinit_slacks).
 * This is the 'icit_chronos' controller of qlpv_nn_furuta (python/nmpc), used as the reference in the validation. */
#ifndef QLPV_MPC_H
#define QLPV_MPC_H

#include "chronos.h"
#include "modelo.h"

/* Configuration and prediction in the controller type (real.h: double on the PC, float on the ESP32); state and u in double. */
typedef struct {
    int Np;
    real Q[4], Rdu;
    real u_min, u_max, du_min, du_max;
    real theta1_min, theta1_max;     /* soft constraint on θ1 */
    real dtheta_max;                 /* soft constraint on |dθ1|, |dθ2| */
    real qv_theta1, qv_dtheta, BIG;  /* L1 weights of the slacks; BIG = "no bound" on θ2 */
    real peso_exp;                   /* α: weight of stage k = exp(α((k+1)/N - 1)); 0 = uniform */
    real peso_exp_estados[4];        /* 1 = the state gets the exponential weight, 0 = constant weight */
    real horizonte;                  /* > Np·Ts: the step of stage k grows linearly, h_k = Ts + k·inc, until they add up to
                                        horizonte [s] (u constant in each stage = move blocking); 0 = uniform */
    int discretizacao;                 /* prediction A, B per stage: MODELO_ZOH (expm, default), MODELO_RK4, MODELO_EULER */
    int rho_avg;                       /* 1: stage-averaged ρ (trapezoid) */
    int terminal_dlqr;                 /* 1: DLQR terminal cost at the upright position */
    real Ru_lqr;
    int l_max;                         /* CHRONOS: QPs of the ρ loop; acados: SQP iterations */
    real eps_rho;
    chronos_opcoes op;
    int solver;                        /* MPC_CHRONOS (qLPV) or MPC_ACADOS (full nonlinear, mpc_acados.h) */
    real acados_tol;                   /* acados: KKT tolerance of the SQP */
    real acados_lm;                    /* acados: Levenberg-Marquardt regularisation of the Hessian */
    real tau_max;                      /* |real motor torque| <= tau_max [N·m], hard in the QP (modelo_saidas); 0 = none */
    real a_max;                        /* |commanded θ̈1| <= a_max [rad/s²], hard in the QP; 0 = none */
} mpc_config;

enum { MPC_CHRONOS = 0, MPC_ACADOS = 1 };

/* Configuration of the paper. */
mpc_config mpc_config_artigo(void);

typedef struct {
    int n_qp, n_it;        /* QPs of the ρ loop and summed Newton iterations */
    real dP;             /* ‖T(P) - P‖∞ of the last QP */
    int convergiu, finito;
    int cortado;           /* 1: the ρ loop stopped because of the time budget */
} mpc_info;

typedef struct mpc mpc;

mpc *mpc_cria(const mpc_config *cfg, const modelo *m, const double x0[4], double u_prev);
void mpc_libera(mpc *c);

/* One step: measured x, ref (4, constant over the horizon). Returns the torque u (saturated; 0 if not finite). */
double mpc_passo(mpc *c, const double x[4], const double ref[4], mpc_info *info);

/* Prediction of the last step: U (Np) and s (4×Np, column k = x(k+1|k)). */
const real *mpc_U(const mpc *c);
const real *mpc_S(const mpc *c);
/* Input of the last mpc_passo: x, ref and the previous u it used (analysis: run another MPC on the same state). */
void mpc_ultima_entrada(const mpc *c, real x[4], real ref[4], real *u_prev);
/* acados backend (mpc.solver = acados; NULL with CHRONOS). */
struct mpc_acados *mpc_ac(const mpc *c);
/* Terminal matrix in use (4×4, column; zeros without terminal cost). */
const real *mpc_P_terminal(const mpc *c);
/* Time budget per step (embedded): after each QP, it only runs another one if the time spent plus that of the last
 * QP fits in orcamento_us. relogio_us: clock in µs; NULL switches it off. */
void mpc_orcamento(mpc *c, long long (*relogio_us)(void), long long orcamento_us);

#endif
