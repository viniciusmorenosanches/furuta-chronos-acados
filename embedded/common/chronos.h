/* CHRONOS in C: port of the canonical solver (github.com/arielmb94/CHRONOS-MPC, commit 8bfab7c,
 * matlab/external/CHRONOS-MPC/solver/mpc_solve.m), restricted to the ingredients of the qLPV NMPC of the Furuta:
 *
 *   dynamics     s_{k+1} = A_k s_k + B_k u_k   (A_k, B_k per stage: qLPV)
 *   cost         state tracking (y = s, weight Qe), Δu (Rdu), terminal 2P (DLQR; P = 0 switches it off)
 *   constraints  hard u and Δu; soft states (L1 slack, weight qv); hard outputs y = C_k s + D_k u (optional)
 *
 * Each constraint ingredient is switched on/off like the has_* of the original. Same variables (s, su, u per
 * stage), same Riccati recursion (riccati_KKT_du.m), same step search and same stopping criterion.
 * Matrices in column order (as in MATLAB); "page" k of a 3D array = contiguous block k.
 *
 * Not ported (not used in the project): control cost, outputs y ≠ s, custom costs and constraints,
 * known inputs d. */
#ifndef CHRONOS_H
#define CHRONOS_H

#ifdef _WIN32
#define CHRONOS_API __declspec(dllexport)
#else
#define CHRONOS_API
#endif

#include "real.h"

typedef struct chronos chronos;

/* Solver options (init_mpc.m): t = 50, Beta = 0.75, min_l = 1e-6, eps = 1e-4, max_iter = 10,
 * slack_epsilon = 1e-3, eps_thknv = 1e-6. */
typedef struct {
    real t, Beta, min_l, eps, slack_epsilon, eps_thknv;
    int max_iter;
} chronos_opcoes;

/* Constraints on/off (always with both bounds, min and max). */
typedef struct {
    int estado;   /* s_min <= s <= s_max, soft (qv_min, qv_max) */
    int u;        /* u_min <= u <= u_max, hard */
    int du;       /* du_min <= Δu <= du_max, hard */
    int ny;       /* outputs y = C s + D u per stage (qLPV), y_min <= y <= y_max, hard; 0 = none. See chronos_saida. */
} chronos_restricoes;

CHRONOS_API chronos_opcoes chronos_opcoes_padrao(void);

#ifdef CHRONOS_PERFIL
/* Timing profile (furuta -bench on the firmware): chronos_relogio returns an increasing counter (CPU cycles on the
 * ESP32; NULL = off, only one test per stage) and chronos_perfil accumulates the difference per stage:
 *   QP (CHRONOS): 0 grad, 1 equality residuals, 2 inequality residuals, 3 KKT elements, 4 Riccati, 5 slacks,
 *                 6 lambda2, 7 line search, 8 get_variables
 *   qlpv_mpc:     9 prediction (A, B per stage: ZOH/RK4/Euler), 10 rollout + initial slacks, 11 update of the ρ,
 *                 12 warm start (shifts the previous prediction + initial ρ)
 *   controller:   13 dθ2 estimator, 14 delay compensation */
#define CHRONOS_NPERFIL 16
extern unsigned (*chronos_relogio)(void);
extern long long chronos_perfil[CHRONOS_NPERFIL];
#define CHRONOS_T(i, expr)                                                    \
    do {                                                                      \
        unsigned (*r_)(void) = chronos_relogio;                               \
        if (r_) {                                                             \
            unsigned t_ = r_();                                               \
            expr;                                                             \
            chronos_perfil[i] += (unsigned)(r_() - t_);                       \
        } else {                                                              \
            expr;                                                             \
        }                                                                     \
    } while (0)
#else
#define CHRONOS_T(i, expr) expr
#endif

/* Creates the problem. Qe (nx×nx), Rdu (nu×nu), P (nx×nx, terminal; NULL = no terminal cost).
 * Bounds: vectors of size nx (state, qv) and nu (u, Δu); NULL for those switched off. */
CHRONOS_API chronos *chronos_cria(int nx, int nu, int N, chronos_opcoes op, chronos_restricoes rs,
                                  const real *Qe, const real *Rdu, const real *P,
                                  const real *s_min, const real *s_max,
                                  const real *qv_min, const real *qv_max,
                                  const real *u_min, const real *u_max,
                                  const real *du_min, const real *du_max);
CHRONOS_API void chronos_libera(chronos *c);

/* update_mpc_dynamics: A (nx×nx×N), B (nx×nu×N), page k = stage k. */
CHRONOS_API void chronos_dinamica(chronos *c, const real *A, const real *B);
/* Tracking weight per stage and state (nx×N, column k = stage k, the last one is the terminal; default 1).
 * Element (i, j) of Qe at stage k is multiplied by sqrt(w_ik w_jk). */
CHRONOS_API void chronos_peso_estagio(chronos *c, const real *w);
/* Output constraint (rs.ny > 0): y = C s + D u on the (state, input) pair of each stage, y_min <= y <= y_max.
 * C (ny×nx×N), D (ny×nu×N), page k = stage k, with the same convention as A and B: on page 0, s = s_prev (the
 * measured state) and u = u_0; on page k >= 1, s = predicted x(k|k-1) and u = u_k. The bounds hold at every stage and
 * must be set before chronos_inicializa. No terminal page (the last state has no input). */
CHRONOS_API void chronos_saida(chronos *c, const real *C, const real *D);
CHRONOS_API void chronos_saida_limites(chronos *c, const real *y_min, const real *y_max);
/* update_mpc_ter_ingredients: replaces P (nx×nx); P = 0 switches the terminal cost off. */
CHRONOS_API void chronos_terminal(chronos *c, const real *P);

/* build_chronos_mpc: initial guess (rollstates with u = saturated u_prev) and initial slacks. */
CHRONOS_API void chronos_inicializa(chronos *c, const real *s_prev, const real *u_prev);
/* initialize_inequality_slacks (reinit_slacks.m): slacks g, v consistent with the current u, su, s. */
CHRONOS_API void chronos_reinicia_folgas(chronos *c, const real *s_prev, const real *u_prev);

/* mpc_solve: ref (nx×N), column k = reference of stage k (the last one is also the terminal one).
 * Returns the number of iterations; u0 (nu) receives the first control input. */
CHRONOS_API int chronos_resolve(chronos *c, const real *s_prev, const real *u_prev,
                                const real *ref, real *u0);

/* Access to the iterate (column order): s (nx×N), u (nu×N), su (nu×N), g_0 (ng0), g_k (ngk×(N-1)),
 * g_ter (nter), v_k (nvk×(N-1)), v_ter (nter). */
CHRONOS_API real *chronos_s(chronos *c);
CHRONOS_API real *chronos_u(chronos *c);
CHRONOS_API real *chronos_su(chronos *c);
CHRONOS_API real *chronos_g_0(chronos *c);
CHRONOS_API real *chronos_g_k(chronos *c);
CHRONOS_API real *chronos_g_ter(chronos *c);
CHRONOS_API real *chronos_v_k(chronos *c);
CHRONOS_API real *chronos_v_ter(chronos *c);
/* Sizes: [ng0, ngk, nvk, nter]. */
CHRONOS_API void chronos_tamanhos(const chronos *c, int *n);

#endif
