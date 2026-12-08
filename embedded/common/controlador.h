/* Whole controller of one period, the same on the ESP32 (embedded) and in sim.exe (ensaio.embarcado = 1):
 * dθ2 estimator, delay compensation, qLPV NMPC and u -> θ̈1.
 *
 * Fixed delay of one period: the θ̈1 computed with sample k is applied at instant k+1 (until k+2). So, at
 * sample k: the estimator uses the control input that held in [k-1, k] (computed at k-2), the compensation predicts
 * the state comp_atraso_ms ahead with the control input that holds in [k, k+1] (computed at k-1; comp_atraso_ms = Ts
 * is exact). */
#ifndef CONTROLADOR_H
#define CONTROLADOR_H

#include "config.h"
#include "estimador.h"

typedef struct {
    config cfg;           /* copy (θ1_min/max already with the homing limit) */
    modelo m;
    mpc *c;
    estimador est;
    double a_ap, a_int;   /* θ̈1 applied now (computed at the previous step) and in the interval that just ended */
    double off2;          /* multiple of 2π removed from θ2 at the start */
    double u;             /* last torque of the MPC */
    /* Trim of the θ2 zero at the equilibrium ([trim] section). With the zero off by δ, the MPC regulates the measured
     * θ2, but the actual pendulum stays tilted and the arm has to accelerate to one side; since the arm has limited
     * travel and velocity, the mean of the true tilt at the equilibrium is zero, so the mean of the θ2 the control sees
     * is δ − trim. The integrator trim += (Ts/τ)·θ2 takes trim to δ with time constant τ. It only learns at the
     * equilibrium (|θ2| < window, |dθ2| < 2 rad/s, for at least 1 s, u not saturated), with |trim| ≤ max. It starts
     * from trim.valor, which holds even with trim.liga = 0 (fixed offset of the upright position): the true upright
     * position is ~1.4° off the zero measured hanging (14/11: the trim learned +1.46° and +1.28° with the table tilt
     * already corrected; hanging, only −0.17°). */
    double trim;          /* added to the θ2 zero [rad] */
    /* initial kick (ensaio.impulso_a/_ms) and the state in which it handed the pendulum over to the MPC */
    int imp_ativo;        /* 1 while the kick is in command */
    double imp_t;         /* duration [s] */
    double imp_x[4];      /* state at the handover (θ2 as the control sees it: 0 = upright) */
    double imp_e;         /* energy at the handover: 0 = at rest hanging, 1 = at rest upright */
    /* Re-reference (ensaio.reref): upright, if the pendulum moves more than reref_angulo away and keeps moving away
     * (falling), the target jumps to the next upright position in the direction of the fall (off2 += 2π·sign(θ2)): the
     * MPC lets it fall and go round instead of braking the fall and coming back on the same side. It jumps at once, at a
     * fixed angle: deciding in real time with a quick simulation ("can the arm still hold it?") lost in simulation
     * (15/11: 17.2 s against 15.2 s in 18 falls), because it does not predict a push that keeps acting. Once per fall:
     * it only re-arms when it captures the new upright position. It does not act during the swing-up (not captured yet). */
    int capturou;         /* upright since the last switch (|θ2| < janela_equilibrio, |dθ2| < 2 rad/s); also
                             reset by the re-reference (reref) */
    int subiu;            /* already captured the upright position once in this run (never goes back to 0): switches off the swing-up bias */
    double t_subiu;       /* when it captured for the 1st time [s]: start of the offset ramp (trim.rampa) */
    int rerefs;           /* how many times it jumped */
    /* Rest mode (ensaio.repouso): with the control off the pendulum stays upright by itself, held by the dry friction
     * of the pivot, if it is still within the band |θ2| < Tc/(m g l). Upright, with the pendulum still in that band
     * (|θ2| < banda_th2, |dθ2| < banda_dth2) and the arm slow (|dθ1| < repouso_dth1), the control stops the arm with
     * |θ̈1| <= repouso_a and keeps it still, ignoring the MPC (which keeps computing, warm start); it leaves when the
     * pendulum leaves the band (1.5× banda_th2 or 2× banda_dth2). Stopping the arm removes the acceleration that
     * pulled the pendulum out of the friction. */
    int repousando;
    long n_repouso;       /* periods at rest */
    double t_dentro;      /* for how long it has been at the equilibrium [s] */
} controlador;

/* Energy of the pendulum (θ2 as the control sees it, 0 = upright): 0 = at rest hanging, 1 = at rest upright. */
double controlador_energia(const controlador *k, const double x[4]);

/* Table tilt: with the arm axis off the vertical, the true vertical seen in the plane of the pendulum (which
 * turns with the arm) moves away from the θ2 zero by an angle that varies with θ1 like a sine. With the encoder zero
 * set at θ1 = 0 (inclina.c), the true upright position is at θ2 = controlador_inclinacao(e, θ1) [rad]. */
double controlador_inclinacao(const ensaio *e, double theta1);

/* x0: measurement at the start (θ2 from the firmware: π = hanging). Returns 0 if ok. */
int controlador_cria(controlador *k, const config *cfg, const double x0[4]);
void controlador_libera(controlador *k);
/* One period. x: measurement of sample k; it leaves as the control saw it (θ2 without the multiple of 2π, dθ2
 * estimated). t: time since the start (θ1 reference). Returns the θ̈1 to apply at instant k+1. */
double controlador_passo(controlador *k, double x[4], double t, mpc_info *in);

#endif
