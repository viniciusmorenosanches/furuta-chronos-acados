#include "controlador.h"

#include <math.h>

#define PI_D 3.14159265358979323846

double controlador_inclinacao(const ensaio *e, double theta1)
{
    return e->incl_seno * sin(theta1) + e->incl_cosseno * (cos(theta1) - 1);
}

double controlador_energia(const controlador *k, const double x[4])
{
    const modelo *m = &k->m;   /* E = δ θ̇2²/2 + η (1 + cos θ2): 0 hanging, 2η upright */
    return (0.5 * m->delta * x[3] * x[3] + m->eta * (1 + cos(x[1]))) / (2 * m->eta);
}

int controlador_cria(controlador *k, const config *cfg, const double x0[4])
{
    k->cfg = *cfg;
    const ensaio *e = &k->cfg.e;
    k->m = modelo_de_fisico(k->cfg.f, e->Ts, k->cfg.mpc.dtheta_max);
    /* θ2 at the multiple of 2π closest to the upright position (equilibrium) or to hanging (swing-up); then it stays continuous */
    k->off2 = e->equilibrio ? 2 * PI_D * floor((x0[1] + PI_D) / (2 * PI_D)) : 2 * PI_D * floor(x0[1] / (2 * PI_D));
    /* side −1: starts from −π (the MPC swings up on the other side, the mirror of +π) */
    if (!e->equilibrio && e->lado < 0) k->off2 += 2 * PI_D;
    k->trim = e->trim_valor;                      /* offset of the upright position: always applied; trim.liga only decides whether it learns */
    k->t_dentro = 0;
    double trim0 = e->trim_rampa > 0 && !e->equilibrio ? 0.0 : k->trim;   /* during the swing-up the offset comes in later */
    double x[4] = {x0[0], x0[1] - k->off2 - trim0 - controlador_inclinacao(e, x0[0]), x0[2], x0[3]};
    k->c = mpc_cria(&k->cfg.mpc, &k->m, x, 0.0);
    if (!k->c) return -1;
    estimador_cria(&k->est, e->est_L1, e->est_L2);
    k->a_ap = k->a_int = 0;
    k->u = 0;
    k->imp_ativo = !e->equilibrio && e->impulso_ms > 0;
    k->imp_t = 0, k->imp_e = 0;
    k->capturou = 0, k->rerefs = 0, k->subiu = 0, k->t_subiu = 0;
    k->repousando = 0, k->n_repouso = 0;
    for (int i = 0; i < 4; i++) k->imp_x[i] = 0;
    return 0;
}

void controlador_libera(controlador *k)
{
    mpc_libera(k->c);
    k->c = 0;
}

/* Trim of the θ2 zero (controlador.h). x: what the control saw at this step (θ2 already without off2 and trim). */
static void trim_passo(controlador *k, const double x[4], double u, int finito)
{
    const ensaio *e = &k->cfg.e;
    const mpc_config *m = &k->cfg.mpc;
    int dentro = finito && fabs(x[1]) < e->trim_janela && fabs(x[3]) < 2.0 && u < 0.95 * (double)m->u_max &&
                 u > 0.95 * (double)m->u_min;
    k->t_dentro = dentro ? k->t_dentro + e->Ts : 0;
    if (k->t_dentro < 1.0) return;                 /* waits to settle after catching the upright position */
    k->trim += e->Ts / e->trim_tau * x[1];
    if (k->trim > e->trim_max) k->trim = e->trim_max;
    if (k->trim < -e->trim_max) k->trim = -e->trim_max;
}

/* Fraction of the upright offset in use (trim.rampa): 0 until the 1st capture, linear ramp over trim_rampa seconds,
 * then 1. Batch of 15/11: with the offset (+1.4°) from the start, −π reached the top but fell soon after (0/7 clean,
 * +π 6/6); without it both sides captured, but the arm stopped at θ1 ≈ −0.8 (the offset is what centres the equilibrium). */
static double fracao_trim(const controlador *k, double t)
{
    const ensaio *e = &k->cfg.e;
    if (e->trim_rampa <= 0 || e->equilibrio) return 1.0;
    if (!k->subiu) return 0.0;
    double f = (t - k->t_subiu) / e->trim_rampa;
    return f < 0 ? 0.0 : f > 1 ? 1.0 : f;
}

double controlador_passo(controlador *k, double x[4], double t, mpc_info *in)
{
    const ensaio *e = &k->cfg.e;
    x[1] -= k->off2 + k->trim * fracao_trim(k, t) + controlador_inclinacao(e, x[0]);
    /* re-reference (controlador.h): falling (θ2·dθ2 > 0, with the dθ2 of the estimator at the previous step) beyond
     * reref_angulo. The estimator jumps together, otherwise it becomes a velocity spike. */
    if (e->reref && k->capturou && !k->imp_ativo) {
        double d2 = e->estimador ? k->est.x[3] : x[3];
        if (fabs(x[1]) > e->reref_angulo && x[1] * d2 > 0) {
            double s = x[1] > 0 ? 1 : -1;
            k->off2 += 2 * PI_D * s;
            x[1] -= 2 * PI_D * s;
            k->est.x[1] -= 2 * PI_D * s;
            k->rerefs++;
            k->capturou = 0;                      /* re-arms only at the new upright position */
        }
    }
    if (e->estimador) CHRONOS_T(13, estimador_passo(&k->est, &k->m, x, k->a_int, e->Ts));   /* x[3] = estimated */
    double xc[4] = {x[0], x[1], x[2], x[3]};
    if (e->comp_atraso_ms > 0) CHRONOS_T(14, modelo_passo_acel_ctl(&k->m, xc, k->a_ap, e->comp_atraso_ms * 1e-3, 4));
    /* dead band at the equilibrium: near the top the dry friction of the pivot holds the pendulum STILL (|θ2| < Tc/(m g l),
     * ~0.013 rad with tc2 2e-4), and correcting an error of that size only feeds the limit cycle of the arm. Only with
     * small angle AND velocity (really still) does the MPC see the pendulum at the top; if it moves, it comes back whole.
     * A band on the angle only (θ2 − band, 15/11) was worse in simulation: rms θ2 1.1° -> 2.9° with 0.02 rad, because
     * with the arm moving the pendulum is never still and the band only delays the correction. Only after capturing the top. */
    if (e->banda_th2 > 0 && e->banda_dth2 > 0 && k->capturou && fabs(xc[1]) < e->banda_th2 &&
        fabs(xc[3]) < e->banda_dth2 && (e->banda_dth1 <= 0 || fabs(xc[2]) < e->banda_dth1))
        xc[1] = 0, xc[3] = 0;
    /* swing-up bias (ensaio.subida_vies): until it captures the top the θ2 target is lado·vies instead of 0. Before the
     * upright offset was corrected (14/11), the MPC aimed 1.4° beyond the top on the +π side and swung up at the first
     * attempt on that side: it arrived with an energy margin. After capturing, the target goes back to 0 (exact
     * equilibrium and rest). */
    if (e->subida_vies != 0 && !k->subiu && !e->equilibrio) xc[1] -= (e->lado < 0 ? -1 : 1) * e->subida_vies;
    double ref[4] = {t >= e->t_degrau ? e->theta1_degrau : e->theta1_ref, 0, 0, 0};
    double u = mpc_passo(k->c, xc, ref, in);
    double a = in->finito ? modelo_acel_braco(&k->m, xc, u) : 0.0;
    /* initial kick: takes the pendulum out of rest (hanging still, the MPC is slow to "catch" it). The MPC keeps
     * computing (warm start) and the estimator uses what was applied. +a in the 1st half of impulso_ms, -a in the 2nd:
     * the arm starts and ends at rest. Open loop on purpose (14/11): it hardly injects energy (0.02-0.07 of the top)
     * and hands the arm over at rest, so the MPC always gets the same state, even with the pendulum swinging a little;
     * a kick that pumped energy by feedback (a = −A sign(cos θ2 θ̇2)) handed the arm over at 6-13 rad/s and swung up in
     * 0.6-3.3 s in simulation, against 0.76-0.84 s for this one. At the handover it stores the state (imp_*) for the
     * swing-up log. */
    if (k->imp_ativo) {
        double en = controlador_energia(k, x);
        int fim = t >= e->impulso_ms * 1e-3 - 1e-9;
        a = (t < e->impulso_ms * 0.5e-3 - 1e-9 ? e->impulso_a : -e->impulso_a) * (e->lado < 0 ? -1 : 1);
        if (fim) {
            k->imp_ativo = 0;
            k->imp_t = t, k->imp_e = en;
            for (int i = 0; i < 4; i++) k->imp_x[i] = x[i];
            a = in->finito ? modelo_acel_braco(&k->m, xc, u) : 0.0;   /* the MPC takes over already at this step */
        } else {
            u = 0;
        }
    }
    if (!k->capturou && fabs(x[1]) < e->janela_equilibrio && fabs(x[3]) < 2.0) {
        if (!k->subiu) k->t_subiu = t;
        k->capturou = k->subiu = 1;
    }
    /* rest mode (controlador.h) */
    /* θ1 step (ensaio.t_degrau): the rest mode stops the arm and does not correct, so the step would not happen. After
     * the step the rest mode is blocked until θ1 reaches the new reference (0.05 rad), at most 10 s. */
    int indo_ao_degrau = t >= e->t_degrau && t < e->t_degrau + 10 && fabs(x[0] - ref[0]) > 0.05;
    if (indo_ao_degrau) k->repousando = 0;
    if (e->repouso && !indo_ao_degrau && k->capturou && !k->imp_ativo && e->banda_th2 > 0 && e->banda_dth2 > 0) {
        if (k->repousando)
            k->repousando = fabs(x[1]) < 1.5 * e->banda_th2 && fabs(x[3]) < 2 * e->banda_dth2;
        else
            k->repousando = fabs(x[1]) < e->banda_th2 && fabs(x[3]) < e->banda_dth2 && fabs(x[2]) < e->repouso_dth1;
        if (k->repousando) {
            a = -x[2] / e->Ts;                    /* stops the arm in one period, at most repouso_a */
            if (a > e->repouso_a) a = e->repouso_a;
            if (a < -e->repouso_a) a = -e->repouso_a;
            k->n_repouso++;
        }
    }
    if (e->trim) trim_passo(k, x, u, in->finito);
    k->u = u;
    k->a_int = k->a_ap;
    k->a_ap = a;
    return a;
}
