/* Test of furuta -excita on the simulated plant (common/planta.c, the same as in sim.exe): designs the multisine with
 * the model of the .ini, runs n runs on a "true" plant (which may differ) and compares the robust regression
 * (common/excita.c, the same code as the firmware) with the true coefficients.
 *
 *   excita_sim.exe [furuta.ini] [n=5] [secao.chave=valor ...] [planta.secao.chave=valor ...]
 *
 * secao.chave=valor changes the model and the plant (e.g. excita.amplitude=0.6); planta.secao.chave=valor only the
 * plant (e.g. planta.fisico.L1=0.07 planta.sim.tc2=4e-4): it is the pendulum that "changed". outlier=j: in run j
 * someone touches the pendulum (pulse of 30 rad/s² in θ̈2 for 0.3 s) to check the rejection. */
#include "config.h"
#include "excita.h"
#include "planta.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define A_LIM 150.0   /* same limits as the firmware (excita.c of the furuta component) */
#define V_LIM 15.0

static float s_th2[EXC_NMAX], s_v1[EXC_NMAX];
static excita_trabalho s_tr;

static void verdade(const config *c, double cv[EXC_NP])
{
    const fisico *f = &c->f;
    double J = f->I2 / f->m2 + f->l2 * f->l2, mu2 = c->e.mu2_planta > 0 ? c->e.mu2_planta : f->mu2;
    double ver[EXC_NP] = {f->g * f->l2 / J, f->l2 * f->l2 / (2 * J), f->L1 * f->l2 / J, 0,
                          mu2 / f->m2 / J, c->e.tc2 / f->m2 / J, -f->g * f->l2 / J * c->e.offset_th2};
    /* sim.offset_th2: measured = true + offset, sin(θm − offset) ≈ sin θm − offset·cos θm */
    memcpy(cv, ver, sizeof(ver));
}

int main(int argc, char **argv)
{
    const char *ini = argc > 1 && !strchr(argv[1], '=') ? argv[1] : "furuta.ini";
    config nom, pl;
    if (config_le(ini, &nom)) return 1;
    int n = 5, outlier = -1;
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "n=", 2)) n = atoi(argv[i] + 2);
        else if (!strncmp(argv[i], "outlier=", 8)) outlier = atoi(argv[i] + 8);
        else if (strchr(argv[i], '=') && strncmp(argv[i], "planta.", 7) && config_arg(&nom, argv[i])) return 1;
    }
    pl = nom;
    for (int i = 1; i < argc; i++)
        if (!strncmp(argv[i], "planta.", 7) && config_arg(&pl, argv[i] + 7)) return 1;
    if (n < 1 || n > EXC_ENSAIOS_MAX) n = 5;

    const fisico *f = &nom.f;
    double J = f->I2 / f->m2 + f->l2 * f->l2, wn = sqrt(f->g * f->l2 / J), k = f->L1 * f->l2 / J;
    const ensaio *e = &nom.e;
    excita_params pp = {e->exc_duracao, e->exc_amplitude, e->exc_f_min, e->exc_f_max, e->exc_componentes};
    double curso = fmin(e->exc_curso, pl.e.limite_fw > 0 ? pl.e.limite_fw - 0.15 : 1.0);

    pl.e.Ts = 0.001, pl.e.embarcado = 0, pl.e.planta_acel = 1;
    excita_ajuste aj[EXC_ENSAIOS_MAX];
    printf("run    | limited by           | pred. peak φ  θ1   θ1 end | amp real | R²    σ     outl. | c_g    c_c    c_a    delay  c_v    c_s    zero\n");
    for (int j = 0; j < n; j++) {
        excita_sinal s;
        excita_previsao pv;
        const char *err = excita_projeta(&s, &pp, wn, k, curso, A_LIM, V_LIM, (unsigned)j + 1, &pv);
        if (err) {
            printf("projeto: %s\n", err);
            return 1;
        }
        config cj = pl;
        cj.e.semente = j + 1;
        planta p;
        planta_cria(&p, &cj);
        int nt = (int)lround(s.T * 1000), na = 0;
        double vant = 0, th1max = 0;
        for (int ms = 0; ms < nt; ms++) {
            double t = (ms + 1) * 1e-3, v = excita_v(&s, (float)t);
            if (j == outlier && t > 4 && t < 4.3) p.x[3] += 30 * 1e-3;   /* hand on the pendulum */
            planta_passo(&p, (v - vant) * 1e3);
            vant = v;
            th1max = fmax(th1max, fabs(p.x[0]));
            if ((ms + 1) % 10 == 0 && na < EXC_NMAX) s_th2[na] = (float)p.xm[1], s_v1[na] = (float)v, na++;
        }
        err = excita_regressao(s_th2, s_v1, na, &s_tr, &aj[j]);
        if (err) {
            printf("regression: %s\n", err);
            return 1;
        }
        const double *c = aj[j].c;
        printf("%6d | %-21s | %.2f %.2f %+.2f | %.2f %.2f | %.4f %.2f %4.1f%% | %6.2f %6.3f %6.3f %5.1f %6.3f %6.2f %+.4f\n",
               j + 1, pv.limitou, pv.phi_pico, pv.x_pico, pv.x_fim, aj[j].amp, th1max, aj[j].r2, aj[j].sigma,
               100 * aj[j].frac_peso, c[0], c[1], excita_ca(c), excita_atraso_ms(c), c[4], c[5], c[6] / c[0]);
    }
    excita_final fin;
    const char *err = excita_combina(aj, n, &fin);
    if (err) {
        printf("combina: %s\n", err);
        return 1;
    }
    double cv[EXC_NP];
    verdade(&pl, cv);
    printf("\n%d of %d runs accepted:", fin.aceitos, fin.total);
    for (int j = 0; j < n; j++) printf(" %d%s", j + 1, fin.aceito[j] ? "" : "(discarded)");
    static const char *nomes[EXC_NP] = {"c_g", "c_c", "c_a0", "c_a1", "c_v", "c_s", "c_o"};
    printf("\ncoef. | true     | estimated (± std error)  | spread between runs     | error\n");
    for (int i = 0; i < EXC_NP; i++) {
        double ver = i == 2 ? excita_ca(cv) : cv[i], est = i == 2 ? excita_ca(fin.c) : fin.c[i];
        if (i == 3) continue;
        printf("%-5s | %8.4f | %8.4f ± %.4f        | %.4f                  | %+.1f%%\n", i == 2 ? "c_a" : nomes[i], ver,
               est, fin.ep[i], fin.disp[i], ver != 0 ? 100 * (est / ver - 1) : 0.0);
    }
    printf("delay of θ̈1: %.1f ms (plant: %.1f ms of control-input delay)\n", excita_atraso_ms(fin.c), pl.e.atraso_ms);
    excita_fisico fr, fv;
    excita_para_fisico(cv, pl.f.m2, pl.f.g, -1, &fv);
    for (int modo = 0; modo < 2; modo++) {
        err = excita_para_fisico(fin.c, nom.f.m2, nom.f.g, modo ? nom.f.l2 : -1, &fr);
        printf("%s: %s", modo ? "l2 of the ini" : "l2 of the regression", err ? err : "");
        if (!err)
            printf("L1 %.5f (%.5f)  l2 %.5f (%.5f)  I2 %.4e (%.4e)  mu2 %.4e (%.4e)  Tc %.2e  period %.4f s",
                   fr.L1, fv.L1, fr.l2, fv.l2, fr.I2, fv.I2, fr.mu2, fv.mu2, fr.Tc, fr.periodo);
        printf("\n");
    }
    printf("(in brackets, the true plant)\n");
    return 0;
}
