/* Identification of the pendulum by open-loop excitation: furuta -excita <n> (excitacao.h).
 *
 * With the pendulum hanging (-excita does the homing first if the loop is not in READY): the arm goes to the middle and, n times, follows a velocity multisine
 * designed with the model in use (common/excita.c: components from excita.f_min to f_max Hz, phases drawn for
 * each run, scaled by the first limit reached among the pendulum at excita.amplitude, the arm at excita.curso, θ̈1 at A_LIM and
 * dθ1 at V_LIM). The 1 kHz loop generates the signal and records θ2 and the commanded velocity every 10 ms (without the delay of
 * a task); each run is a robust regression, and the ones that stand out in c_g or c_a are discarded before the sum.
 *
 * The pendulum does not need to be still at the start (the regression is of the equation, not of a response from
 * rest): the runs follow one after the other, with the arm going back to the middle between them.
 *
 * l2: the centrifugal term (c_c) is the least excited with the pendulum down. If it varies little between the runs
 * (< L2_DISP), l2 = 2 c_c g / c_g; otherwise the l2 in use stays (only c_c depends on it: c_g, c_a and c_v stay exact). */
#include "excitacao.h"

#include "controle.h"
#include "embarcado.h"
#include "excita.h"
#include "operacao.h"
#include "saida.h"

#include <math.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define A_LIM 150.0f    /* peak of θ̈1 [rad/s²]: half of A_MAX (the motor lost steps with 250) */
#define V_LIM 15.0f     /* peak of dθ1 [rad/s] (V_MAX 25) */
#define MARGEM 0.15f    /* from the software limit [rad] */
#define L2_DISP 0.15    /* maximum relative spread of c_c between runs to use the l2 of the regression */
#define DEC_MS 10       /* recording every 10 ms (EXC_TS) */

typedef struct {
    float t2[EXC_NMAX], v[EXC_NMAX];
    excita_trabalho tr;
    excita_ajuste aj[EXC_ENSAIOS_MAX];
} memoria;

static memoria *s_mem;          /* PSRAM, allocated at the first -excita */
static excita_sinal s_sinal;    /* read by the loop during the move */
static bool s_tem;              /* valid result of the last -excita */
static double s_fis[4];         /* identified L1, l2, I2, mu2 */

static const char *espera_mov(double max_s)
{
    for (int i = 0; controle_movendo(); i++) {
        if (operacao_abortada()) return "interrupted (-stop)";
        if (i * 0.01 > max_s) return "the arm move did not end in time";
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (controle_estado() != EST_PRONTO) return controle_erro()[0] ? controle_erro() : "the loop left READY";
    return NULL;
}

static const char *vai(float alvo)
{
    if (!controle_vai(alvo)) return "the loop did not accept the move (not in READY)";
    return espera_mov(20);
}

static double rel(double d, double v) { return v != 0 ? fabs(d / v) : 1e9; }

const char *excitacao_roda(int n)
{
    if (embarcado_ativo()) return "a run is in progress";
    if (controle_estado() != EST_PRONTO) return "the loop is not in READY after the homing";
    if (n < 1 || n > EXC_ENSAIOS_MAX) return "n between 1 and 20";
    if (!s_mem) s_mem = heap_caps_malloc(sizeof(memoria), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_mem) return "no memory (PSRAM) for the recording";
    memoria *M = s_mem;
    s_tem = false;

    excita_cfg ec;
    embarcado_excita_cfg(&ec);
    double f0[4], m2, g;
    embarcado_fisico(f0, &m2, &g);
    double J = f0[2] / m2 + f0[1] * f0[1], wn = sqrt(g * f0[1] / J), k = f0[0] * f0[1] / J;
    double curso = fmin(ec.curso, (double)(controle_limite() - MARGEM));
    excita_params pp = {ec.duracao, ec.amplitude, ec.f_min, ec.f_max, ec.componentes};
    int esperadas = (int)(ec.duracao / EXC_TS) - 2;

    const char *e = vai(0.0f);
    if (e) return e;
    saida_aviso("excita: %d runs of %.0f s, %d components from %.2f to %.2f Hz, pendulum up to %.2f rad, arm up to "
                "±%.2f rad (model in use: period %.3f s, k %.3f). Do not touch the pendulum; -stop interrupts",
                n, ec.duracao, ec.componentes, ec.f_min, ec.f_max, ec.amplitude, curso, 2 * M_PI / wn, k);
    saida_printf("run  | limited by           | φ pred/real | R²     σ     outl. | c_g    c_c    c_a    delay  c_v    c_s\n");
    int m = 0;
    for (int j = 0; j < n; j++) {
        excita_previsao pv;
        if ((e = excita_projeta(&s_sinal, &pp, wn, k, curso, A_LIM, V_LIM, (unsigned)j + 1, &pv))) return e;
        if (!controle_excita_sinal(&s_sinal, M->t2, M->v, EXC_NMAX, DEC_MS))
            return "the loop did not accept the excitation (not in READY)";
        if ((e = espera_mov(ec.duracao + 5))) return e;
        int na = controle_gravadas();
        const char *volta = vai(0.0f);                 // the drift of the multisine: back to the middle
        if (na < esperadas) {
            saida_aviso("  run %d: only %d of %d samples (did the arm stop at the limit?): discarded", j + 1, na,
                        esperadas);
            if (volta) return volta;
            continue;
        }
        excita_ajuste *aj = &M->aj[m];
        if ((e = excita_regressao(M->t2, M->v, na, &M->tr, aj))) {
            saida_aviso("  run %d: %s: discarded", j + 1, e);
            if (volta) return volta;
            continue;
        }
        const double *c = aj->c;
        saida_printf("%4d | %-20s | %.2f / %.2f | %.4f %5.2f %4.1f%% | %6.2f %6.3f %6.3f %5.1f %6.3f %6.2f\n",
                     j + 1, pv.limitou, pv.phi_pico, aj->amp, aj->r2, aj->sigma, 100 * aj->frac_peso, c[0], c[1],
                     excita_ca(c), excita_atraso_ms(c), c[4], c[5]);
        m++;
        if (volta) return volta;
    }
    if (m < 1) return "no usable run";

    excita_final fin;
    if ((e = excita_combina(M->aj, m, &fin))) return e;
    const double *c = fin.c;
    saida_aviso("excita: %d of %d runs accepted (the ones that stand out in c_g or c_a are left out), R² %.4f", fin.aceitos, m,
                fin.r2);
    saida_printf("combined (± spread between runs): c_g %.3f ± %.3f | c_c %.4f ± %.4f | c_a %.4f ± %.4f | "
                 "c_v %.3f ± %.3f | c_s %.3f ± %.3f | θ̈1 delay %.1f ms\n",
                 c[0], fin.disp[0], c[1], fin.disp[1], excita_ca(c), hypot(fin.disp[2], fin.disp[3]), c[4],
                 fin.disp[4], c[5], fin.disp[5], excita_atraso_ms(c));

    bool l2_reg = m >= 2 && rel(fin.disp[1], c[1]) < L2_DISP;
    excita_fisico fr;
    e = excita_para_fisico(c, m2, g, l2_reg ? -1 : f0[1], &fr);
    if (e && l2_reg) {                                  // l2 of the regression not feasible: tries with the one in use
        l2_reg = false;
        e = excita_para_fisico(c, m2, g, f0[1], &fr);
    }
    if (e) return e;
    saida_printf("period %.4f s (model in use %.4f s); θ2 zero %+.4f rad (%+.2f°, for information only: -calibra "
                 "corrects it); dry friction Tc ≈ %.2e N·m (sim.tc2); the friction splits between c_v and c_s (the two together "
                 "are what counts)\n",
                 fr.periodo, 2 * M_PI / wn, fr.zero, fr.zero * 180 / M_PI, fr.Tc);
    saida_printf("[fisico] identified (m2 = %.5f fixed; l2 %s):\n  L1  = %.5f   (in use %.5f, %+.1f%%)\n"
                 "  l2  = %.5f   (in use %.5f, %+.1f%%)\n  I2  = %.4e (in use %.4e, %+.1f%%)\n"
                 "  mu2 = %.4e (in use %.4e, %+.1f%%)\n",
                 m2, l2_reg ? "from the regression" : "kept: c_c varied too much between the runs", fr.L1, f0[0],
                 100 * (fr.L1 / f0[0] - 1), fr.l2, f0[1], 100 * (fr.l2 / f0[1] - 1), fr.I2, f0[2],
                 100 * (fr.I2 / f0[2] - 1), fr.mu2, f0[3], 100 * (fr.mu2 / f0[3] - 1));
    s_fis[0] = fr.L1, s_fis[1] = fr.l2, s_fis[2] = fr.I2, s_fis[3] = fr.mu2;
    s_tem = true;
    saida_aviso("excita: to use it -> furuta -excita_usa (until the reset) or furuta -excita_grava (also in flash). "
                "The motor got warm: let it cool down before the start");
    return NULL;
}

const char *excitacao_usa(bool grava)
{
    if (!s_tem) return "no -excita with a result in this session";
    if (embarcado_ativo() || operacao_ocupada()) return "a run or operation is in progress";
    if (!embarcado_fisico_define(s_fis, grava)) return "could not change the configuration";
    saida_aviso("[fisico] from -excita in use%s: L1 %.5f, l2 %.5f, I2 %.4e, mu2 %.4e (ini -show shows it; holds from the "
                "next start)",
                grava ? " and written to flash (holds at boot; -excita_esquece goes back to furuta.ini)" : " until the reset",
                s_fis[0], s_fis[1], s_fis[2], s_fis[3]);
    return NULL;
}
