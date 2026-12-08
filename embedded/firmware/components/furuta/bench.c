// MPC benchmark (furuta -bench): simulated closed loop on core 1 with the configuration in use (ini -set), the
// same controller as the run (common/controlador.c: estimator, delay compensation, kick, MPC in float) and the
// plant in double driven by θ̈1 with a delay of one period. Without the budget cut of the run: it measures the
// whole cost of each step. Does not move the motor.
//
// Prints the time per stage (CHRONOS profile, chronos.h, measured in CPU cycles): mean and maximum per step and the
// fraction of the step. To compare variants, change the configuration and run it again, e.g.:
//   ini -set mpc.discretizacao=rk4   (zoh | rk4 | euler)      ini -set mpc.Np=10      ini -set mpc.l_max=3
#include "controlador.h"
#include "saida.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#ifndef MPC_PILHA
#define MPC_PILHA 12288   // embarcado.c
#endif
#define PASSOS_MAX 1500   // 30 s at 50 Hz
#define MHZ CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ

static unsigned ciclos(void) { return (unsigned)esp_cpu_get_cycle_count(); }

static int cmp_i32(const void *a, const void *b)
{
    int32_t x = *(const int32_t *)a, y = *(const int32_t *)b;
    return (x > y) - (x < y);
}

// table rows: profile stage (0..14), QP (sum of 0..8), others (step - sum) or total
enum { L_QP = 100, L_OUTROS, L_TOTAL };
typedef struct {
    int id;
    const char *nome;
} linha_t;

static const linha_t LINHAS[] = {
    {13, "dθ2 estimator"},
    {14, "delay compensation"},
    {12, "warm start + initial ρ"},
    {9, "A,B prediction per stage"},
    {10, "rollout + initial slacks"},
    {L_QP, "QP (CHRONOS, all iterations)"},
    {0, "  gradient"},
    {1, "  equality residuals"},
    {2, "  inequality residuals"},
    {3, "  KKT elements"},
    {4, "  Riccati"},
    {5, "  slacks"},
    {6, "  lambda2"},
    {7, "  line search"},
    {8, "  variables (get_var)"},
    {11, "ρ update"},
    {L_OUTROS, "others (copies, tests, u)"},
    {L_TOTAL, "step TOTAL"},
};
#define NL ((int)(sizeof(LINHAS) / sizeof(LINHAS[0])))

static long long valor(int id, const long long *d, long long total)
{
    if (id == L_TOTAL) return total;
    long long qp = 0, soma = 0;
    for (int i = 0; i <= 8; i++) qp += d[i];
    if (id == L_QP) return qp;
    for (int i = 0; i < CHRONOS_NPERFIL; i++) soma += d[i];
    if (id == L_OUTROS) return total - soma > 0 ? total - soma : 0;
    return d[id];
}

void bench_roda(const config *cfg)
{
    static int32_t t[PASSOS_MAX];
    static long long soma_l[NL], max_l[NL];
    const ensaio *e = &cfg->e;
    const mpc_config *mc = &cfg->mpc;
    int n = (int)lround(e->duracao / e->Ts);
    if (n > PASSOS_MAX) n = PASSOS_MAX;
    if (n < 10) n = 10;
    modelo planta = modelo_de_fisico(cfg->f, e->Ts, mc->dtheta_max);
    double x[4] = {0, 3.14159265358979 + 0.02, 0, 0};
    saida_aviso("bench: solver %s, Np %d, horizon %.2f s, discretization %s, l_max %d, max_iter %d | %d steps (%.1f s) of "
                "simulated swing-up, core %d, MPC %s",
                mc->solver == MPC_ACADOS ? "acados (nonlinear NLP, double)" : "chronos (qLPV, float)", mc->Np,
                (double)mc->horizonte, modelo_disc_nome(mc->discretizacao), mc->l_max, mc->op.max_iter, n,
                n * e->Ts, xPortGetCoreID(), MPC_OPT_STR);

    size_t heap0 = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    saida_aviso("bench: before creating the MPC: free heap %u B, largest block %u B", (unsigned)heap0,
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    unsigned c0 = ciclos();
    controlador ctl;
    if (controlador_cria(&ctl, cfg, x) != 0) {
        saida_aviso("bench: failed to create the MPC");
        return;
    }
    double t_cria = (unsigned)(ciclos() - c0) / (double)MHZ / 1000.0;
    size_t heap = heap0 - heap_caps_get_free_size(MALLOC_CAP_8BIT);
    saida_aviso("bench: MPC created in %.1f ms, heap %u B, free heap %u B", t_cria, (unsigned)heap,
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT));

    memset(soma_l, 0, sizeof(soma_l));
    memset(max_l, 0, sizeof(max_l));
    memset(chronos_perfil, 0, sizeof(chronos_perfil));
    long long ant[CHRONOS_NPERFIL] = {0}, d[CHRONOS_NPERFIL];
    chronos_relogio = ciclos;

    int topo = 0, it_max = 0, nao_finito = 0, estouros = 0, qp_max = 0;
    long it_soma = 0, qp_soma = 0;
    double a_ap = 0, th1_max = 0;
    const int32_t ts_us = (int32_t)lround(e->Ts * 1e6);
    int64_t t_ini = esp_timer_get_time(), t_cede = t_ini, t_prog = t_ini;
    size_t heap_min = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    for (int k = 0; k < n; k++) {
        double xm[4] = {x[0], x[1], x[2], x[3]};   // the controller replaces dθ2 by the estimate
        mpc_info in;
        c0 = ciclos();
        double a = controlador_passo(&ctl, xm, k * e->Ts, &in);
        long long total = (unsigned)(ciclos() - c0);
        t[k] = (int32_t)(total / MHZ);
        for (int i = 0; i < CHRONOS_NPERFIL; i++) d[i] = chronos_perfil[i] - ant[i], ant[i] = chronos_perfil[i];
        for (int l = 0; l < NL; l++) {
            long long v = valor(LINHAS[l].id, d, total);
            soma_l[l] += v;
            if (v > max_l[l]) max_l[l] = v;
        }
        estouros += t[k] > ts_us;
        it_soma += in.n_it, qp_soma += in.n_qp;
        if (in.n_it > it_max) it_max = in.n_it;
        if (in.n_qp > qp_max) qp_max = in.n_qp;
        nao_finito += !in.finito;
        modelo_passo_acel(&planta, x, a_ap, e->Ts, 10);   // the control input of k enters at k+1
        a_ap = a;
        double th = x[1] - 6.283185307179586 * floor((x[1] + 3.14159265358979) / 6.283185307179586);
        topo += fabs(th) < 0.35;
        if (fabs(x[0]) > th1_max) th1_max = fabs(x[0]);
        size_t hl = heap_caps_get_free_size(MALLOC_CAP_8BIT);
        if (hl < heap_min) heap_min = hl;
        int64_t agora = esp_timer_get_time();
        if (agora - t_cede > 100000) {   // every 100 ms (not every N steps: with acados one step takes ~1 s)
            vTaskDelay(1);               // lets the IDLE task of core 1 run
            t_cede = esp_timer_get_time();
        }
        if (agora - t_prog >= (mc->solver == MPC_ACADOS ? 0 : 2000000)) {   // progress: 2 s (acados: every step)
            t_prog = agora;
            double dec = (agora - t_ini) * 1e-6;
            saida_aviso("bench: %d%% (%d/%d steps) | %.0f s, last step %.1f ms, ~%.0f s left", 100 * (k + 1) / n,
                        k + 1, n, dec, total / (double)MHZ / 1000.0, dec / (k + 1) * (n - k - 1));
        }
    }
    chronos_relogio = NULL;
    double t_bench = (esp_timer_get_time() - t_ini) * 1e-6;
    unsigned pilha_livre = (unsigned)uxTaskGetStackHighWaterMark(NULL);   // bytes (ESP-IDF: in bytes)
    controlador_libera(&ctl);

    long long tot = soma_l[NL - 1] > 0 ? soma_l[NL - 1] : 1;
    saida_printf("%-34s %10s %10s %7s\n", "stage", "mean µs", "max µs", "%");
    for (int l = 0; l < NL; l++)
        saida_printf("%-34s %10.1f %10.1f %6.1f%%\n", LINHAS[l].nome, (double)soma_l[l] / n / MHZ,
                     (double)max_l[l] / MHZ, 100.0 * soma_l[l] / tot);
    saida_printf("(max: the largest value of the stage in one step; QPs per step: mean %.2f, max %d -> prediction, rollout, QP and "
                 "ρ run once per QP)\n",
                 (double)qp_soma / n, qp_max);

    int64_t soma = 0;
    for (int k = 0; k < n; k++) soma += t[k];
    qsort(t, n, sizeof(int32_t), cmp_i32);
    saida_aviso("bench: mean step %.2f ms, p50 %.2f, p99 %.2f, max %.2f (Ts %.0f ms, %d above) | QPs mean %.2f "
                "max %d | Newton mean %.1f max %d | create %.1f ms, heap %u B | top %d%% | |θ1| max %.2f rad | non-"
                "finite %d",
                soma / 1000.0 / n, t[n / 2] / 1000.0, t[n * 99 / 100] / 1000.0, t[n - 1] / 1000.0, e->Ts * 1e3,
                estouros, (double)qp_soma / n, qp_max, (double)it_soma / n, it_max, t_cria, (unsigned)heap,
                100 * topo / n, th1_max, nao_finito);
    saida_aviso("bench: memory: MPC heap %u B at creation, peak %u B during the steps | minimum free stack of the "
                "task %u B (task stack %u B: peak used ~%u B) | bench took %.1f s",
                (unsigned)heap, (unsigned)(heap0 > heap_min ? heap0 - heap_min : 0), pilha_livre, (unsigned)MPC_PILHA,
                (unsigned)(MPC_PILHA - pilha_livre), t_bench);
}
