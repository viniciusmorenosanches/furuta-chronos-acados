/* Identification of the pendulum by free oscillation, with the arm held by the motor (furuta -ident <l2>; it used to be
 * pc/ident.exe).
 *
 * With the arm still, the hanging pendulum is an oscillator:  J φ̈ + μ2 φ̇ + m2 g l2 φ = 0,  J = I2 + m2 l2²,
 * φ = θ2 − π. Dividing by m2, the dynamics depends only on l2 (measured by balancing on an edge), J/m2 and μ2/m2:
 *   ωn² = g l2 / (J/m2),   2 ζ ωn = (μ2/m2) / (J/m2).
 * Measures the period (ωd, corrected for the amplitude) and the decay of the peaks (σ = ζ ωn), and returns I2 and μ2 for the m2
 * of the configuration (the mass only scales I2 and μ2 together).
 *
 * Steps: lift and hold the pendulum -> furuta -ident 0.085 (holds the arm, no homing) -> release -> records 20 s from
 * the release (arm still) -> driver off.
 *
 * θ2 zero (furuta -calibra, and also in -ident): the free oscillation is symmetric about the true vertical.
 * With three consecutive extremes e1, e2, e3, the centre is c = (e1 + 2 e2 + e3)/4: exact with dry friction (the amplitude falls
 * on a line and the centre of each half cycle alternates ±Tc/k) and a 2nd-order error with viscous friction. Mean of all the
 * triplets with amplitude > AMP_MIN. Better than the pendulum at rest, which the dry friction holds off the vertical. */
#include "controle.h"
#include "embarcado.h"
#include "ident.h"
#include "operacao.h"
#include "saida.h"

#include <math.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PI 3.14159265358979323846
#define TAM 0.01           /* sampling [s] */
#define DUR 20.0           /* recording after the release [s] */
#define ESPERA_MAX 30.0    /* wait for the release [s] */
#define NMAX 5010          /* (DUR + ESPERA_MAX) / TAM + margin */
#define PMAX 400           /* half cycles */
#define AMP_MIN 0.03       /* minimum extreme for the centre [rad] (~20 encoder resolutions) */

static float s_phi[NMAX];
static double s_tz[PMAX + 1], s_tp[PMAX], s_ap[PMAX], s_la[PMAX], s_ext[PMAX];

static double t_de(int i) { return i * TAM; }

/* least squares y = a + b t; returns R² */
static double reta(const double *t, const double *y, int n, double *a, double *b)
{
    double st = 0, sy = 0, stt = 0, sty = 0, syy = 0;
    for (int i = 0; i < n; i++) st += t[i], sy += y[i], stt += t[i] * t[i], sty += t[i] * y[i], syy += y[i] * y[i];
    double d = n * stt - st * st;
    *b = (n * sty - st * sy) / d;
    *a = (sy - *b * st) / n;
    double ssr = 0, my = sy / n, sst = syy - n * my * my;
    for (int i = 0; i < n; i++) {
        double r = y[i] - (*a + *b * t[i]);
        ssr += r * r;
    }
    return sst > 0 ? 1 - ssr / sst : 0;
}

/* Centre of the oscillation from i0 (see the header). Extremes: the largest |φ − c0| between two crossings of c0,
 * refined by a parabola through the 3 points around it. Two passes: c0 = mean, then c0 = the centre found. */
static const char *centro(const float *phi, int i0, int n, double *c, int *ntrincas)
{
    double c0 = 0;
    for (int i = i0; i < n; i++) c0 += phi[i];
    c0 /= (n - i0);
    for (int passada = 0; passada < 2; passada++) {
        int ne = 0, im = -1;
        bool primeiro = true;                             /* the 1st half cycle starts in the middle (release): discard it */
        double am = 0;
        for (int i = i0 + 1; i < n && ne < PMAX; i++) {
            double v = phi[i] - c0;
            if (fabs(v) > am) am = fabs(v), im = i;
            if ((phi[i - 1] - c0 < 0) != (v < 0)) {           /* crossed c0: closes the half cycle */
                if (!primeiro && im > i0 && im < n - 1 && am > AMP_MIN) {
                    double y0 = phi[im - 1], y1 = phi[im], y2 = phi[im + 1], den = y0 - 2 * y1 + y2;
                    double d = den != 0 ? 0.5 * (y0 - y2) / den : 0;
                    if (fabs(d) > 1) d = 0;
                    s_ext[ne++] = y1 - 0.25 * (y0 - y2) * d;     /* value at the vertex of the parabola */
                }
                am = 0, im = -1, primeiro = false;
            }
        }
        double soma = 0;
        int k = 0;
        for (int j = 0; j + 2 < ne; j++) {
            if ((s_ext[j] - c0 > 0) == (s_ext[j + 1] - c0 > 0)) continue;   /* must alternate */
            soma += (s_ext[j] + 2 * s_ext[j + 1] + s_ext[j + 2]) / 4, k++;
        }
        if (k < 3) return "too few cycles (fewer than 3 triplets of extremes with amplitude > 0.03 rad)";
        c0 = soma / k;
        *ntrincas = k;
    }
    *c = c0;
    return NULL;
}

static const char *analisa(int n, double g, double l2, double m2)
{
    const float *phi = s_phi;
    /* release = largest |φ| after it went past 0.1 rad (before that the pendulum is in the hand) */
    int i0 = -1;
    for (int i = 0; i < n; i++)
        if (fabsf(phi[i]) > 0.1f) {
            i0 = i;
            break;
        }
    if (i0 < 0) return "the pendulum did not go past 0.1 rad: nothing to identify";
    int ipico = i0;
    for (int i = i0; i < n && t_de(i) < t_de(i0) + 3; i++)
        if (fabsf(phi[i]) > fabsf(phi[ipico])) ipico = i;
    /* from the release peak: zero crossings (interpolated) and the peaks between them, until the amplitude falls
     * to 0.02 rad (~13 times the encoder resolution) */
    int nz = 0, np = 0;
    double amax = 0;
    for (int i = ipico + 1; i < n && np < PMAX; i++) {
        amax = fmax(amax, fabsf(phi[i]));
        if ((phi[i - 1] < 0) != (phi[i] < 0)) {
            if (amax < 0.02) break;
            s_tz[nz++] = t_de(i - 1) + TAM * phi[i - 1] / (phi[i - 1] - phi[i]);
            if (nz >= 2) {                                  /* peak between the last two crossings */
                double tm = 0, am = 0;
                for (int j = i - 1; j > 0 && t_de(j) >= s_tz[nz - 2]; j--)
                    if (fabsf(phi[j]) > am) am = fabsf(phi[j]), tm = t_de(j);
                s_tp[np] = tm, s_ap[np++] = am;
            }
            amax = 0;
        }
    }
    if (np < 4) return "too few cycles (fewer than 4 half cycles with amplitude > 0.02 rad)";
    /* period: half cycles corrected for the amplitude (T(a) ≈ T0 (1 + a²/16)) */
    double soma = 0;
    for (int k = 0; k < np; k++) soma += (s_tz[k + 1] - s_tz[k]) / (1 + s_ap[k] * s_ap[k] / 16);
    double Td = 2 * soma / np, wd = 2 * PI / Td;
    /* decay: ln(a) linear in t (viscous) and a linear in t (Coulomb), to compare */
    double a, b, b_c, a_c;
    for (int k = 0; k < np; k++) s_la[k] = log(s_ap[k]);
    double r2v = reta(s_tp, s_la, np, &a, &b), r2c = reta(s_tp, s_ap, np, &a_c, &b_c);
    double sigma = -b, wn = sqrt(wd * wd + sigma * sigma), zeta = sigma / wn;
    double Jm = g * l2 / (wn * wn), I2m = Jm - l2 * l2, mu2m = 2 * sigma * Jm;

    saida_printf("%d half cycles, amplitude %.3f -> %.3f rad in %.1f s\n", np, s_ap[0], s_ap[np - 1],
                 s_tp[np - 1] - s_tp[0]);
    saida_printf("period (small oscillations) %.4f s -> wn = %.3f rad/s, zeta = %.4f\n", Td, wn, zeta);
    saida_printf("decay: exponential (viscous friction) R² = %.4f | linear (dry friction) R² = %.4f%s\n", r2v, r2c,
                 r2c > r2v ? "  <- dry friction dominates: viscous mu2 is only an approximation" : "");
    saida_printf("J/m2 = %.4e m², I2/m2 = %.4e m², mu2/m2 = %.4e m²/s\n", Jm, I2m, mu2m);
    if (I2m <= 0) saida_printf("WARNING: I2 < 0 -> l2 = %.4f inconsistent with the period (check the measurement)\n", l2);
    saida_printf("for furuta.ini ([fisico]; m2 = %.5f only scales I2 and mu2):\nl2  = %.5f\nI2  = %.4e\nmu2 = %.4e\n",
                 m2, l2, I2m * m2, mu2m * m2);
    saida_printf("(in this session: ini -set fisico.l2=%.5f, ini -set fisico.I2=%.4e, ini -set fisico.mu2=%.4e)\n", l2,
                 I2m * m2, mu2m * m2);
    return NULL;
}

/* Holds the arm, waits for the release and records φ = θ2 − π until DUR s after it. Returns the number of samples (or -1) and the
 * index of the release; switches the driver off at the end. */
static int grava(const char **erro, int *isolto)
{
    *erro = NULL;
    controle_origem_aqui();                       // holds the arm here (no homing)
    if (controle_estado() != EST_PRONTO) {
        *erro = "could not hold the arm";
        return -1;
    }
    saida_printf("arm held. Lift the pendulum some 30-60°, RELEASE it when you want (within %.0f s) and do not touch it again.\n",
                 ESPERA_MAX);
    int n = 0;
    double t_solto = -1;
    *isolto = 0;
    TickType_t ultimo = xTaskGetTickCount();
    while (n < NMAX) {
        xTaskDelayUntil(&ultimo, pdMS_TO_TICKS((int)(TAM * 1000)));
        if (operacao_abortada()) {
            *erro = "interrupted (-stop)";
            break;
        }
        if (!controle_acel(0.0f)) {               // acceleration 0: arm still, watchdog fed
            *erro = controle_erro()[0] ? controle_erro() : "the loop left READY";
            break;
        }
        leitura_t x;
        controle_leitura(&x);
        double tt = t_de(n);
        s_phi[n++] = x.t2 - (float)PI;
        if (t_solto < 0 && fabsf(s_phi[n - 1]) > 0.1f && fabsf(x.dt2) > 1.0f) {   // left the hand: it gained velocity
            t_solto = tt;
            *isolto = n - 1;
            saida_printf("released at t = %.1f s, recording %.0f s...\n", tt, DUR);
        }
        if (t_solto < 0 && tt > ESPERA_MAX) {
            *erro = "did not detect the release";
            break;
        }
        if (t_solto >= 0 && tt > t_solto + DUR) break;
    }
    controle_habilita(false);
    saida_printf("%d samples, driver off (redo the homing)\n", n);
    return *erro ? -1 : n;
}

/* Centre of the recorded oscillation -> corrects the θ2 zero and the recorded samples. */
static const char *zera_pelo_centro(int n, int isolto)
{
    double c;
    int k;
    const char *e = centro(s_phi, isolto, n, &c, &k);
    if (e) return e;
    controle_desloca_pendulo((float)-c);
    for (int i = 0; i < n; i++) s_phi[i] -= (float)c;
    embarcado_zero_calibrado();
    saida_printf("θ2 zero from the centre of the oscillation (%d triplets of extremes): corrected by %+.4f rad (%+.2f°)\n", k,
                 -c, -c * 180 / PI);
    return NULL;
}

const char *ident_centro(const float *phi, int n, double *c, int *ntrincas)
{
    return centro(phi, 0, n, c, ntrincas);
}

const char *ident_calibra(void)
{
    if (embarcado_ativo()) return "a run is in progress";
    if (controle_estado() == EST_RODANDO || controle_estado() == EST_HOMING) return "the loop is busy";
    const char *erro;
    int isolto, n = grava(&erro, &isolto);
    if (n < 0) return erro;
    return zera_pelo_centro(n, isolto);
}

const char *ident_roda(double l2)
{
    if (embarcado_ativo()) return "a run is in progress";
    if (controle_estado() == EST_RODANDO || controle_estado() == EST_HOMING) return "the loop is busy";
    if (!(l2 > 0.01 && l2 < 1)) return "give the measured l2 in metres (e.g. furuta -ident 0.085)";
    double m2, g;
    embarcado_massa(&m2, &g);
    const char *erro;
    int isolto, n = grava(&erro, &isolto);
    if (n < 0) return erro;
    erro = zera_pelo_centro(n, isolto);           // the zero crossings of the period need the right zero
    if (erro) saida_printf("zero not corrected: %s\n", erro);
    return analisa(n, g, l2, m2);
}
