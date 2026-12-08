/* Table tilt from the arm sweep (furuta -inclina; also in -auto, between the homing and the start).
 *
 * With the arm axis off the vertical, the pendulum turns with the arm and the true vertical, seen in the plane in
 * which it swings (perpendicular to the arm), moves away from the θ2 zero by
 *     δ(θ1) = −gx·sin θ1 + gy·cos θ1 + error of the encoder zero,
 * with (gx, gy) the table tilt [rad]. Hanging or upright, the pendulum lies along the same vertical, so
 * measuring δ below gives the true top. Without the correction, the control balances around the encoder θ2 = 0, the
 * real pendulum leans, and the arm drifts to some θ1 to hold that.
 *
 * inclinacao.pontos = 1 (default of -auto): only the zero, with one oscillation at θ1 = 0 (~8 s), and sine/cosine from the config.
 *
 * Sweep: the arm stops at `pontos` evenly spaced positions in the homing travel (the moves are made
 * by the 1 kHz loop, controle_vai/controle_excita: commanding the acceleration from here, at 10 ms, with the reading one period
 * late, left the arm oscillating around the target without ever settling). At each one the arm excites the pendulum at
 * resonance, θ̈1 = A cos(ωn t) for `ciclos` cycles (it ends still at the same place, after moving up to 2A/ωn²),
 * stays still and records `grava` s; the centre of the oscillation (ident_centro: the same as furuta -calibra, immune to dry
 * friction) is δ at that θ1.
 *
 * Excitation: hanging, φ̈ = −ωn² φ − k θ̈1 with k = L1·l2/(J/m2) ([fisico] section). At resonance, from
 * rest, the amplitude grows as k·A·t/(2ωn): N cycles (t = 2πN/ωn) give  amplitude = k·A·π·N/ωn², so
 * A = amplitude·ωn²/(k·π·N). A short jerk (+a, −a, +a) with 20 rad/s² gave only ~0.13 rad without friction (k ≈ 0.66:
 * the effective arm is short), and the dry friction killed the oscillation before 3 triplets.
 *
 * Least-squares fit of  δ = s·sin θ1 + q·(cos θ1 − 1) + c:  c = δ(0) goes to the encoder zero
 * (θ2 at rest below at θ1 = 0 becomes π), and s, q go to inclinacao.seno/cosseno (controlador_inclinacao). With the
 * limited travel (~±80°), c and a plain cos θ1 term would be almost collinear; with (cos θ1 − 1), c is well
 * determined and q only takes the curvature. What matters for the control is the sum, inside the measured travel. */
#include "controle.h"
#include "embarcado.h"
#include "ident.h"
#include "inclina.h"
#include "operacao.h"
#include "saida.h"

#include <math.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PI 3.14159265358979323846
#define TAM 0.01           /* sampling of the recording [s] (ident_centro expects 10 ms) */
#define MARGEM 0.05f       /* from the software limit, beyond the excursion of the excitation [rad] */
#define PONTOS_MAX 15
#define PONTOS_INCLINA 7   /* furuta -inclina: the whole table, whatever the inclinacao.pontos of -auto */
#define GRAVA_MAX 8.0      /* stopped in READY for 10 s, the loop switches the driver off (DESLIGA_OCIOSO_MS) */
#define NMAX 802           /* GRAVA_MAX / TAM + margin */

static float s_phi[NMAX];

/* Waits for the move of the loop to end (controle_vai/controle_excita). NULL if it ended in READY. */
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

/* Resonant excitation (by the loop, at 1 kHz: it ends still at the same place) and records n samples of φ = θ2 − π with
 * the arm still. Mean θ1 of the recording in *t1, largest |φ − mean| in *amp. NULL on success. */
static const char *oscila_e_grava(float A, float wn, int ciclos, int n, double *t1, double *amp)
{
    if (!controle_excita(A, wn, ciclos)) return "the loop did not accept the excitation (not in READY)";
    const char *e = espera_mov(2 + ciclos * 6.3 / wn);
    if (e) return e;
    double soma = 0;
    TickType_t ultimo = xTaskGetTickCount();
    for (int i = 0; i < n; i++) {
        if (operacao_abortada()) return "interrupted (-stop)";
        xTaskDelayUntil(&ultimo, pdMS_TO_TICKS((int)(TAM * 1000)));
        leitura_t x;
        controle_leitura(&x);
        s_phi[i] = x.t2 - (float)PI;
        soma += x.t1;
    }
    *t1 = soma / n;
    double media = 0;
    for (int i = 0; i < n; i++) media += s_phi[i] / n;
    *amp = 0;
    for (int i = 0; i < n; i++) *amp = fmax(*amp, fabs(s_phi[i] - media));
    if (controle_estado() != EST_PRONTO) return controle_erro()[0] ? controle_erro() : "the loop left READY";
    return NULL;
}

/* Solves A·p = b (3x3) by Gaussian elimination with partial pivoting. false if singular. */
static bool resolve3(double A[3][3], double b[3], double p[3])
{
    for (int c = 0; c < 3; c++) {
        int piv = c;
        for (int r = c + 1; r < 3; r++)
            if (fabs(A[r][c]) > fabs(A[piv][c])) piv = r;
        if (fabs(A[piv][c]) < 1e-12) return false;
        for (int k = 0; k < 3; k++) {
            double t = A[c][k];
            A[c][k] = A[piv][k], A[piv][k] = t;
        }
        double t = b[c];
        b[c] = b[piv], b[piv] = t;
        for (int r = c + 1; r < 3; r++) {
            double f = A[r][c] / A[c][c];
            for (int k = c; k < 3; k++) A[r][k] -= f * A[c][k];
            b[r] -= f * b[c];
        }
    }
    for (int r = 2; r >= 0; r--) {
        double s = b[r];
        for (int k = r + 1; k < 3; k++) s -= A[r][k] * p[k];
        p[r] = s / A[r][r];
    }
    return true;
}

const char *inclina_roda(bool varredura)
{
    if (embarcado_ativo()) return "a run is in progress";
    if (controle_estado() != EST_PRONTO && controle_estado() != EST_RODANDO) return "do the homing first (furuta -home)";
    inclinacao_params ip;
    embarcado_inclinacao_params(&ip);
    int pontos = !varredura ? ip.pontos : ip.pontos >= 4 ? ip.pontos : PONTOS_INCLINA;
    if (pontos != 1 && (pontos < 4 || pontos > PONTOS_MAX)) return "inclinacao.pontos: 1 (zero only) or 4..15";
    if (!(ip.grava >= 2 && ip.grava <= GRAVA_MAX)) return "inclinacao.grava outside 2..8 s";
    if (!(ip.amplitude > 0.05 && ip.amplitude <= 2.0)) return "inclinacao.amplitude outside 0.05..2 rad";
    if (ip.ciclos < 1 || ip.ciclos > 10) return "inclinacao.ciclos outside 1..10";
    if (!(ip.wn > 1 && ip.k > 0.01)) return "[fisico] section without valid L1/l2/I2/m2";
    double a_exc = ip.amplitude * ip.wn * ip.wn / (ip.k * PI * ip.ciclos);
    if (a_exc > 50) return "the excitation would go above 50 rad/s² (lower inclinacao.amplitude or raise ciclos)";
    float excursao = (float)(2 * a_exc / (ip.wn * ip.wn));
    float L = controle_limite() - excursao - MARGEM;
    if (L < 0.3f) return "travel too short for the sweep (lower inclinacao.amplitude)";
    int n = (int)lround(ip.grava / TAM);
    saida_aviso("tilt sweep: %d positions at θ1 = ±%.2f rad; excitation %.1f rad/s² x %d cycles of %.3f s "
                "(pendulum up to %.2f rad without friction, arm ±%.2f rad); %.1f s recorded at each",
                pontos, (double)L, a_exc, ip.ciclos, 2 * PI / ip.wn, ip.amplitude, (double)excursao, ip.grava);

    double th[PONTOS_MAX], d[PONTOS_MAX];
    int m = 0;
    const char *erro = NULL;
    for (int k = 0; k < pontos; k++) {
        float alvo = pontos == 1 ? 0.0f : -L + 2 * L * k / (pontos - 1);
        if ((erro = vai(alvo))) break;
        double t1;
        double amp;
        if ((erro = oscila_e_grava((float)a_exc, (float)ip.wn, ip.ciclos, n, &t1, &amp))) break;
        double c;
        int trincas;
        const char *e = ident_centro(s_phi, n, &c, &trincas);
        if (e) {
            saida_aviso("  θ1 %+.3f: amplitude %.3f rad, discarded (%s; raise inclinacao.amplitude)", t1, amp, e);
            continue;
        }
        th[m] = t1, d[m] = c;
        saida_aviso("  θ1 %+.3f rad: amplitude %.3f rad, centre %+.4f rad (%+.2f°), %d triplets", t1, amp, c,
                    c * 180 / PI, trincas);
        m++;
    }
    const char *volta = erro ? NULL : vai(0.0f);   // arm in the middle for the start
    if (erro) return erro;
    if (volta) return volta;
    if (pontos == 1) {                            // zero only: centre at θ1 ≈ 0 minus the tilt from the config
        if (m < 1) return "the oscillation did not give the centre: zero not corrected";
        double c = d[0] - (ip.seno * sin(th[0]) + ip.cosseno * (cos(th[0]) - 1));
        controle_desloca_pendulo((float)-c);
        embarcado_zero_calibrado();
        saida_aviso("θ2 zero from the centre of the oscillation at θ1 = %+.3f: corrected by %+.4f rad (%+.2f°)", th[0], -c,
                    -c * 180 / PI);
        return NULL;
    }
    if (m < 4) return "fewer than 4 positions with enough oscillation: nothing fitted";

    /* least squares on [sin θ1, cos θ1 − 1, 1] */
    double A[3][3] = {{0}}, b[3] = {0}, p[3];
    for (int i = 0; i < m; i++) {
        double f[3] = {sin(th[i]), cos(th[i]) - 1, 1};
        for (int r = 0; r < 3; r++) {
            for (int s = 0; s < 3; s++) A[r][s] += f[r] * f[s];
            b[r] += f[r] * d[i];
        }
    }
    if (!resolve3(A, b, p)) return "singular fit (positions too close?)";
    double ssr = 0;
    for (int i = 0; i < m; i++) {
        double r = d[i] - (p[0] * sin(th[i]) + p[1] * (cos(th[i]) - 1) + p[2]);
        ssr += r * r;
    }
    double rms = sqrt(ssr / m), beta = hypot(p[0], p[1]);
    double var = 0;                               /* how much the true top moves inside the travel */
    for (int i = 0; i < m; i++) var = fmax(var, fabs(p[0] * sin(th[i]) + p[1] * (cos(th[i]) - 1)));

    controle_desloca_pendulo((float)-p[2]);       // θ2 at rest below at θ1 = 0 becomes π
    embarcado_zero_calibrado();
    if (!embarcado_inclinacao_define(p[0], p[1])) return "could not store it (run in progress?)";
    saida_aviso("fit: δ(θ1) = %+.4f·sin θ1 %+.4f·(cos θ1 − 1) %+.4f rad | rms residual %.4f rad (%.2f°)",
                 p[0], p[1], p[2], rms, rms * 180 / PI);
    saida_aviso("table tilt ≈ %.2f° (the true top moves up to %.2f° in the measured travel); θ2 zero "
                 "corrected by %+.4f rad (%+.2f°)",
                 beta * 180 / PI, var * 180 / PI, -p[2], -p[2] * 180 / PI);
    saida_aviso("written to flash: seno = %.4f, cosseno = %.4f (holds after boot; ini -show shows it); top "
                "offset (trim.valor) kept. The motor got warm: let it cool down before the start",
                p[0], p[1]);
    if (rms > 0.01) saida_aviso("WARNING: high residual: pendulum touching, play in the encoder or table moving?");
    return NULL;
}
