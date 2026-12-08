/* Long operations in their own task: state machine (operacao.h).
 *
 * The terminal command only stores the request and wakes the task; it goes from state to state every TICK_MS until it is back at
 * OP_LIVRE. The states that wait for the loop (stop, homing, run) are polled at every tick; the ones that are a whole
 * routine (inclina_roda, ident_roda, ident_calibra, excitacao_roda) run at once and check operacao_abortada() in their loops.
 *
 *   home     HOMING
 *   auto     ESPERA_PARAR -> HOMING -> ZERO (if inclinacao.pontos > 0) -> PARTIDA
 *   lote     ESPERA_PARAR -> HOMING -> ZERO -> [PARTIDA -> ENSAIO -> HOMING]* n
 *   inclina  INCLINA          calibra  CALIBRA          ident  IDENT
 *   excita   [HOMING ->] EXCITA (the homing only if the loop is not in READY: the driver switches off after 10 s still)
 *
 * -auto ends at PARTIDA: the run goes on in embarcado.c (core 1), stopped by -stop as always. The batch waits for
 * each run (ENSAIO) and only starts with the pendulum still, hanging (the start condition of the run itself).
 *
 * -stop (operacao_aborta) in any state: the next tick switches the run off, switches the driver off if the arm was moving
 * (homing, sweep) and goes back to LIVRE; in the batch, restores ensaio.lado and ensaio.duracao. */
#include "operacao.h"

#include "controle.h"
#include "embarcado.h"
#include "excitacao.h"
#include "ident.h"
#include "inclina.h"
#include "saida.h"
#include "stepper.h"

#include <math.h>
#include <stdio.h>

#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PI 3.14159265358979323846
#define TICK_MS 20
#define PARADO_MS 1000        /* ESPERA_PARAR: θ2 varying less than PARADO_RAD for this long */
#define PARADO_RAD 0.01f
#define ESPERA_MAX_MS 20000   /* ...or gives up waiting (zeroes it anyway, with a warning) */
#define PARTIDA_MS 1000       /* ENSAIO: time for the embedded control to become active after switching it on */
#define LOTE_MAX 40

static TaskHandle_t s_tarefa;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile op_estado s_estado = OP_LIVRE;
static volatile bool s_ocupada, s_aborta;
static op_pedido s_ped;
static double s_arg;
static int s_dur;

/* State of each stage (only the task touches it). */
static int s_ms;                       /* time in the current state */
static float s_th_min, s_th_max;       /* ESPERA_PARAR */
static int s_quieto_ms;

/* Batch */
static int s_rodada, s_n;
static int s_lado0;
static double s_dur0;
static int s_feitas[2], s_limpas[2], s_quedas[2], s_subiram[2];
static double s_soma_topo[2];

const char *operacao_pedido_nome(op_pedido p)
{
    switch (p) {
        case PED_HOME: return "home";
        case PED_AUTO: return "auto";
        case PED_INCLINA: return "inclina";
        case PED_CALIBRA: return "calibra";
        case PED_IDENT: return "ident";
        case PED_LOTE: return "lote";
        case PED_EXCITA: return "excita";
    }
    return "?";
}

static const char *nome_estado(op_estado e)
{
    switch (e) {
        case OP_LIVRE: return "free";
        case OP_ESPERA_PARAR: return "waiting for the pendulum to stop";
        case OP_HOMING: return "homing";
        case OP_ZERO: return "zero from the oscillation";
        case OP_INCLINA: return "table sweep";
        case OP_CALIBRA: return "free oscillation (zero)";
        case OP_IDENT: return "free oscillation (ident)";
        case OP_EXCITA: return "excitation (identification)";
        case OP_PARTIDA: return "start";
        case OP_ENSAIO: return "run";
    }
    return "?";
}

const char *operacao_nome(void)
{
    static char buf[64];
    op_estado e = s_estado;
    if (e == OP_LIVRE) return "free";
    if (s_ped == PED_LOTE)
        snprintf(buf, sizeof(buf), "batch %d/%d: %s", s_rodada + 1, s_n, nome_estado(e));
    else
        snprintf(buf, sizeof(buf), "%s: %s", operacao_pedido_nome(s_ped), nome_estado(e));
    return buf;
}

bool operacao_ocupada(void) { return s_ocupada; }
op_estado operacao_estado(void) { return s_estado; }
bool operacao_abortada(void) { return s_aborta; }

void operacao_aborta(void)
{
    if (s_ocupada) s_aborta = true;
}

const char *operacao_pede(op_pedido p, double arg, int dur)
{
    if (p == PED_IDENT && !(arg > 0.01 && arg < 1)) return "give the measured l2 in metres (e.g. furuta -ident 0.085)";
    if (p == PED_LOTE && (arg < 1 || arg > LOTE_MAX)) return "n between 1 and 40";
    if (p == PED_LOTE && (dur < 5 || dur > 60)) return "duration between 5 and 60 s";
    if (p == PED_EXCITA && (arg < 1 || arg > 20)) return "n between 1 and 20 (e.g. furuta -excita 5)";
    if (embarcado_ativo()) return "a run is in progress (furuta -stop)";
    bool aceito = false;
    taskENTER_CRITICAL(&s_mux);
    if (!s_ocupada) {
        s_ocupada = true, s_aborta = false;
        s_ped = p, s_arg = arg, s_dur = dur;
        aceito = true;
    }
    taskEXIT_CRITICAL(&s_mux);
    if (!aceito) return "an operation is in progress (furuta -stop interrupts it)";
    xTaskNotifyGive(s_tarefa);
    return NULL;
}

/* ---------------------------------------------------------------- transitions */

static void entra(op_estado e)
{
    s_estado = e;
    s_ms = 0;
    if (e == OP_ESPERA_PARAR) s_quieto_ms = 0;
}

/* After the homing (and the ZERO that comes from it) in -auto and in the 1st round of the batch. */
static op_estado depois_do_homing(void)
{
    inclinacao_params ip;
    embarcado_inclinacao_params(&ip);
    if (s_ped == PED_LOTE && s_rodada > 0) return OP_PARTIDA;   // next rounds: only the homing
    return ip.pontos > 0 ? OP_ZERO : OP_PARTIDA;
}

static void curso(void)
{
    saida_aviso("ready: half travel %.4f rad, software limit ±%.4f rad", (double)controle_meio_curso(),
                (double)controle_limite());
}

/* ESPERA_PARAR: one reading is not enough (right after a -stop the pendulum still swings); by the position and not by
 * dθ2, which at rest on the border between two encoder counts gives spikes of ~0.8 rad/s. NULL while waiting. */
static bool espera_parar(void)
{
    leitura_t x;
    controle_leitura(&x);
    if (s_quieto_ms == 0) s_th_min = s_th_max = x.t2;
    s_th_min = fminf(s_th_min, x.t2), s_th_max = fmaxf(s_th_max, x.t2);
    s_quieto_ms = s_th_max - s_th_min < PARADO_RAD ? s_quieto_ms + TICK_MS : 0;
    if (s_quieto_ms < PARADO_MS && s_ms < ESPERA_MAX_MS) return false;
    controle_zera_pendulo();
    saida_aviso("%s: θ2 = π (pendulum %s, hanging, %.1f s waiting); homing...", operacao_pedido_nome(s_ped),
                s_quieto_ms >= PARADO_MS ? "still" : "STILL SWINGING", s_ms * 1e-3);
    return true;
}

/* PARTIDA: swing-up side and switch the control on. -auto: from the sign of the top offset (ensaio.lado_auto ·
 * sign(trim.valor)), drawn at random (hardware RNG) if lado_auto = 0 or the offset is zero. Batch: alternates +π, −π, ...
 * It stays in the configuration in use, like an ini -set ensaio.lado (ini -show shows it). */
static const char *partida(void)
{
    int lado;
    if (s_ped == PED_LOTE) {
        lado = (s_rodada % 2 == 0) ? 1 : -1;
        saida_aviso("batch %d/%d: swings up through %s", s_rodada + 1, s_n, lado > 0 ? "+π" : "−π");
    } else {
        lado = embarcado_lado_auto();
        const bool sorteado = lado == 0;
        if (sorteado) lado = (esp_random() & 1U) ? 1 : -1;
        const double off = embarcado_offset_topo();
        saida_aviso("-auto: side %+d (swings up through %s) %s; top offset %+.4f rad (%+.2f°); start", lado,
                    lado > 0 ? "+π" : "−π", sorteado ? "drawn at random" : "from the sign of the offset (ensaio.lado_auto)", off,
                    off * 180 / PI);
    }
    if (!embarcado_config(lado > 0 ? "ensaio.lado=1" : "ensaio.lado=-1")) return "could not change the side";
    const char *e = embarcado_liga(1);
    if (e) return e;
    saida_aviso("control on: waiting for the start condition");
    return NULL;
}

/* ENSAIO (batch): true when the round has ended (the result is already counted). */
static bool ensaio_acabou(void)
{
    if (embarcado_ativo() || s_ms < PARTIDA_MS) return false;
    ensaio_resultado r;
    if (!embarcado_ultimo_resultado(&r)) return true;
    const int lado = (s_rodada % 2 == 0) ? 1 : -1, j = lado > 0 ? 0 : 1;
    s_feitas[j]++;
    s_quedas[j] += r.quedas;
    if (r.t_topo >= 0) s_subiram[j]++, s_soma_topo[j] += r.t_topo;
    const bool limpa = r.t_topo >= 0 && r.t_topo < 1.0 && r.quedas == 0;
    s_limpas[j] += limpa;
    saida_aviso("batch %d/%d %s: %s, top at %.2f s, %d falls, %d%% at the top, driver %.1f -> %.1f °C (%s)",
                s_rodada + 1, s_n, lado > 0 ? "+π" : "−π", limpa ? "CLEAN" : r.partiu ? "bad" : "did not start",
                r.t_topo, r.quedas, r.pct_topo, r.temp_ini, r.temp_fim, r.motivo);
    return true;
}

static void lote_inicio(void)
{
    s_n = (int)s_arg;
    s_rodada = 0;
    for (int j = 0; j < 2; j++) s_feitas[j] = s_limpas[j] = s_quedas[j] = s_subiram[j] = 0, s_soma_topo[j] = 0;
    embarcado_ensaio_atual(&s_lado0, &s_dur0);
    char par[40];
    snprintf(par, sizeof(par), "ensaio.duracao=%d", s_dur);
    embarcado_config(par);
    saida_aviso("batch: %d swing-ups of %d s alternating the side (-stop interrupts)", s_n, s_dur);
}

static void lote_fim(void)
{
    for (int j = 0; j < 2; j++)
        saida_aviso("batch, side %s: %d/%d clean (top < 1 s and 0 falls), mean top %.2f s, %d falls in total",
                    j == 0 ? "+π" : "−π", s_limpas[j], s_feitas[j],
                    s_subiram[j] ? s_soma_topo[j] / s_subiram[j] : -1.0, s_quedas[j]);
    char par[40];
    snprintf(par, sizeof(par), "ensaio.lado=%d", s_lado0);
    embarcado_config(par);
    snprintf(par, sizeof(par), "ensaio.duracao=%g", s_dur0);
    embarcado_config(par);
}

/* One tick of the machine. Returns the next state; *erro != NULL ends the operation with a failure. */
static op_estado passo(op_estado e, const char **erro)
{
    switch (e) {
        case OP_ESPERA_PARAR:
            return espera_parar() ? OP_HOMING : e;

        case OP_HOMING: {
            if (s_ms == 0) {   // entry
                if (!controle_homing()) *erro = "the loop is running";
                return e;
            }
            if (controle_estado() == EST_HOMING) return e;
            if (controle_estado() != EST_PRONTO) {
                *erro = controle_erro()[0] ? controle_erro() : "the homing did not end in READY";
                return e;
            }
            int32_t perdidos;
            bool solto;
            if (controle_desvio_homing(&perdidos, &solto))   // ±2-3 steps is the repeatability of the switches
                saida_aviso("steps lost since the last homing: %+ld (%+.2f°)%s", (long)perdidos,
                            perdidos / (double)PASSOS_POR_RAD * 180 / PI,
                            solto ? " - the driver went off in between: the arm may have been moved" : "");
            curso();
            if (s_ped == PED_EXCITA) return OP_EXCITA;
            return s_ped == PED_HOME ? OP_LIVRE : depois_do_homing();
        }

        case OP_ZERO:
            *erro = inclina_roda(false);
            return OP_PARTIDA;

        case OP_INCLINA:
            *erro = inclina_roda(true);
            return OP_LIVRE;

        case OP_CALIBRA:
            *erro = ident_calibra();
            return OP_LIVRE;

        case OP_IDENT:
            *erro = ident_roda(s_arg);
            return OP_LIVRE;

        case OP_EXCITA:
            *erro = excitacao_roda((int)s_arg);
            return OP_LIVRE;

        case OP_PARTIDA:
            *erro = partida();
            return s_ped == PED_LOTE ? OP_ENSAIO : OP_LIVRE;

        case OP_ENSAIO:
            if (!ensaio_acabou()) return e;
            if (++s_rodada >= s_n) return OP_LIVRE;
            return OP_HOMING;   // the driver switches off at the end of each run: homing again

        case OP_LIVRE:
            break;
    }
    return OP_LIVRE;
}

static op_estado primeiro_estado(op_pedido p)
{
    switch (p) {
        case PED_HOME: return OP_HOMING;
        case PED_AUTO: return OP_ESPERA_PARAR;
        case PED_LOTE: return OP_ESPERA_PARAR;
        case PED_INCLINA: return OP_INCLINA;
        case PED_CALIBRA: return OP_CALIBRA;
        case PED_IDENT: return OP_IDENT;
        case PED_EXCITA: return controle_estado() == EST_PRONTO ? OP_EXCITA : OP_HOMING;
    }
    return OP_LIVRE;
}

/* What is left behind by a -stop or an error: neither the arm moving nor the run switched on. */
static void limpa(op_estado e)
{
    if (embarcado_ativo()) embarcado_desliga();
    if (e == OP_HOMING || e == OP_ZERO || e == OP_INCLINA || e == OP_EXCITA) controle_habilita(false);
}

static void tarefa(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const op_pedido p = s_ped;
        if (p == PED_LOTE) lote_inicio();
        op_estado e = primeiro_estado(p);
        entra(e);
        const char *erro = NULL;
        TickType_t ultimo = xTaskGetTickCount();
        while (e != OP_LIVRE) {
            if (s_aborta) {
                limpa(e);
                saida_aviso("%s interrupted (-stop) at: %s", operacao_pedido_nome(p), nome_estado(e));
                break;
            }
            op_estado prox = passo(e, &erro);
            if (erro) {
                limpa(e);
                saida_erro("%s: error at %s: %s", operacao_pedido_nome(p), nome_estado(e), erro);
                break;
            }
            if (prox != e) {
                entra(prox);
                e = prox;
                continue;   // the entry of the next state already in this tick
            }
            vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(TICK_MS));
            s_ms += TICK_MS;
        }
        if (p == PED_LOTE) lote_fim();
        if (!erro && !s_aborta) saida_aviso("%s: done", operacao_pedido_nome(p));
        entra(OP_LIVRE);
        taskENTER_CRITICAL(&s_mux);
        s_ocupada = false, s_aborta = false;
        taskEXIT_CRITICAL(&s_mux);
    }
}

void operacao_init(void)
{
    // core 0, below the communication (10) and the shell (9): the blocking routines (inclina, ident) use
    // xTaskDelayUntil of 10 ms and do not hold the core
    xTaskCreatePinnedToCore(tarefa, "operacao", 6144, NULL, 5, &s_tarefa, 0);
}
