#include "config.h"
#include "controle.h"
#include "excita.h"
#include "encoder.h"
#include "gravador.h"
#include "homing.h"
#include "stepper.h"

#include <math.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PI_F 3.14159265359f

// ------------------------------------------------------------- shared state (core 0 <-> core 1)
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static leitura_t s_leitura;
static volatile estado_t s_estado = EST_OCIOSO;
static const char *volatile s_erro = "";
static volatile bool s_fim_neg, s_fim_pos, s_flt;
static volatile float s_meio_curso = 0.0f, s_limite = 0.0f;

// requests from the communication task, consumed by the loop
static volatile float s_a_cmd = 0.0f;
static volatile int64_t s_t_cmd = 0;
static volatile bool s_novo_cmd = false;
static volatile bool s_ped_homing, s_ped_origem, s_ped_zera, s_ped_desloca;
static volatile float s_desloca;
static volatile int s_ped_hab = -1;
// moves made by the loop itself (at 1 kHz, without the delay of a task commanding acceleration): 1 = go to
// s_mov_alvo with a trapezoidal profile, 2 = excitation θ̈1 = A cos(w t) for N cycles (ends still at the same place),
// 3 = velocity multisine (excita.h) recording θ2 and the commanded velocity every s_grava_dec ms
static volatile int s_ped_mov = 0;
static const excita_sinal *volatile s_sinal;
static float *s_grava_t2, *s_grava_v;
static int s_grava_max, s_grava_dec;
static volatile int s_gravadas;
static volatile float s_mov_alvo, s_mov_A, s_mov_w;
static volatile int s_mov_ciclos;
static volatile bool s_movendo = false;
// the loop accepted the last move request (s_movendo alone is not enough: a move that already starts at the target, like
// the vai(0) right after the homing, which stops at ±1 step from the centre, ends in the same ms it was accepted)
static volatile bool s_mov_aceito = false;
// Rest with the motor released (controle_solta_braco): cuts the current through the EN of the DRV8825, which keeps the
// indexer position (switched back on, the rotor returns to the same microstep). Only in READY/RUN; never switches back on a driver that was
// really switched off (controle_habilita, fault).
static volatile bool s_ped_solta = false;
static bool s_solta = false;
static volatile bool s_pronto_init = false;

// sample for the embedded control: every s_amostra_ms the loop copies the reading and wakes the subscribed task
static TaskHandle_t volatile s_assinante = NULL;
static volatile int s_amostra_ms = 20;
static leitura_t s_amostra;
static volatile int64_t s_amostra_us;   // esp_timer of the ms in which s_amostra was read
static int s_cont_amostra = 0;

// ------------------------------------------------------------- loop state (core 1 only)
static float s_v = 0.0f;               // commanded arm velocity (rad/s)
static int64_t s_t_pronto = 0;         // last time the loop was not in PRONTO (us)
static int32_t s_offset = 0;           // steps at theta1 = 0
// Lost steps: the homing finds the switches again; the new centre minus the previous one (s_offset) is what the motor
// did not move since the last homing (the firmware counts the steps sent, not the steps made).
static bool s_centro_ok = false;       // s_offset came from a homing
static bool s_solto = false;           // the driver went off since the last homing (the arm may have been moved)
static volatile bool s_desvio_ok = false, s_desvio_solto = false;
static volatile int32_t s_desvio = 0;
static int s_erros_enc = 0;
static int s_mov = 0, s_mov_k = 0;     // move in progress (s_ped_mov) and ms since its start

typedef struct {
    gpio_num_t pino;
    bool estado;
    int cont;
} chave_t;

static chave_t s_chave_neg = {PIN_FIM_NEG, false, 0};
static chave_t s_chave_pos = {PIN_FIM_POS, false, 0};

static bool debounce(chave_t *c)
{
    bool bruto = gpio_get_level(c->pino) == FIM_NIVEL_ATIVO;
    if (bruto == c->estado) c->cont = 0;
    else if (++c->cont >= FIM_DEBOUNCE_MS * CTRL_HZ / 1000) {
        c->estado = bruto;
        c->cont = 0;
    }
    return c->estado;
}

static float rampa(float v, float alvo, float dv)
{
    if (alvo > v + dv) return v + dv;
    if (alvo < v - dv) return v - dv;
    return alvo;
}

static void falha(const char *msg)
{
    s_erro = msg;
    s_estado = EST_FALHA;
    s_v = 0.0f;
    stepper_habilita(false);
    s_solto = true;
}

#define MOV_TAU 0.05f   // at the end of a move to a position: v = error / tau (arrives without overshoot)

static void fim_mov(void)
{
    s_mov = 0;
    s_movendo = false;
}

// One ms of a loop move (s_mov). Returns the new velocity; ends the move when it arrives.
static float malha_movimento(float theta1, float dt)
{
    float v = s_v;
    if (s_mov == 1) {
        float e = s_mov_alvo - theta1;
        float mag = fminf(fminf(HOMING_V, sqrtf(2.0f * HOMING_A * fabsf(e))), fabsf(e) / MOV_TAU);
        v = rampa(s_v, copysignf(mag, e), HOMING_A * dt);
        if (fabsf(e) < 0.003f && fabsf(v) < 0.06f) {   // 0.003 rad = ~1.5 step
            v = 0.0f;
            fim_mov();
        }
    } else if (s_mov == 3) {
        const excita_sinal *si = s_sinal;
        float t = (float)(++s_mov_k) * dt;
        if (t < si->T) {
            v = excita_v(si, t);
        } else {
            v = 0.0f;
            fim_mov();
        }
    } else {
        float t = (float)(++s_mov_k) * dt, w = s_mov_w;
        if (t < (float)s_mov_ciclos * 6.28318530718f / w) {
            v = s_mov_A / w * sinf(w * t);              // exact integral of A cos(w t): no drift
        } else {
            v = 0.0f;                                   // the integral goes back to zero: removes the float residue
            fim_mov();
        }
    }
    float parada = v * v / (2.0f * A_MAX);              // same software limits as malha_rodando
    if ((v > 0 && theta1 + parada >= s_limite) || (v < 0 && theta1 - parada <= -s_limite)) {
        v = rampa(s_v, 0.0f, A_MAX * dt);
        fim_mov();
    }
    return v;
}

// Integrates the requested acceleration, braking before the software limits (stopping distance with A_MAX).
static float malha_rodando(float theta1, float dt)
{
    float a = s_a_cmd;
    if (a > A_MAX) a = A_MAX;
    if (a < -A_MAX) a = -A_MAX;
    float v = s_v + a * dt;
    float parada = v * v / (2.0f * A_MAX);
    if (v > 0 && theta1 + parada >= s_limite) v = fmaxf(s_v - A_MAX * dt, 0.0f);
    if (v < 0 && theta1 - parada <= -s_limite) v = fminf(s_v + A_MAX * dt, 0.0f);
    return v;
}

static void processa_pedidos(int32_t passos)
{
    if (s_ped_hab >= 0) {
        s_ped_solta = false, s_solta = false;
        bool ligar = s_ped_hab;
        s_ped_hab = -1;
        s_v = 0.0f;
        stepper_habilita(ligar);
        if (!ligar) s_solto = true;
        s_estado = EST_OCIOSO;          // with the driver off the arm may have been moved: redo the homing
        s_erro = "";
    }
    if (s_ped_zera) {
        s_ped_zera = false;
        encoder_define(PI_F);
    }
    if (s_ped_desloca) {
        encoder_desloca(s_desloca);
        s_ped_desloca = false;
    }
    if (s_ped_origem) {
        s_ped_origem = false;
        if (s_estado != EST_HOMING && s_estado != EST_RODANDO) {
            s_offset = passos;
            s_centro_ok = false;            // manual origin: not a homing centre
            s_meio_curso = LIM_SEM_HOMING_RAD;
            s_limite = LIM_SEM_HOMING_RAD;
            s_v = 0.0f;
            s_erro = "";
            stepper_habilita(true);
            s_estado = EST_PRONTO;
        }
    }
    if (s_ped_mov) {
        if (s_estado == EST_PRONTO) {
            s_mov = s_ped_mov;
            s_mov_k = 0;
            s_movendo = true;
            s_gravadas = 0;
        }
        s_mov_aceito = s_movendo;
        s_ped_mov = 0;
    }
    if (s_ped_homing) {
        s_ped_solta = false, s_solta = false;
        s_mov = 0;
        s_movendo = false;
        s_ped_homing = false;
        s_v = 0.0f;
        s_erro = "";
        stepper_habilita(true);
        homing_inicia(passos);
        s_estado = EST_HOMING;
    }
}

static void tarefa(void *arg)
{
    static const char *TAG = "controle";
    ESP_LOGI(TAG, "stepper_init");
    stepper_init();
    ESP_LOGI(TAG, "encoder_init");
    esp_err_t enc = encoder_init();
    ESP_LOGI(TAG, "encoder: %s (%s)", encoder_nome(), esp_err_to_name(enc));
    gpio_config_t in = {
        .pin_bit_mask = (1ULL << PIN_FIM_NEG) | (1ULL << PIN_FIM_POS),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = FIM_PULL_UP,
        .pull_down_en = !FIM_PULL_UP,
    };
    gpio_config(&in);
    // nFAULT is open drain: internal pull-up (on the S3 every pin has one; on the ESP32 GPIO34 did not and it was external only)
    gpio_config_t flt = {.pin_bit_mask = 1ULL << PIN_FLT, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&flt);
    ESP_LOGI(TAG, "inputs ok, loop at %d Hz", CTRL_HZ);
    s_pronto_init = true;

    const float dt = 1.0f / CTRL_HZ;
    TickType_t ultimo = xTaskGetTickCount();
    for (;;) {
        xTaskDelayUntil(&ultimo, pdMS_TO_TICKS(1000 / CTRL_HZ));
        int32_t passos = stepper_passos();
        processa_pedidos(passos);

        // sensors
        if (encoder_ok()) {
            if (encoder_atualiza(dt)) s_erros_enc = 0;
            else if (++s_erros_enc >= ENC_ERROS_MAX && s_estado != EST_FALHA) falha("ENCODER_I2C");
        }
        bool fneg = debounce(&s_chave_neg), fpos = debounce(&s_chave_pos);
        // filtered nFAULT: each reading at 0 adds, each at 1 subtracts. A noise spike from the motor does not abort the run;
        // a real fault (undervoltage stays at 0; overcurrent comes back every 1.6 ms) adds up in a few ms
        static int cont_flt = 0;
        if (USA_PINO_FALHA && gpio_get_level(PIN_FLT) == 0) cont_flt++;
        else if (cont_flt > 0) cont_flt--;
        if (cont_flt > FLT_FILTRO) cont_flt = FLT_FILTRO;
        bool flt = cont_flt >= FLT_FILTRO;
        s_fim_neg = fneg;
        s_fim_pos = fpos;
        s_flt = flt;
        float theta1 = (float)(passos - s_offset) / PASSOS_POR_RAD;

        if (flt && stepper_habilitado()) falha("DRV8825_FAULT");
        int64_t agora = esp_timer_get_time();
        if (s_estado != EST_PRONTO) s_t_pronto = agora;   // counts the time stopped in PRONTO

        switch (s_estado) {
        case EST_HOMING: {
            hom_saida_t h;
            hom_status_t st = homing_passo(passos, fneg, fpos, s_v, &h);
            s_v = h.imediato ? h.v_alvo : rampa(s_v, h.v_alvo, HOMING_A * dt);
            if (st == HOM_OK) {
                int32_t centro = homing_centro();
                s_desvio = centro - s_offset;
                s_desvio_solto = s_solto;
                s_desvio_ok = s_centro_ok;
                s_offset = centro;
                s_centro_ok = true;
                s_solto = false;
                s_meio_curso = homing_meio_curso();
                s_limite = s_meio_curso - FIM_MARGEM_RAD;
                s_estado = s_limite > 0 ? EST_PRONTO : EST_FALHA;
                if (s_limite <= 0) s_erro = "CURSO_MENOR_QUE_MARGEM";
            } else if (st == HOM_ERRO) {
                falha(homing_erro());
            }
            break;
        }
        case EST_RODANDO:
            s_novo_cmd = false;
            if (esp_timer_get_time() - s_t_cmd > WATCHDOG_MS * 1000LL) {
                s_estado = EST_PRONTO;      // no control input: brakes in PRONTO
                s_v = rampa(s_v, 0.0f, A_MAX * dt);
            } else {
                s_v = malha_rodando(theta1, dt);
            }
            break;
        case EST_PRONTO:
            if (s_novo_cmd) {               // first control input of the external loop
                fim_mov();                  // the control has priority over a move of the loop
                s_novo_cmd = false;
                s_estado = EST_RODANDO;
                s_v = malha_rodando(theta1, dt);
                break;
            }
            if (s_mov) {
                s_v = malha_movimento(theta1, dt);
                s_t_pronto = agora;         // moving is not idle
                break;
            }
            s_v = rampa(s_v, 0.0f, A_MAX * dt);
            if (agora - s_t_pronto > DESLIGA_OCIOSO_MS * 1000LL && s_v == 0.0f) {
                stepper_habilita(false);    // stopped and unused: switches the driver off (it heats up); redo the homing
                s_solto = true;
                s_estado = EST_OCIOSO;
            }
            break;
        case EST_OCIOSO:
            s_v = rampa(s_v, 0.0f, A_MAX * dt);
            break;
        case EST_FALHA:
            s_v = 0.0f;
            break;
        }
        if (s_estado != EST_PRONTO && s_mov) fim_mov();
        {
            bool ativo = s_estado == EST_RODANDO || s_estado == EST_PRONTO;
            bool quer = s_ped_solta && ativo;
            if (quer != s_solta) {
                s_solta = quer;
                if (quer || ativo) stepper_habilita(!quer);   // left RUN/READY: stays as the rest left it
            }
            if (s_solta) s_v = 0.0f;
        }
        // switch triggered outside the homing = the software limits failed
        if ((s_estado == EST_RODANDO || s_estado == EST_PRONTO) && (fneg || fpos))
            falha(fneg ? "FIM_DE_CURSO_NEG" : "FIM_DE_CURSO_POS");

        if (s_v > V_MAX) s_v = V_MAX;
        if (s_v < -V_MAX) s_v = -V_MAX;
        stepper_velocidade(s_v);

        leitura_t x = {theta1, encoder_angulo(), s_v, encoder_velocidade()};
        // excitation (mov 3): records θ2 read in this ms and the velocity going out now, without the delay of a task
        if (s_mov == 3 && s_mov_k % s_grava_dec == 0 && s_gravadas < s_grava_max) {
            s_grava_t2[s_gravadas] = x.t2;
            s_grava_v[s_gravadas] = x.dt1;
            s_gravadas++;
        }
        taskENTER_CRITICAL(&s_mux);
        s_leitura = x;
        taskEXIT_CRITICAL(&s_mux);
        gravador_rapida(agora, &x, s_a_cmd);   // furuta -grava: at 1 kHz in PSRAM during the run

        TaskHandle_t ass = s_assinante;
        if (ass && ++s_cont_amostra >= s_amostra_ms) {
            s_cont_amostra = 0;
            taskENTER_CRITICAL(&s_mux);
            s_amostra = x;
            s_amostra_us = agora;
            taskEXIT_CRITICAL(&s_mux);
            xTaskNotifyGive(ass);
        }
    }
}

void controle_assina_amostra(TaskHandle_t tarefa, int periodo_ms)
{
    s_assinante = NULL;
    s_amostra_ms = periodo_ms > 0 ? periodo_ms : 20;
    s_cont_amostra = 0;
    s_assinante = tarefa;
}

void controle_amostra(leitura_t *x)
{
    taskENTER_CRITICAL(&s_mux);
    *x = s_amostra;
    taskEXIT_CRITICAL(&s_mux);
}

int64_t controle_amostra_us(void) { return s_amostra_us; }

void controle_init(void)
{
    // core 0: the loop and the ISR of the step generator (created in stepper_init, inside the task) stay away from the
    // MPC, which has core 1 to itself (embarcado.c)
    xTaskCreatePinnedToCore(tarefa, "controle", 4096, NULL, configMAX_PRIORITIES - 2, NULL, 0);
    while (!s_pronto_init) vTaskDelay(1);
}

estado_t controle_estado(void) { return s_estado; }

const char *controle_estado_nome(estado_t e)
{
    static const char *nomes[] = {"IDLE", "HOMING", "READY", "RUN", "FAULT"};
    return nomes[e];
}

const char *controle_erro(void) { return s_erro; }
bool controle_fim_neg(void) { return s_fim_neg; }
bool controle_fim_pos(void) { return s_fim_pos; }
bool controle_falha_driver(void) { return s_flt; }
float controle_meio_curso(void) { return s_meio_curso; }
float controle_limite(void) { return s_limite; }

void controle_leitura(leitura_t *x)
{
    taskENTER_CRITICAL(&s_mux);
    *x = s_leitura;
    taskEXIT_CRITICAL(&s_mux);
}

bool controle_acel(float a)
{
    estado_t e = s_estado;
    if (e != EST_PRONTO && e != EST_RODANDO) return false;
    s_a_cmd = a;
    s_t_cmd = esp_timer_get_time();
    s_novo_cmd = true;                    // the loop goes from PRONTO to RODANDO
    return true;
}

static bool pede_mov(int tipo)
{
    if (s_estado != EST_PRONTO) return false;
    s_mov_aceito = false;
    s_ped_mov = tipo;
    while (s_ped_mov) vTaskDelay(1);      // the loop accepts (or refuses) in the next ms
    return s_mov_aceito;
}

bool controle_vai(float alvo)
{
    s_mov_alvo = alvo;
    return pede_mov(1);
}

bool controle_excita(float A, float w, int ciclos)
{
    if (fabsf(A) > A_MAX) return false;
    return controle_teste_motor(A, w, ciclos);
}

// Same sinusoid without the A_MAX limit (up to 1500 rad/s²; V_MAX and the software limits stay): measures how far the
// motor follows without losing steps (furuta -teste_motor; the next homing shows the lost steps).
bool controle_teste_motor(float A, float w, int ciclos)
{
    if (!(w > 1.0f && w < 100.0f) || ciclos < 1 || ciclos > 20 || fabsf(A) > 1500.0f) return false;
    s_mov_A = A;
    s_mov_w = w;
    s_mov_ciclos = ciclos;
    return pede_mov(2);
}

bool controle_excita_sinal(const excita_sinal *s, float *t2, float *v, int nmax, int dec_ms)
{
    if (!s || !t2 || !v || nmax < 1 || dec_ms < 1) return false;
    s_sinal = s;
    s_grava_t2 = t2, s_grava_v = v, s_grava_max = nmax, s_grava_dec = dec_ms;
    s_gravadas = 0;
    return pede_mov(3);
}

int controle_gravadas(void) { return s_gravadas; }

bool controle_movendo(void) { return s_movendo; }

void controle_solta_braco(bool solto) { s_ped_solta = solto; }

bool controle_desvio_homing(int32_t *passos, bool *solto)
{
    if (!s_desvio_ok) return false;
    *passos = s_desvio;
    *solto = s_desvio_solto;
    return true;
}

bool controle_homing(void)
{
    if (s_estado == EST_RODANDO) return false;
    s_ped_homing = true;
    while (s_ped_homing) vTaskDelay(1);   // waits for the loop to accept (the state becomes HOMING)
    return true;
}

static void espera(volatile bool *ped)
{
    while (*ped) vTaskDelay(1);
}

void controle_origem_aqui(void)
{
    s_ped_origem = true;
    espera(&s_ped_origem);
}

void controle_zera_pendulo(void)
{
    s_ped_zera = true;
    espera(&s_ped_zera);
}

void controle_desloca_pendulo(float delta)
{
    s_desloca = delta;
    s_ped_desloca = true;
    espera(&s_ped_desloca);
}

void controle_habilita(bool ligado)
{
    s_ped_hab = ligado;
    while (s_ped_hab >= 0) vTaskDelay(1);
}
