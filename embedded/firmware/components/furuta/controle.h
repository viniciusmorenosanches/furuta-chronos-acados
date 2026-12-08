// Inner 1 kHz loop: reads the encoder and the end stops, integrates the requested acceleration into step velocity,
// handles the homing, the software limits, the watchdog and the faults.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "excita.h"

typedef enum { EST_OCIOSO, EST_HOMING, EST_PRONTO, EST_RODANDO, EST_FALHA } estado_t;

typedef struct {
    float t1, t2, dt1, dt2;   // theta1 (arm), theta2 (pendulum, 0 = top) and velocities
} leitura_t;

void controle_init(void);     // creates the task (core 0) and waits for the hardware to come up

estado_t controle_estado(void);
const char *controle_estado_nome(estado_t e);
const char *controle_erro(void);
void controle_leitura(leitura_t *x);
bool controle_fim_neg(void);
bool controle_fim_pos(void);
bool controle_falha_driver(void);

// Input from the outer loop: arm acceleration (rad/s²). Only accepted in PRONTO/RODANDO.
bool controle_acel(float a);
bool controle_homing(void);   // starts the homing (switches the driver on); false if it is not possible now
// Moves made by the loop itself, from READY (false if not in READY). An acceleration from
// controle_acel or the homing cancels them. controle_movendo() stays true until they end.
bool controle_vai(float alvo);                 // to theta1 = alvo, trapezoidal profile of the homing
// θ̈1 = A cos(w t) for `ciclos` cycles (v = A/w sin(w t)): at the pendulum frequency its oscillation grows at each
// cycle; the arm moves up to 2A/w² and comes back to rest at the same place
bool controle_excita(float A, float w, int ciclos);
bool controle_teste_motor(float A, float w, int ciclos);   // same up to 1500 rad/s² (furuta -teste_motor)
// furuta -excita: arm velocity = multisine (excita.h, evaluated every ms) until s->T; records θ2 and the
// commanded velocity every dec_ms in t2/v (up to nmax). The signal and the arrays must last until the end.
bool controle_excita_sinal(const excita_sinal *s, float *t2, float *v, int nmax, int dec_ms);
int controle_gravadas(void);       // samples recorded by the last excitation
bool controle_movendo(void);
// Rest: true cuts the motor current (EN of the DRV8825) without losing the indexer position or the counted steps;
// false switches it back on. Only in READY/RUN; meanwhile the arm is free (pushed by hand, the counted θ1 is wrong).
void controle_solta_braco(bool solto);
// After a homing: new centre − centre of the previous homing [steps] = steps the motor lost between the two
// (positive: the arm moved less in the negative direction than counted). *solto: the driver went off in between (the
// arm may have been moved by hand). false at the first homing or after a furuta -origem.
bool controle_desvio_homing(int32_t *passos, bool *solto);
void controle_origem_aqui(void);   // theta1 = 0 at the current position, limit ±LIM_SEM_HOMING_RAD (bench)
void controle_zera_pendulo(void);  // pendulum still, hanging: theta2 = pi
void controle_desloca_pendulo(float delta);   // theta2 += delta (zero from the mean, embarcado.c)
void controle_habilita(bool ligado);
float controle_meio_curso(void);
float controle_limite(void);       // software limit of |theta1|

// Embedded control: every periodo_ms the loop stores the reading of that instant and notifies `tarefa`
// (xTaskNotifyGive); NULL cancels. controle_amostra returns the last stored reading.
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
void controle_assina_amostra(TaskHandle_t tarefa, int periodo_ms);
void controle_amostra(leitura_t *x);
int64_t controle_amostra_us(void);   // esp_timer [us] of the ms in which the last sample was read
