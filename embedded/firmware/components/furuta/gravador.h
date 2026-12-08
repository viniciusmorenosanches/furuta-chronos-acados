// Recorder of the run in PSRAM, to download after the run (.mat). The live telemetry
// (controle topic, 50 Hz, over Wi-Fi) loses samples when the queue fills up and arrives in bursts; here everything stays.
//
// Two series, from the 1st sample of the control (t = 0, the same as the controle topic) to the end of the run:
//   fast  the 1 kHz loop, every 1000/hz ms (furuta -grava <hz>): t, θ1, θ2 (the firmware one: continuous, π =
//         hanging), dθ1 (velocity sent to the motor), dθ2 (encoder observer), θ̈1 requested by the control
//   slow  each MPC period: what goes in the controle topic (θ2 as the control sees it, 0 = top; dθ2 estimated)
// In furuta -sim only the slow one (the simulated plant only exists at the MPC instants).
//
// Dump through the terminal, in blocks that fit in one answer (2 KB): furuta -grava_info and furuta -dump <serie> <i0>.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "controle.h"
#include "embarcado.h"

#define GRAV_MAX_S 65            // maximum recorded duration [s] (ensaio.duracao of the batch goes up to 60)
#define GRAV_RAPIDA_CAMPOS 6
#define GRAV_LENTA_CAMPOS 12

void gravador_init(void);        // allocates in PSRAM (~1.9 MB); without PSRAM the recorder stays off
bool gravador_taxa(int hz);      // rate of the fast series: divisor of 1000 (1000, 500, 250, 200, 100, ...); 0 switches it off
int gravador_hz(void);

// Starts a new recording (erases the previous one). t0_us: esp_timer of the control sample that is t = 0. rapida: also
// records the 1 kHz loop. Ts: MPC period. cfg: summary of the configuration (goes into the .mat as well).
void gravador_inicia(int64_t t0_us, bool rapida, double Ts, const char *cfg);
void gravador_para(void);
bool gravador_gravando(void);
void gravador_rapida(int64_t agora_us, const leitura_t *x, float a_cmd);   // the 1 kHz loop, every ms
void gravador_lenta(const telemetria_t *tl);                              // the MPC task, every period

// Text of furuta -grava_info and of furuta -dump <serie> <i0> (0 = fast, 1 = slow). Returns the size written.
int gravador_info(char *buf, int n);
int gravador_bloco(int serie, int i0, char *buf, int n);
