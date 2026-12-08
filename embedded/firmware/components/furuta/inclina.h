// Table tilt from the arm sweep (inclina.c): furuta -inclina, and -auto between the homing and the start.
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

// Needs the homing (loop in READY) and the pendulum hanging. varredura = true (furuta -inclina): the whole table
// (inclinacao.pontos if >= 4, else 7; ~1 min), sets the θ2 zero and writes seno/cosseno to the configuration in use and to
// flash (NVS, holds after boot). false (-auto): inclinacao.pontos (1 = only the zero at θ1 = 0, ~8 s). Prints to the log.
// NULL on success, or the reason.
const char *inclina_roda(bool varredura);

#ifdef __cplusplus
}
#endif
