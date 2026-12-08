// Identification of the pendulum by open-loop excitation (excitacao.c, common/excita.h): furuta -excita <n>, through
// the operation task (operacao.c), and the use of the result (-excita_usa, -excita_grava, -excita_esquece).
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// n runs (1..20) of excita.duracao s each, arm in the middle of the travel (needs the homing). Blocks; -stop
// interrupts it. Prints each run, the combined one and the identified [fisico]. NULL on success, or the reason.
const char *excitacao_roda(int n);
// Moves the [fisico] identified by the last -excita into the configuration in use (grava: also into flash).
const char *excitacao_usa(bool grava);

#ifdef __cplusplus
}
#endif
