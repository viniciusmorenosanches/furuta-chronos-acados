// Long operations of the pendulum (homing, -auto, calibrations, identification, batch) in their own task, as a state
// machine (operacao.c). The terminal commands only make the request and return at once: the shell stays free for
// -stop, -status and the TraceView panel. The progress and the result go to the log (saida_aviso / saida_erro).
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OP_LIVRE,          // no operation
    OP_ESPERA_PARAR,   // waits for the pendulum to stop hanging and zeroes θ2 (θ2 = π)
    OP_HOMING,         // homing on the end stops (loop in HOMING)
    OP_ZERO,           // θ2 zero from the oscillation at θ1 = 0 (inclinacao.pontos; inclina.c)
    OP_INCLINA,        // sweep of the whole table (furuta -inclina)
    OP_CALIBRA,        // free oscillation: θ2 zero (furuta -calibra; ident.c)
    OP_IDENT,          // free oscillation: I2 and mu2 (furuta -ident; ident.c)
    OP_EXCITA,         // open-loop excitation: [fisico] (furuta -excita; excitacao.c)
    OP_PARTIDA,        // chooses the side and switches the control on
    OP_ENSAIO,         // batch: waits for the run of the round to end
} op_estado;

typedef enum { PED_HOME, PED_AUTO, PED_INCLINA, PED_CALIBRA, PED_IDENT, PED_LOTE, PED_EXCITA } op_pedido;

void operacao_init(void);   // creates the task (core 0, below the loop and the communication)

// Requests an operation. arg: PED_IDENT = l2 [m]; PED_LOTE = number of swing-ups; PED_EXCITA = number of runs. dur: PED_LOTE = length of each one [s].
// NULL if accepted (the task has already started), or the reason for refusing (another operation or run in progress, bad argument).
const char *operacao_pede(op_pedido p, double arg, int dur);
// furuta -stop: interrupts the operation in progress (switches the driver off if it was moving the arm). Returns at once.
void operacao_aborta(void);
bool operacao_ocupada(void);
op_estado operacao_estado(void);
const char *operacao_nome(void);   // "free" or "<pedido>: <estado>", for the maquina topic
const char *operacao_pedido_nome(op_pedido p);   // "home", "auto", ...

// For the long loops of inclina.c and ident.c: true after an operacao_aborta() (until the operation ends).
bool operacao_abortada(void);

#ifdef __cplusplus
}
#endif
