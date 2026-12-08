/* Periodic loop with absolute timing (no accumulated delay): t_k = t_0 + k·T.
 * Windows: high-resolution timer (Windows 10 1803+) until ~0.5 ms before the instant and busy waiting for the rest,
 * so that the jitter stays in the tens of µs instead of the 1-15 ms of Sleep. */
#ifndef PERIODO_H
#define PERIODO_H

typedef struct periodo periodo;

periodo *periodo_cria(double T_s);
void periodo_libera(periodo *p);
/* Waits until the next instant. Returns the delay [s] relative to the instant (>= 0). If a step overruns
 * the whole period, the missed instants are skipped (it does not try to "catch up"). */
double periodo_espera(periodo *p);
/* Monotonic clock [s]. */
double periodo_agora(void);
/* High priority for the process and the current thread (0 on success). */
int periodo_prioridade_alta(void);

#endif
