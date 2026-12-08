// Identification of the pendulum by free oscillation (ident.c): furuta -ident <l2>, through the operation task (operacao.c).
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

// Blocks up to ~50 s (waits for the release + 20 s of recording; -stop interrupts) and prints the result. NULL on success, or the reason.
const char *ident_roda(double l2);
// furuta -calibra: same free oscillation, only the θ2 zero (centre of the oscillation). Up to ~50 s.
const char *ident_calibra(void);
// Centre of an already recorded free oscillation (φ = θ2 − π, one sample every 10 ms; the 1st half cycle is discarded),
// from the extremes (header of ident.c). NULL on success, or the reason. Used by the sweep of inclina.c.
const char *ident_centro(const float *phi, int n, double *c, int *ntrincas);

#ifdef __cplusplus
}
#endif
