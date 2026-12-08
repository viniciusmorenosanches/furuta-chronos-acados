/* Estimator of (θ2, dθ2): at each Ts it integrates the model with the arm acceleration that was commanded (known)
 * and corrects with the measured θ2 (AS5600, 12 bits). Replaces the velocity of the firmware observer, which lags ~8 ms
 * (rms error ~0.95 rad/s upright in the runs of 10/11/2026; this estimator: ~0.3 rad/s on the same data). */
#ifndef ESTIMADOR_H
#define ESTIMADOR_H

#include "modelo.h"

typedef struct {
    double x[4];       /* estimated state */
    double L1, L2;     /* correction gains in θ2 and dθ2 */
    int iniciado;
} estimador;

void estimador_cria(estimador *e, double L1, double L2);
/* x: measurement (θ1, θ2, dθ1, dθ2 from the firmware) -> overwrites x[3] (and leaves the rest). a_ant: θ̈1 commanded in
 * the interval that just ended. Ts: period. */
void estimador_passo(estimador *e, const modelo *m, double x[4], double a_ant, double Ts);

#endif
