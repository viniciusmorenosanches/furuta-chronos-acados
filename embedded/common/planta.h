/* Simulated plant of the real pendulum, calibrated on the runs ([sim] section of the .ini): driven by θ̈1 like the
 * hardware, with the 1 kHz firmware loop (saturates a and v, brakes before the software limit), delay of the control
 * input, dry friction, rotor resonance, θ1 in whole steps, θ2 quantised (encoder) with noise and the dθ2 observer.
 * Used by sim.exe and by furuta -sim on the firmware. All in double. */
#ifndef PLANTA_H
#define PLANTA_H

#include "config.h"
#include "modelo.h"

typedef struct {
    ensaio e;
    modelo m;                 /* the controller one with the plant friction (tc2, mu2_planta) */
    double x[4];              /* true state */
    double xm[4];             /* what the firmware measures: θ1 in steps, θ2 from the encoder, commanded dθ1, dθ2 from the observer */
    double fila[256];         /* control input per ms (delay) */
    long tms;
    double th_est, w_est, q, ppr, th1_med, th1c, v_fw, ws;
    unsigned long long rng;
} planta;

/* Initial state = sim.x0 (with sim.semente > 0: θ2 perturbed and the noise drawn with that seed). */
void planta_cria(planta *p, const config *cfg);
/* Advances ensaio.Ts, 1 ms at a time, with the acceleration a [rad/s²] computed now. With ensaio.embarcado it acts
 * after a whole period (like the firmware); without it, after sim.atraso_ms. Requires sim.planta_acel. */
void planta_passo(planta *p, double a);

#endif
