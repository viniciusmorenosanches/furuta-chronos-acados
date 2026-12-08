/* Configuration in a .ini file: [fisico], [mpc], [ensaio], [sim]. Missing key = default value of the paper. */
#ifndef CONFIG_H
#define CONFIG_H

#include <stddef.h>

#include "modelo.h"
#include "qlpv_mpc.h"

typedef struct {
    double Ts, duracao;
    double theta1_ref, t_degrau, theta1_degrau;   /* θ1 reference: theta1_ref, and theta1_degrau from t_degrau on */
    double t_disturbio, u_disturbio, dur_disturbio; /* simulation only: torque added to the input */
    double x0[4];                                 /* simulation only */
    int rk4_sub;                                  /* simulation only: substeps of the plant */
    double degrau_graus;                          /* simulation only: θ1 step at half of the run [°] (0 = none;
                                                     config_degrau_sim sets t_degrau/theta1_degrau) */
    double tc2;                                   /* simulation only: dry friction of the pendulum [N·m] */
    double offset_th2;                            /* simulation only: zero error of the pendulum encoder [rad] */
    int incl_planta;                              /* simulation only: 1 = the plant has the tilted table of [inclinacao] */
    int planta_acel;                              /* simulation only: 1 = plant driven by θ̈1, like the hardware */
    double obs_hz;                                /* simulation only: dθ2 from the firmware observer (0 = ideal) */
    double atraso_ms;                             /* simulation only: delay between the reading and the new control input */
    int bits_enc;                                 /* simulation only: quantisation of θ2 (0 = ideal) */
    double ruido_enc;                             /* simulation only: θ2 noise (standard deviation, in encoder LSB) */
    double passos_rev;                            /* simulation only: microsteps per revolution (θ1 in whole steps; 0 = ideal) */
    double a_max_fw, v_max_fw, limite_fw;
    double f_motor, zeta_motor;
    double esc_L1, esc_l2, esc_I2;                /* simulation only: the plant has L1, l2, I2 times these (1 = same as the model) */
    double mu2_planta;                            /* simulation only: viscous friction of the pendulum in the plant (0 = that of the model) */
    double ripple_passo;                          /* simulation only: microstep error, fraction of the whole step (with f_motor > 0) */
    int semente;                                  /* simulation only: > 0 draws noise and perturbs the initial θ2 (±0.05 rad) */
    char porta[32];
    double margem_theta1;                         /* θ1 constraint of the MPC = ±(homing limit − margin) */
    int usa_limite_homing;                        /* 1: θ1_min/max of the MPC come from the homing */
    double theta2_aborta;                         /* stops if |dθ2| goes beyond this (rad/s) */
    int equilibrio;                               /* modo = equilibrio: the control only takes over near the top */
    double comp_atraso_ms;                        /* predicts the state this much ahead (with the last control input) before the MPC */
    int estimador;                                /* 1: dθ2 from the model-based estimator on the PC (estimador.h) */
    double est_L1, est_L2;
    int lado;                                     /* swing-up: initial θ2 +π (1) or −π (−1, mirror: inverted kick) */
    int lado_auto;                                /* furuta -auto: lado = lado_auto·sign(trim.valor); 0 draws it */
    double impulso_a, impulso_ms;                 /* initial kick (controlador.c): +a in the 1st half, -a in the 2nd [rad/s², ms] */
    double subida_vies;                           /* swing-up: until it captures the top the MPC aims at θ2 = lado·subida_vies [rad]
                                                     (> 0: before the top, on the side it arrives from; < 0: past it) */
    int reref;                                    /* 1: after a fall, the target jumps to the next top (±2π) */
    double reref_angulo;                          /* |θ2| from the top, falling, at which it jumps [rad] */
    double banda_th2, banda_dth2;                 /* dead band at the equilibrium: with |θ2| < banda_th2 [rad] and |dθ2| <
                                                     banda_dth2 [rad/s] the MPC sees the pendulum still at the top (0 switches it off) */
    double banda_dth1;                            /* same, also requires |dθ1| < banda_dth1 [rad/s] (0: not checked) */
    int repouso;                                  /* 1: at the top, pendulum still in the band (banda_th2/_dth2) and slow arm
                                                     (|dθ1| < repouso_dth1): stops the arm and does not correct (controlador.h) */
    double repouso_dth1, repouso_a;               /* [rad/s] to enter; max. |θ̈1| to stop the arm [rad/s²] */
    int repouso_solta;                            /* 1: at rest, with the arm stopped, cuts the motor current (the
                                                     hum of the stopped motor undoes the friction that holds the pendulum) */
    int estatico;                                 /* simulation only: static friction on the pendulum (Karnopp, with tc2) */
    int embarcado;                                /* 1: control on the ESP32 (malha.exe) / as on the ESP32 (sim.exe):
                                                     fixed delay of one period, controlador.h */
    double janela_equilibrio;                     /* |θ2| (rad) at which the equilibrium mode takes over */
    /* trim of the θ2 zero at the equilibrium, in real time (controlador.c, [trim] section) */
    int trim;                                     /* 1: learns (trim_valor always holds, as a fixed offset) */
    double trim_tau;                              /* time constant [s]: much slower than the equilibrium */
    double trim_max;                              /* maximum |trim| [rad] */
    double trim_janela;                           /* only learns with |θ2| below this [rad] */
    double trim_valor;                            /* initial trim [rad]; the firmware stores the learned one here */
    double trim_rampa;                            /* > 0: the upright offset is 0 during the swing-up and ramps in over
                                                     trim_rampa seconds after the 1st capture; 0: holds from the start */
    /* table tilt ([inclinacao] section): the true top is at θ2 = seno·sin θ1 + cosseno·(cos θ1 − 1)
     * (controlador_inclinacao). The firmware measures it with the sweep of furuta -inclina (inclina.c) */
    int incl_pontos;                              /* arm positions in the sweep (0: -auto does not sweep) */
    double incl_grava;                            /* oscillation recorded at each position [s] */
    double incl_amplitude;                        /* nominal amplitude (no friction) of the resonant excitation [rad] */
    int incl_ciclos;                              /* cycles of the excitation (θ̈1 = A cos(ωn t)) */
    double incl_seno, incl_cosseno;               /* measured coefficients [rad] */
    /* identification by open-loop excitation ([excita] section, furuta -excita; excita.h) */
    double exc_duracao, exc_amplitude, exc_f_min, exc_f_max, exc_curso;   /* [s], [rad], [Hz], [Hz], [rad] */
    int exc_componentes;
} ensaio;

typedef struct {
    fisico f;
    mpc_config mpc;
    ensaio e;
} config;

/* Reads the file (NULL = defaults only). Returns 0 if ok; prints unknown keys to stderr. */
int config_le(const char *arquivo, config *c);
/* Same with the content of the .ini in memory (firmware: the built-in common/furuta.ini), printing nothing; returns -1
 * if some key was not recognised (the others are applied). */
int config_le_texto(const char *texto, size_t n, config *c);
void config_imprime(const config *c);
/* Simulation (sim.exe, furuta -sim): with sim.degrau_graus != 0, the θ1 reference jumps from theta1_ref to
 * theta1_ref + degrau_graus at t = duracao/2 (overrides ensaio.t_degrau and ensaio.theta1_degrau). Call it before
 * creating the controller, which copies the configuration. */
void config_degrau_sim(config *c);
/* "secao.chave=valor" from the command line (e.g. mpc.u_max=1.25). Returns 0 if ok. */
int config_arg(config *c, const char *arg);
/* Same, printing nothing (firmware: stderr goes out on the UART of the protocol). */
int config_arg_silencioso(config *c, const char *arg);
/* Reads the .ini and applies the arguments with '=' from argv[2] on; the others go to *livre (the 1st one). */
int config_le_args(int argc, char **argv, config *c, const char **livre);
/* The "secao.chave=valor" pairs of the file (sections in `secoes`, e.g. "fisico mpc ensaio") and then the arguments
 * with '=' of argv[2..], in order: cb receives each one (to pass the configuration on to the firmware). */
int config_pares(const char *arquivo, int argc, char **argv, const char *secoes,
                 int (*cb)(const char *par, void *ctx), void *ctx);

#endif
