// Embedded control: the qLPV NMPC (common/controlador.c, float) runs on core 1, synchronised with the 1 kHz
// loop (controle.c, core 0). Fixed delay of one period: the θ̈1 computed with sample k is applied at
// sample k+1. Each period a telemetry sample goes to a queue, read by src/main.cpp (controle topic).
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float t, x[4], u, a, t_calc_ms;   // t of the run [s]; x = θ1, θ2, dθ1, dθ2 (dθ2 from the estimator)
    unsigned char n_qp, n_it;
    unsigned short estouros;
    float trim;                       // trim of the θ2 zero [rad] (controlador.h)
} telemetria_t;

// Result of the last control run (furuta -lote).
typedef struct {
    bool valido;
    int lado;
    bool partiu;           // the control did switch on (the start condition came)
    double t_topo;         // 1st time at the top [s since the start], < 0 if it did not get there
    int quedas;
    int pct_topo;          // % of the run at the top
    double duracao;        // how long it ran [s]
    double temp_ini, temp_fim;   // driver [°C]
    const char *motivo;    // why it ended
} ensaio_resultado;

typedef enum { FASE_PARADO, FASE_ESPERA, FASE_RODANDO, FASE_SECO, FASE_BENCH, FASE_SIM } fase_t;

void embarcado_init(void);   // default configuration = built-in common/furuta.ini; MPC task on core 1

// "secao.chave=valor" (the same keys as common/furuta.ini). false if the key does not exist, the value is invalid or
// a run is in progress. Holds until the next boot (or embarcado_config_padrao).
bool embarcado_config(const char *par);
void embarcado_config_padrao(void);    // back to the built-in common/furuta.ini
// Summary of the configuration in use (one line of text per group). Returns the size written.
int embarcado_config_texto(char *buf, int n);
void embarcado_massa(double *m2, double *g);   // of the configuration in use (furuta -ident)
// The θ2 zero came from the oscillation (furuta -calibra/-ident): -start only checks the rest, without overwriting.
void embarcado_zero_calibrado(void);
// Tilt sweep (inclina.c): [inclinacao] section in use and, from the [fisico] section, the hanging pendulum
// as an oscillator φ̈ = −ωn² φ − k θ̈1. _define stores the measured coefficients (and zeroes the trim); false with a
// run in progress.
typedef struct {
    int pontos, ciclos;
    double grava, amplitude;   // [s], [rad]
    double wn, k;              // [rad/s], [1]
    double seno, cosseno;      // table tilt in use [rad]
} inclinacao_params;
void embarcado_inclinacao_params(inclinacao_params *p);
// furuta -auto: swing-up side from the sign of the top offset (ensaio.lado_auto · sign(trim.valor)); 0 = random
// (lado_auto = 0 or zero offset). embarcado_offset_topo = trim.valor in use [rad].
// furuta -excita (excitacao.c): [excita] section in use, the [fisico] in use ({L1, l2, I2, mu2}, m2, g) and its
// replacement by the identified one. _define holds in the session (like ini -set) and, with grava, also in flash
// (NVS "furuta"/"fis"), on top of furuta.ini at boot and at ini -reset until -excita_esquece. false with a run in progress.
typedef struct {
    double duracao, amplitude, f_min, f_max, curso;
    int componentes;
} excita_cfg;
void embarcado_excita_cfg(excita_cfg *p);
void embarcado_fisico(double f[4], double *m2, double *g);
bool embarcado_fisico_define(const double f[4], bool grava);
bool embarcado_fisico_esquece(void);   // erases the one in flash (the session keeps what is in use)
int embarcado_lado_auto(void);
double embarcado_offset_topo(void);
bool embarcado_inclinacao_define(double seno, double cosseno);   // also writes it to flash (NVS)
void embarcado_inclinacao_carrega(void);   // at boot, after device.begin(): the one in flash, if any

// Switches on: mode 1 = control (needs READY after the homing; waits for the start condition of the run and then
// controls for ensaio.duracao); mode 2 = dry (computes with the sensors, but does not drive the motor); mode 3 =
// MPC benchmark with the configuration in use and the simulated plant (does not move the motor); mode 4 = real-time
// simulation (furuta -sim): the control of the run against the calibrated plant of sim.exe, with telemetry (no motor).
// Mode 5 = external control (furuta -ext): like 1 (homing, start, θ2 zero, duration, recording), but without the MPC
// here: each sample k goes in the controle topic and the PC (pc/ext_ctl, through the TCP bridge) returns θ̈1 with
// furuta -a, applied at sample k+1. In the telemetry, t_calc = delay sample→control input [ms] and estouros = late
// control inputs. EXT_MAX_SEM consecutive samples without a new control input end the run.
// Returns NULL if it switched on, or the reason for refusing.
const char *embarcado_liga(int modo);
// Control input from the PC for sample k (θ̈1 [rad/s²] and the torque u [N·m] only for the telemetry). false outside mode 5.
bool embarcado_ext_comando(int k, float a, float u);
// What the PC needs to build the same configuration: the ini -set since boot and the values the firmware changes
// (flash, homing), as "secao.chave=valor" separated by ';' (for the config_arg of the PC).
int embarcado_ext_cfg(char *buf, int n);
void embarcado_desliga(void);
bool embarcado_ativo(void);
bool embarcado_ultimo_resultado(ensaio_resultado *r);   // false if there was no control run yet
void embarcado_ensaio_atual(int *lado, double *duracao);   // ensaio.lado and ensaio.duracao in use
fase_t embarcado_fase(void);
const char *embarcado_fase_nome(fase_t f);

// Next telemetry sample (waits up to espera_ms). false if none arrived.
bool embarcado_telemetria(telemetria_t *t, unsigned espera_ms);

// During furuta -sim: what the simulated plant measures (θ1, θ2, dθ1, dθ2). false outside the simulation.
bool embarcado_sim_leitura(float x[4]);

#ifdef __cplusplus
}
#endif
