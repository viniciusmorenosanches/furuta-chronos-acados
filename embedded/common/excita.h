/* Identification of the pendulum by open-loop excitation (furuta -excita on the firmware; pc/excita_sim.exe on the PC).
 *
 * Pendulum hanging, arm following a velocity multisine (excita_sinal): the pendulum responds at several
 * frequencies around the resonance and its equation, divided by J = I2/m2 + l2², is linear in the coefficients
 *
 *   θ̈2 = c_g sin θ2 + c_c dθ1² sin 2θ2 − c_a cos θ2 θ̈1 − c_v dθ2 − c_s sign(dθ2) + c_o cos θ2
 *
 *   c_g = g l2/J,  c_c = l2²/(2J),  c_a = L1 l2/J,  c_v = μ2/(m2 J),  c_s = Tc/(m2 J),  c_o = c_g·δ (true θ2 =
 *   measured + δ: sin(θ2 + δ) ≈ sin θ2 + δ cos θ2)
 *
 * Per run: robust least squares (Huber, IRLS) with θ̈2, dθ2 and θ̈1 from Savitzky-Golay (the same filter on
 * both sides of the equation); θ̈1 enters with delay 0 and 1 sample (the sum is c_a, the ratio gives the motor delay).
 * Several runs (different random phases in each): the median and MAD per coefficient discard the run that
 * stands out, and the accepted ones are added up in the normal equations (excita_combina). */
#ifndef EXCITA_H
#define EXCITA_H

#ifdef __cplusplus
extern "C" {
#endif

#define EXC_COMP_MAX 16      /* components of the multisine */
#define EXC_NMAX 2048        /* samples per run (duracao / EXC_TS) */
#define EXC_TS 0.01          /* sampling of the recording [s] */
#define EXC_NP 7             /* c_g, c_c, c_a0, c_a1, c_v, c_s, c_o */
#define EXC_ENSAIOS_MAX 20

/* Arm velocity v(t) = env(t)·Σ B_k sin(w_k t + p_k): starts and ends at rest (env rises and falls in `rampa`
 * seconds, raised cosine). In float: evaluated every ms by the 1 kHz loop of the ESP32. */
typedef struct {
    int n;
    float w[EXC_COMP_MAX], B[EXC_COMP_MAX], p[EXC_COMP_MAX];   /* [rad/s], [rad/s], [rad] */
    float T, rampa;                                            /* [s] */
} excita_sinal;

typedef struct {
    double duracao;      /* [s] per run */
    double amplitude;    /* pendulum peak predicted by the linear model [rad] */
    double f_min, f_max; /* multisine band [Hz] */
    int componentes;
} excita_params;

/* What the design predicts with the linear model of the hanging pendulum (φ̈ = −ωn² φ − 2ζωn φ̇ − k θ̈1). */
typedef struct {
    double phi_pico, x_pico, x_fim, v_pico, a_pico;   /* [rad], [rad], [rad], [rad/s], [rad/s²] */
    const char *limitou;                              /* which limit set the scale */
} excita_previsao;

/* Designs the signal (phases drawn from the seed; frequencies multiple of 1/duracao between f_min and f_max, on a
 * log scale). wn, k: pendulum of the model in use; curso: maximum |θ1| [rad]; a_lim, v_lim: arm peaks. NULL on
 * success, or the reason. */
const char *excita_projeta(excita_sinal *s, const excita_params *pp, double wn, double k, double curso,
                           double a_lim, double v_lim, unsigned semente, excita_previsao *prev);
float excita_v(const excita_sinal *s, float t);   /* arm velocity [rad/s] at t; 0 outside [0, T] */

typedef struct {
    double c[EXC_NP];        /* coefficients (order of the header) */
    double ep[EXC_NP];       /* standard error of each one */
    double A[EXC_NP][EXC_NP], b[EXC_NP], yy;   /* normal equations with the Huber weights (to add up runs) */
    double r2;               /* R² (weighted) */
    double sigma;            /* robust scale of the residual [rad/s²] */
    double frac_peso;        /* fraction of the samples with weight < 1 (damped outliers) */
    int n;                   /* samples used */
    double amp;              /* largest |θ2 − π| recorded [rad] */
} excita_ajuste;

/* Workspace of one run (~48 kB: on the ESP32, in PSRAM). */
typedef struct {
    float th[EXC_NMAX], w[EXC_NMAX], al[EXC_NMAX], a[EXC_NMAX], r[EXC_NMAX], tmp[EXC_NMAX];
} excita_trabalho;

/* One run: th2 (continuous θ2, 0 = top) and v1 (commanded arm velocity) every EXC_TS. NULL on success. */
const char *excita_regressao(const float *th2, const float *v1, int n, excita_trabalho *tr, excita_ajuste *aj);

typedef struct {
    double c[EXC_NP], ep[EXC_NP];   /* combined (normal equations of the accepted runs) */
    double med[EXC_NP], disp[EXC_NP];   /* median and robust spread (1.4826·MAD) among the runs */
    double r2;
    int aceitos, total;
    unsigned char aceito[EXC_ENSAIOS_MAX];
} excita_final;

/* Combines n runs. NULL on success (at least one accepted). */
const char *excita_combina(const excita_ajuste *aj, int n, excita_final *f);

/* Derived from the coefficients. */
double excita_ca(const double c[EXC_NP]);         /* c_a0 + c_a1 */
double excita_atraso_ms(const double c[EXC_NP]);  /* effective delay of θ̈1 [ms] */

/* Physical parameters for the [fisico] section, with m2 fixed (only scales I2 and μ2). l2_fixo > 0: uses that l2 (only
 * the centrifugal term c_c depends on it; c_g, c_a and c_v stay exact); <= 0: the one of the regression (2 c_c g / c_g). */
typedef struct {
    double L1, l2, I2, mu2;  /* [m], [m], [kg m²], [N m s] */
    double J;                /* J/m2 [m²] */
    double Tc;               /* dry friction [N m] (for sim.tc2) */
    double zero;             /* true − measured θ2 [rad] (c_o / c_g): informative only */
    double periodo;          /* 2π/√c_g [s] */
    int l2_da_regressao;
} excita_fisico;

/* NULL on success, or the reason (e.g. I2 < 0). */
const char *excita_para_fisico(const double c[EXC_NP], double m2, double g, double l2_fixo, excita_fisico *f);

#ifdef __cplusplus
}
#endif

#endif
