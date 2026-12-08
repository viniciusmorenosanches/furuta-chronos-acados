#include "gravador.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "esp_heap_caps.h"

#define RAPIDA_MAX (GRAV_MAX_S * 1000)
#define LENTA_MAX (GRAV_MAX_S * 200)   // Ts >= 5 ms
#define BLOCO_BYTES 1344               // 56 fast samples or 28 slow ones: base64 of 1792 characters, the answer to
                                       // a TraceKit command is up to 2048
#define CFG_MAX 1100

static float (*s_rapida)[GRAV_RAPIDA_CAMPOS];
static float (*s_lenta)[GRAV_LENTA_CAMPOS];
static volatile int s_n_rapida, s_n_lenta;
static volatile bool s_grava_rapida, s_grava_lenta;
static volatile int s_dec = 1;          // 1000 / hz
static int s_dec_usado = 1;             // the one of the stored recording
static int64_t s_t0_us;
static int64_t s_ult_ms = -1;           // last ms recorded (the loop may be a little late or early)
static double s_ts;
static char s_cfg[CFG_MAX];

void gravador_init(void)
{
    s_rapida = heap_caps_malloc(sizeof(*s_rapida) * RAPIDA_MAX, MALLOC_CAP_SPIRAM);
    s_lenta = heap_caps_malloc(sizeof(*s_lenta) * LENTA_MAX, MALLOC_CAP_SPIRAM);
    if (!s_rapida || !s_lenta) {
        heap_caps_free(s_rapida);
        heap_caps_free(s_lenta);
        s_rapida = NULL, s_lenta = NULL;
    }
}

bool gravador_taxa(int hz)
{
    if (hz == 0) {
        s_dec = 0;
        return true;
    }
    if (hz < 1 || hz > 1000 || 1000 % hz != 0) return false;
    s_dec = 1000 / hz;
    return true;
}

int gravador_hz(void) { return s_dec > 0 ? 1000 / s_dec : 0; }

void gravador_inicia(int64_t t0_us, bool rapida, double Ts, const char *cfg)
{
    if (!s_rapida) return;
    s_grava_rapida = s_grava_lenta = false;
    s_n_rapida = s_n_lenta = 0;
    s_t0_us = t0_us;
    s_ult_ms = -1;
    s_ts = Ts;
    s_dec_usado = s_dec;
    snprintf(s_cfg, sizeof(s_cfg), "%s", cfg ? cfg : "");
    s_grava_lenta = true;
    s_grava_rapida = rapida && s_dec > 0;
}

void gravador_para(void) { s_grava_rapida = s_grava_lenta = false; }

bool gravador_gravando(void) { return s_grava_rapida || s_grava_lenta; }

void gravador_rapida(int64_t agora_us, const leitura_t *x, float a_cmd)
{
    if (!s_grava_rapida) return;
    int64_t ms = (agora_us - s_t0_us + 500) / 1000;   // on the 1 ms grid that starts at the sample t = 0
    if (ms < 0 || ms <= s_ult_ms || ms % s_dec_usado != 0) return;
    int i = s_n_rapida;
    if (i >= RAPIDA_MAX) {
        s_grava_rapida = false;
        return;
    }
    float *r = s_rapida[i];
    r[0] = (float)((agora_us - s_t0_us) * 1e-6), r[1] = x->t1, r[2] = x->t2, r[3] = x->dt1, r[4] = x->dt2;
    r[5] = a_cmd;
    s_ult_ms = ms;
    s_n_rapida = i + 1;
}

void gravador_lenta(const telemetria_t *tl)
{
    if (!s_grava_lenta) return;
    int i = s_n_lenta;
    if (i >= LENTA_MAX) {
        s_grava_lenta = false;
        return;
    }
    float *r = s_lenta[i];
    r[0] = tl->t;
    for (int j = 0; j < 4; j++) r[1 + j] = tl->x[j];
    r[5] = tl->u, r[6] = tl->a, r[7] = tl->t_calc_ms, r[8] = tl->n_qp, r[9] = tl->n_it, r[10] = tl->estouros;
    r[11] = tl->trim;
    s_n_lenta = i + 1;
}

int gravador_info(char *buf, int n)
{
    if (!s_rapida) return snprintf(buf, n, "G erro no PSRAM: recorder off\n");
    int k = snprintf(buf, n,
                     "G gravando %d\n"
                     "G rapida %d %d t theta1 theta2 dtheta1 dtheta2 a_cmd\n"
                     "G lenta %d %.6f t theta1 theta2 dtheta1 dtheta2 u a t_calc n_qp n_it estouros trim\n"
                     "G taxa %d\n",
                     gravador_gravando(), s_n_rapida, s_dec_usado > 0 ? 1000 / s_dec_usado : 0, s_n_lenta, s_ts,
                     gravador_hz());
    // the configuration, one "G cfg ..." line per line of the summary
    const char *p = s_cfg;
    while (*p && k < n - 16) {   // room left for the "G fim"
        const char *fim = strchr(p, '\n');
        int len = fim ? (int)(fim - p) : (int)strlen(p);
        k += snprintf(buf + k, n - k, "G cfg %.*s\n", len, p);
        p += len + (fim ? 1 : 0);
    }
    if (k < n) k += snprintf(buf + k, n - k, "G fim\n");   // the downloader knows the answer is over
    return k < n ? k : n - 1;
}

static uint32_t crc32(const uint8_t *d, int n)   // the same as zlib.crc32
{
    uint32_t c = 0xFFFFFFFFu;
    for (int i = 0; i < n; i++) {
        c ^= d[i];
        for (int b = 0; b < 8; b++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

static int base64(const uint8_t *d, int n, char *out)
{
    static const char tab[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    int k = 0;
    for (int i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)d[i] << 16 | (i + 1 < n ? (uint32_t)d[i + 1] << 8 : 0) | (i + 2 < n ? d[i + 2] : 0);
        out[k++] = tab[v >> 18 & 63];
        out[k++] = tab[v >> 12 & 63];
        out[k++] = i + 1 < n ? tab[v >> 6 & 63] : '=';
        out[k++] = i + 2 < n ? tab[v & 63] : '=';
    }
    out[k] = 0;
    return k;
}

int gravador_bloco(int serie, int i0, char *buf, int n)
{
    if (!s_rapida || (serie != 0 && serie != 1)) return snprintf(buf, n, "B erro series 0 (fast) or 1 (slow)\n");
    int campos = serie == 0 ? GRAV_RAPIDA_CAMPOS : GRAV_LENTA_CAMPOS;
    int total = serie == 0 ? s_n_rapida : s_n_lenta;
    int tam = campos * (int)sizeof(float);
    int cabe = BLOCO_BYTES / tam;
    int m = i0 >= total || i0 < 0 ? 0 : total - i0 < cabe ? total - i0 : cabe;
    const uint8_t *d = serie == 0 ? (const uint8_t *)s_rapida[m ? i0 : 0] : (const uint8_t *)s_lenta[m ? i0 : 0];
    int k = snprintf(buf, n, "B %d %d %d %08lx\n", serie, i0, m, (unsigned long)crc32(d, m * tam));
    if (n - k < (m * tam + 2) / 3 * 4 + 2) return snprintf(buf, n, "B erro buffer too small\n");
    k += base64(d, m * tam, buf + k);
    buf[k++] = '\n';
    buf[k] = 0;
    return k;
}
