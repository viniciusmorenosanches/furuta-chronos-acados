/* Control of the real pendulum from the PC: the same controller as the ESP32 (common/controlador.c, CHRONOS or
 * acados) running here, connected to the firmware through the local bridge (127.0.0.1:5170, JSON Lines; TraceView or
 * experiments/btp_bridge.py).
 *
 *   ext_ctl.exe <config.ini> [saida.csv] [secao.chave=valor ...] [--porta 5170] [--dispositivo furuta]
 *
 * Before: bridge connected to the board on the Serial link (USB), furuta -home done.
 * ext_ctl subscribes to the controle topic, sends furuta -ext and applies on top of the .ini the "ext_cfg:" line of
 * the answer (the ini -set of the board and what it changed: [fisico] and tilt from the flash, θ1 of the homing,
 * trim). At each sample k the firmware publishes the state; here the θ̈1 for sample k+1 goes out (furuta -a k, a, u),
 * as the embedded MPC would do. Ctrl+C sends furuta -stop.
 *
 * CSV: k, t, θ1, θ2, dθ1, dθ2 (measured, continuous θ2), θ2_ctl, dθ2_ctl (as the control saw them), u, a, n_qp, n_it,
 *      t_calc_ms (here), atraso_ms (measured on the firmware: sample -> control input, of the previous one), atrasados. */
#include "config.h"
#include "controlador.h"
#include "periodo.h"
#include "qlpv_mpc.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>

#define PI 3.14159265358979323846
#define LINHA_MAX 65536

static volatile int s_parar = 0;
static BOOL WINAPI ao_ctrl_c(DWORD tipo)
{
    (void)tipo;
    s_parar = 1;
    return TRUE;
}

/* ---- connection to the bridge: JSON lines ---- */
static SOCKET s_sock = INVALID_SOCKET;
static char s_buf[LINHA_MAX * 2];
static int s_n = 0;

static int envia(const char *linha)
{
    int n = (int)strlen(linha), ok = 0;
    while (ok < n) {
        int r = send(s_sock, linha + ok, n - ok, 0);
        if (r <= 0) return -1;
        ok += r;
    }
    return 0;
}

/* Next line (without the '\n') in `linha`. 1 = read, 0 = nothing within `espera_ms`, -1 = connection dropped. */
static int le_linha(char *linha, int max, int espera_ms)
{
    for (;;) {
        char *nl = memchr(s_buf, '\n', s_n);
        if (nl) {
            int m = (int)(nl - s_buf);
            if (m >= max) m = max - 1;
            memcpy(linha, s_buf, m);
            linha[m] = '\0';
            int resto = s_n - (int)(nl - s_buf) - 1;
            memmove(s_buf, nl + 1, resto);
            s_n = resto;
            return 1;
        }
        if (s_n >= (int)sizeof(s_buf) - 1) s_n = 0;   /* huge line: discard */
        fd_set fs;
        FD_ZERO(&fs);
        FD_SET(s_sock, &fs);
        struct timeval tv = {espera_ms / 1000, (espera_ms % 1000) * 1000};
        int r = select(0, &fs, NULL, NULL, &tv);
        if (r == 0) return 0;
        if (r < 0) return -1;
        int got = recv(s_sock, s_buf + s_n, (int)sizeof(s_buf) - 1 - s_n, 0);
        if (got <= 0) return -1;
        s_n += got;
    }
}

/* Start of the value of key `nome` from `p` on (accepts spaces around the ':'), or NULL. */
static const char *valor(const char *p, const char *nome)
{
    char chave[64];
    snprintf(chave, sizeof(chave), "\"%s\"", nome);
    for (const char *q = strstr(p, chave); q; q = strstr(q + 1, chave)) {
        const char *r = q + strlen(chave);
        while (*r == ' ' || *r == '\t') r++;
        if (*r != ':') continue;   /* it was a string value equal to the name, not the key */
        r++;
        while (*r == ' ' || *r == '\t') r++;
        return r;
    }
    return NULL;
}

/* Numeric value of key `nome` from `p` on. */
static int num(const char *p, const char *nome, double *v)
{
    const char *q = valor(p, nome);
    if (!q) return -1;
    char *fim;
    *v = strtod(q, &fim);
    return fim == q ? -1 : 0;
}

/* Key `nome` is the string `s`, or the literal `s` with aspas=0 (true/false). */
static int igual(const char *p, const char *nome, const char *s, int aspas)
{
    const char *q = valor(p, nome);
    if (!q) return 0;
    size_t n = strlen(s);
    if (aspas) return *q == '"' && strncmp(q + 1, s, n) == 0 && q[1 + n] == '"';
    return strncmp(q, s, n) == 0;
}

/* JSON string of key `nome`, undoing the escapes (\n, \", \\, \uXXXX in UTF-8). */
static int texto(const char *p, const char *nome, char *out, int max)
{
    const char *q = valor(p, nome);
    if (!q || *q != '"') return -1;
    q++;
    int n = 0;
    while (*q && *q != '"' && n < max - 4) {
        if (*q != '\\') {
            out[n++] = *q++;
            continue;
        }
        q++;
        switch (*q) {
        case 'n': out[n++] = '\n'; break;
        case 'r': out[n++] = '\r'; break;
        case 't': out[n++] = '\t'; break;
        case 'u': {
            unsigned c = 0;
            for (int i = 1; i <= 4 && q[i]; i++) {
                char h = q[i];
                c = c * 16 + (unsigned)(h <= '9' ? h - '0' : (h | 32) - 'a' + 10);
            }
            q += 4;
            if (c < 0x80) out[n++] = (char)c;
            else if (c < 0x800) out[n++] = (char)(0xC0 | c >> 6), out[n++] = (char)(0x80 | (c & 0x3F));
            else out[n++] = (char)(0xE0 | c >> 12), out[n++] = (char)(0x80 | (c >> 6 & 0x3F)),
                 out[n++] = (char)(0x80 | (c & 0x3F));
            break;
        }
        default: out[n++] = *q; break;   /* \" \\ \/ */
        }
        if (*q) q++;
    }
    out[n] = '\0';
    return 0;
}

/* Waits for the answer to request `id` (samples that arrive before are discarded: the controller does not exist yet). */
static int resposta(int id, char *linha, int max, int espera_ms)
{
    double fim = periodo_agora() + espera_ms * 1e-3;
    while (periodo_agora() < fim) {
        int r = le_linha(linha, max, 100);
        if (r < 0) return -1;
        double v;
        if (r == 1 && !valor(linha, "topic") && num(linha, "id", &v) == 0 && (int)v == id) return 0;
    }
    return -1;
}

static void manda_comando(const char *disp, const char *txt)
{
    char l[512];
    snprintf(l, sizeof(l), "{\"op\":\"command\",\"device\":\"%s\",\"text\":\"%s\"}\n", disp, txt);
    envia(l);
}

int main(int argc, char **argv)
{
    SetConsoleOutputCP(65001);
    int porta = 5170;
    const char *disp = "furuta";
    /* removes the --porta/--dispositivo options before config_le_args (which handles the rest like sim.exe) */
    int na = 0;
    for (int i = 0; i < argc; i++) {
        if (!strcmp(argv[i], "--porta") && i + 1 < argc) porta = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dispositivo") && i + 1 < argc) disp = argv[++i];
        else argv[na++] = argv[i];
    }
    argc = na;
    if (argc < 2) {
        fprintf(stderr, "usage: %s <config.ini> [saida.csv] [secao.chave=valor ...] [--porta 5170] [--dispositivo furuta]\n",
                argv[0]);
        return 2;
    }
    config cfg;
    const char *livre;
    if (config_le_args(argc, argv, &cfg, &livre)) return 1;

    WSADATA w;
    if (WSAStartup(MAKEWORD(2, 2), &w) != 0) return 1;
    s_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    struct sockaddr_in end = {0};
    end.sin_family = AF_INET;
    end.sin_port = htons((u_short)porta);
    end.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (connect(s_sock, (struct sockaddr *)&end, sizeof(end)) != 0) {
        fprintf(stderr, "could not connect to 127.0.0.1:%d: is the bridge running (experiments/btp_bridge.py, or TraceView with the bridge on)?\n", porta);
        return 1;
    }
    BOOL sim = TRUE;   /* no Nagle: each command goes out at once */
    setsockopt(s_sock, IPPROTO_TCP, TCP_NODELAY, (const char *)&sim, sizeof(sim));
    SetConsoleCtrlHandler(ao_ctrl_c, TRUE);
    periodo_prioridade_alta();

    static char linha[LINHA_MAX], saida[LINHA_MAX];
    if (le_linha(linha, sizeof(linha), 2000) != 1 || !igual(linha, "hello", "traceview", 1)) {
        fprintf(stderr, "the bridge did not answer with the TraceView hello\n");
        return 1;
    }
    char ped[512];
    /* rate = 1/Ts: the controle topic is event-driven, but the board resends the last sample at the subscribed rate (the
     * default of the bridge, 1 kHz, filled the USB and delayed the commands) */
    snprintf(ped, sizeof(ped), "{\"id\":1,\"op\":\"subscribe\",\"device\":\"%s\",\"topic\":\"controle\",\"rate\":%g}\n",
             disp, 1.0 / cfg.e.Ts);
    envia(ped);
    if (resposta(1, linha, sizeof(linha), 3000) || !igual(linha, "ok", "true", 0)) {
        fprintf(stderr, "subscribe refused: %s\n", linha);
        return 1;
    }
    /* The configuration of the board in pieces (the answer to a command through the bridge is cut at ~200 characters):
     * "ext_cfg <parte>/<total>: secao.chave=valor;..." */
    int id = 2, total = 1;
    for (int parte = 0; parte < total; parte++, id++) {
        snprintf(ped, sizeof(ped),
                 "{\"id\":%d,\"op\":\"command\",\"device\":\"%s\",\"text\":\"furuta -ext_cfg %d\",\"wait_ms\":300}\n", id,
                 disp, parte);
        envia(ped);
        if (resposta(id, linha, sizeof(linha), 3000) || texto(linha, "output", saida, sizeof(saida))) {
            fprintf(stderr, "furuta -ext_cfg %d without answer: %s\n", parte, linha);
            return 1;
        }
        char cab[32];
        snprintf(cab, sizeof(cab), "ext_cfg %d/", parte);
        char *ec = strstr(saida, cab);
        if (!ec || sscanf(ec + strlen(cab), "%d", &total) != 1 || !(ec = strstr(ec, ": "))) {
            fprintf(stderr, "furuta -ext_cfg %d: unexpected answer (old firmware?):\n%s\n", parte, saida);
            return 1;
        }
        ec += 2;
        ec[strcspn(ec, "\r\n")] = '\0';
        for (char *tok = strtok(ec, ";"); tok; tok = strtok(NULL, ";"))
            if (config_arg(&cfg, tok)) fprintf(stderr, "ext_cfg: could not apply %s\n", tok);
    }
    config_imprime(&cfg);
    /* short wait_ms: the start takes at least 1 s (pendulum still, hanging) */
    snprintf(ped, sizeof(ped), "{\"id\":%d,\"op\":\"command\",\"device\":\"%s\",\"text\":\"furuta -ext\",\"wait_ms\":300}\n",
             id, disp);
    envia(ped);
    if (resposta(id, linha, sizeof(linha), 3000) || !igual(linha, "ok", "true", 0)) {
        texto(linha, "error", saida, sizeof(saida)) == 0 || texto(linha, "output", saida, sizeof(saida)) == 0
            ? fprintf(stderr, "the firmware did not switch on the external mode:\n%s\n", saida)
            : fprintf(stderr, "furuta -ext without answer: %s\n", linha);
        return 1;
    }
    const ensaio *e = &cfg.e;
    printf("external mode on in the board: waiting for the start (up to 60 s; Ctrl+C sends furuta -stop)\n");
    fflush(stdout);

    FILE *out = livre ? fopen(livre, "w") : NULL;
    if (out)
        fprintf(out, "k,t,theta1,theta2,dtheta1,dtheta2,theta2_ctl,dtheta2_ctl,u,a,n_qp,n_it,t_calc_ms,atraso_ms,atrasados\n");
    controlador ctl;
    int criado = 0, k_ant = -1, buracos = 0, n = 0;
    double th2_ant = 0, voltas = 0, tc_soma = 0, tc_max = 0, at_soma = 0, at_max = 0;
    double ultimo = periodo_agora();
    const char *motivo = "the board stopped publishing (end of the run)";
    for (;;) {
        if (s_parar) {
            manda_comando(disp, "furuta -stop");
            motivo = "Ctrl+C (furuta -stop sent)";
            break;
        }
        int r = le_linha(linha, sizeof(linha), 100);
        if (r < 0) {
            motivo = "the bridge closed the connection";
            break;
        }
        /* checked at each line: outside a run the board resends the last sample, so it is never silent */
        if (periodo_agora() - ultimo > (criado ? 1.0 : 65.0)) break;
        if (r == 0) continue;
        if (!igual(linha, "topic", "controle", 1)) continue;
        const char *v = valor(linha, "v");
        double t, x[4], atraso, atrasados;
        if (!v || *v != '{' || num(v, "t", &t) || num(v, "theta1", &x[0]) || num(v, "theta2", &x[1]) || num(v, "dtheta1", &x[2]) ||
            num(v, "dtheta2", &x[3]))
            continue;
        if (num(v, "t_calc", &atraso)) atraso = NAN;
        if (num(v, "estouros", &atrasados)) atrasados = NAN;
        int k = (int)lround(t / e->Ts);
        /* Without a new event the board resends the last sample at the subscribed rate (the one of the previous run, or all
         * zeros before the 1st): the run only starts at a sample with small k that is not the zeroed one, and
         * repeated ones do not count for "stopped publishing". */
        if (t == 0 && x[0] == 0 && x[1] == 0 && x[2] == 0 && x[3] == 0) continue;
        if (!criado && k > 2) continue;
        if (k <= k_ant) continue;                 /* repeated or out of order */
        ultimo = periodo_agora();
        /* θ2 arrives in [-π, π) (0 = top): unwraps the turns (|Δθ2| < π per period) so that the control sees the continuous angle */
        if (criado) {
            double d = x[1] - th2_ant;
            if (d > PI) voltas -= 2 * PI;
            else if (d < -PI) voltas += 2 * PI;
        }
        th2_ant = x[1];
        x[1] += voltas;
        if (!criado) {
            double t0 = periodo_agora();
            if (controlador_cria(&ctl, &cfg, x) != 0) {
                manda_comando(disp, "furuta -stop");
                motivo = "failed to create the controller";
                break;
            }
            criado = 1;
            printf("start at k = %d: controller created in %.1f ms\n", k, (periodo_agora() - t0) * 1e3);
        } else if (k != k_ant + 1) {
            buracos += k - k_ant - 1;
        }
        k_ant = k;
        double xv[4] = {x[0], x[1], x[2], x[3]};
        mpc_info in;
        double t0 = periodo_agora();
        double a = controlador_passo(&ctl, xv, k * e->Ts, &in);
        double tc = (periodo_agora() - t0) * 1e3;
        char cmd[128];
        snprintf(cmd, sizeof(cmd), "furuta -a %d, %.7g, %.7g", k, a, ctl.u);
        manda_comando(disp, cmd);
        n++;
        tc_soma += tc, tc_max = fmax(tc_max, tc);
        if (isfinite(atraso) && k > 0) at_soma += atraso, at_max = fmax(at_max, atraso);
        if (out)
            fprintf(out, "%d,%.4f,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d,%.4f,%.3f,%.0f\n", k, t, x[0], x[1], x[2],
                    x[3], xv[1], xv[3], ctl.u, a, in.n_qp, in.n_it, tc, atraso, atrasados);
        if (!in.finito) {
            manda_comando(disp, "furuta -stop");
            motivo = "control input not finite (furuta -stop sent)";
            break;
        }
    }
    printf("end: %s\n", motivo);
    if (n)
        printf("%d samples, %d lost on the way | computation here mean %.2f ms, max %.2f | delay sample->control input "
               "(firmware) mean %.2f ms, max %.2f\n",
               n, buracos, tc_soma / n, tc_max, n > 1 ? at_soma / (n - 1) : 0, at_max);
    if (out) fclose(out);
    if (criado) controlador_libera(&ctl);
    closesocket(s_sock);
    WSACleanup();
    return 0;
}
