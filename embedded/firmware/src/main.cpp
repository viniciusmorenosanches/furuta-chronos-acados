// Furuta pendulum on the ESP32-S3: app_main and the communication with TraceView, a TraceKit device "furuta" over the native
// USB (Serial, no encryption). The C core (loop, motor, encoder, MPC) is in components/furuta.
//
// Terminal (help lists everything):
//   furuta -origem | -zera | -driver <0|1> | -status           inner loop (controle.c)
//   furuta -start | -dry | -bench | -sim                       run (embarcado.c): control, dry, benchmark, simulated
//   furuta -stop                                               stops the run and interrupts the operation in progress
//   furuta -grava <hz> | -grava_info | -dump <0|1> <i0>        last run recorded in PSRAM (gravador.c), downloaded
//                                                              by baixa_ensaio.py (.mat)
//   Operations (operacao.c: state machine in a task; the command returns at once, the progress goes to the log):
//   furuta -home                                               homing on the end stops
//   furuta -auto                                               zero + homing + calibration + side from the offset + start
//   furuta -lote <n>, <s>                                      n swing-ups alternating the side
//   furuta -inclina                                            arm sweep: table tilt (inclina.c)
//   furuta -calibra | -ident <l2>                              free oscillation: θ2 zero | I2, mu2 (ident.c)
//   furuta -excita <n> | -excita_usa | -excita_grava | -excita_esquece   identification of [fisico] (excitacao.c)
//   ini -set <secao.chave=valor> | -show | -reset             configuration (keys of common/furuta.ini; lists with
//                                                              spaces: ini -set mpc.Q=10 100 5 1). Not "cfg": that
//                                                              module belongs to TraceKit (settings in NVS)
//   pinos -entradas | -i2c | -motor                            bench test (pinos.c)
//   btp -bootloader                                            from TraceKit: ROM flashing mode for 30 s (no BOOT)
// Topics:
//   controle  every MPC period during the run (event): t, θ1, θ2 ([-π, π), 0 = top), dθ1, dθ2 (estimated), u, a, n_qp, n_it,
//             t_calc, estouros
//   sensores  reading of the 1 kHz loop, up to 125 Hz (also outside the run)
//   maquina   text: operation, loop state, error, run phase, switches, nFAULT, encoder
//
// Tasks: comms (priority 10) and the TraceKit shell on core 0, below the 1 kHz loop (configMAX - 2); the
// operation (5) and the telemetry (4) also on core 0. Core 1 has only the MPC.
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include <TraceKit.h>

#include <cmath>

extern "C" {
#include "controle.h"
#include "embarcado.h"
#include "encoder.h"
#include "excitacao.h"
#include "gravador.h"
#include "operacao.h"
#include "pinos.h"
#include "saida.h"
#include "stepper.h"
#include "termopar.h"
}

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

constexpr float kPi = 3.14159265358979f;

// Axis ranges in TraceView (.f32(name, unit, min, max)): the limits of the system with a 20% margin
constexpr double kFolga = 1.2;
constexpr double kTheta1 = 1.8 * kFolga;    // arm travel: measured half travel 1.71 rad
constexpr double kVel = 25 * kFolga;     // V_MAX of the loop (dθ1) [rad/s]
constexpr double kVel2 = 40 * kFolga;    // ensaio.dtheta2_aborta [rad/s]
constexpr double kU = 2.5 * kFolga;      // virtual torque: default mpc.u_max 2.5 [N·m]
constexpr double kAcel = 300 * kFolga;   // A_MAX of the loop [rad/s²]
constexpr double kAng = kPi * kFolga;    // θ2 in [-π, π)
constexpr double kAngHist = 1.5 * kPi * kFolga;   // θ2 with hysteresis in [-3π/2, 3π/2]

float wrap(float a) { return a - 2.0f * kPi * std::floor((a + kPi) / (2.0f * kPi)); }

// θ2 sent to TraceView: removes whole turns only when it goes past ±3π/2 (lying flat, after one extra turn).
// The plain cut at ±π falls right at the bottom, where the pendulum spends all its time; with the hysteresis it jumps neither at the bottom
// (±π) nor at the top (0), only when it really turns. Only when sending: the loop keeps the continuous one.
float wrap_histerese(float a) {
    static float voltas = 0.0f;   // multiple of 2π already removed (only the comms task calls it)
    float y = a - voltas;
    while (y > 1.5f * kPi) voltas += 2.0f * kPi, y -= 2.0f * kPi;
    while (y < -1.5f * kPi) voltas -= 2.0f * kPi, y += 2.0f * kPi;
    return y;
}

class Furuta : public tracekit::App {
public:
    tracekit::DeviceConfig config() const override {
        return {
            .name = "furuta",   // over TCP: furuta.local
            // Link saved in NVS (btp -link_set tcp|serial and btp -reboot); Serial with nothing saved or if TCP does not come up
            // (no key). Emergency exit, if the saved Wi-Fi does not connect: negative end stop pressed at boot
            // forces Serial (controle_init has already read the switches).
            .link = controle_fim_neg() ? tracekit::Link::Serial : tracekit::Link::FromSettings,
            .fallback = tracekit::Link::Serial,
            .memory = tracekit::Memory::Medium,
            .comms = {.core = 0, .priority = 10U, .period_ms = 1U},
            .shell = {.core = 0},
            .serial_port = tracekit::SerialPort::Usb,   // TinyUSB CDC on the native USB
            .serial_cleartext = true,   // Serial stays in clear text even with the key; TCP is always encrypted
#ifdef FURUTA_DEBUG_BOOT
            .debug_log = true,   // esp32s3_debug: steps of begin(), heap and stacks on the USB-JTAG console
#endif
            // recovery (default): btp -recovery / File → Upload Firmware in TraceView, over Wi-Fi (ota_0 of the table)
        };
    }
    // TCP key: data/furuta.key (provision_key.py), imported into NVS at the first boot. LittleFS in the
    // "storage" partition (wifi.txt, the key before the import).
    tracekit::StorageConfig storage() const override { return {.key_file = "furuta.key"}; }

    void commands(tracekit::Commands& c) override {
        c.module("furuta", "Pendulum: inner loop, operations and run")
            .add("home", [] { return pede(PED_HOME); }, "furuta -home: homing on the end stops (switches the driver on)")
            .add("auto", [] { return pede(PED_AUTO); },
                 "furuta -auto: zero (pendulum still, hanging), homing, zero from the oscillation (inclinacao.pontos), swing-up "
                 "side from the sign of the top offset (ensaio.lado_auto) and start")
            .add("lote", [](uint8_t n, uint8_t dur) { return pede(PED_LOTE, n, dur); },
                 "furuta -lote <n>, <s>: n swing-ups of s seconds alternating the side (+π, −π, ...); in the log, one line per "
                 "swing-up and the summary per side")
            .add("inclina", [] { return pede(PED_INCLINA); },
                 "furuta -inclina: sweeps the arm and measures the table tilt, written to flash (after the homing, pendulum "
                 "hanging; ~1 min: let the motor cool down before the start)")
            .add("calibra", [] { return pede(PED_CALIBRA); },
                 "furuta -calibra: θ2 zero from the centre of the free oscillation (release from 30-60°; up to ~50 s)")
            .add("ident", [](float l2) { return pede(PED_IDENT, l2); },
                 "furuta -ident <measured l2 [m]>: free oscillation with the arm held -> I2 and mu2 (up to ~50 s)")
            .add("excita", [](uint8_t n) { return pede(PED_EXCITA, n); },
                 "furuta -excita <n>: n runs of the arm on a multisine with the pendulum hanging (does the homing if needed; "
                 "excita.duracao s each) -> robust regression of [fisico]; then -excita_usa or -excita_grava")
            .add("teste_motor", [](float A, float w, uint8_t n) {
                if (operacao_ocupada() || embarcado_ativo()) return err("a run or operation is in progress");
                if (!controle_teste_motor(A, w, n)) return err("only in READY (do -home), A <= 1500, 1 < w < 100, n 1-20");
                tracekit::printf("teste_motor: a = %.0f cos(%.1f t), max v %.1f rad/s, travel ±%.2f rad, %d cycles\n",
                                 (double)A, (double)w, (double)(A / w), (double)(A / (w * w)), n);
                return uint8_t{RESULT_OK};
            }, "furuta -teste_motor <A [rad/s²]>, <w [rad/s]>, <ciclos>: sinusoid on the arm (after -home); the next -home "
               "shows the lost steps")
            .add("excita_usa", [] { return usa_excita(false); },
                 "furuta -excita_usa: the [fisico] of the last -excita into the configuration in use (until the reset)")
            .add("excita_grava", [] { return usa_excita(true); },
                 "furuta -excita_grava: the same, and writes it to flash (holds at boot, on top of furuta.ini)")
            .add("excita_esquece", [] {
                if (!embarcado_fisico_esquece()) return err("could not erase it from flash");
                tracekit::printf("[fisico] erased from flash: from the next boot (or ini -reset) the one in furuta.ini holds\n");
                return uint8_t{RESULT_OK};
            }, "furuta -excita_esquece: erases the [fisico] written by -excita_grava")
            .add("stop", [] {
                operacao_aborta();
                embarcado_desliga();
                return uint8_t{RESULT_OK};
            }, "furuta -stop: stops the run and interrupts the operation in progress")
            .add("origem", [] { return origem(); }, "furuta -origem: θ1 = 0 here, without homing (limit ±0.5 rad)")
            .add("zera", [] {
                if (operacao_ocupada()) return err("an operation is in progress");
                controle_zera_pendulo();
                tracekit::printf("θ2 = π (pendulum still, hanging)\n");
                return uint8_t{RESULT_OK};
            }, "furuta -zera: pendulum still, hanging, θ2 = π")
            .add("driver", [](uint8_t on) { return driver(on); }, "furuta -driver <0|1>: switches the DRV8825 off/on")
            .add("status", [] { return status(); }, "furuta -status: operation, state, switches, encoder, run")
            .add("start", [] { return liga(1); }, "furuta -start: control (after the homing; waits for the start)")
            .add("dry", [] { return liga(2); }, "furuta -dry: dry run (computes with the sensors, no motor)")
            .add("bench", [] { return liga(3); }, "furuta -bench: MPC time with the configuration in use (simulated plant)")
            .add("sim", [] { return liga(4); },
                 "furuta -sim: simulated run in real time (plant of the [sim] section), with telemetry; no motor")
            .add("ext", [] { return ext(); },
                 "furuta -ext: control from the PC (after the homing): waits for the start like -start, publishes each sample "
                 "in the controle topic and applies the furuta -a from the PC (pc/ext_ctl.exe through the TCP bridge of TraceView, Serial "
                 "link). In the telemetry, t_calc = delay sample->control input [ms] and estouros = late control inputs")
            .add("ext_cfg", [](uint8_t parte) { return ext_cfg(parte); },
                 "furuta -ext_cfg <parte>: configuration for the PC (ini -set of the session, [fisico] and tilt from flash, "
                 "θ1 from the homing, trim) in pieces: \"ext_cfg <parte>/<total>: ...\"")
            .add("a", [](uint32_t k, float a, float u) {
                // 50 Hz path: no printf nor log (each extra line competes with the telemetry for the link)
                return embarcado_ext_comando((int)k, a, u) ? uint8_t{RESULT_OK} : uint8_t{RESULT_ERROR};
            }, "furuta -a <k>, <a [rad/s²]>, <u [N·m]>: control input from the PC for sample k (only in -ext)")
            .add("grava", [](uint16_t hz) {
                if (gravador_gravando()) return err("recording: wait for the end of the run");
                if (!gravador_taxa(hz)) return err("hz: divisor of 1000 (1000, 500, 250, 200, 100, ...) or 0");
                tracekit::printf("fast series at %d Hz in the next runs%s\n", gravador_hz(),
                                 hz ? "" : " (off: only the MPC one)");
                return uint8_t{RESULT_OK};
            }, "furuta -grava <hz>: rate of the recording of the loop in PSRAM (default 1000; 0 = only the MPC one). The last run "
               "stays recorded in full: baixa_ensaio.py downloads it and saves the .mat")
            .add("grava_info", [] { return grava_info(); },
                 "furuta -grava_info: what is recorded (samples, rates, fields, configuration of the run)")
            .add("dump", [](uint8_t serie, uint32_t i0) { return dump(serie, i0); },
                 "furuta -dump <0|1> <i0>: block of the fast (0) or slow (1) series from sample i0, in base64 "
                 "with CRC32 (for baixa_ensaio.py)");
        c.module("ini", "Control configuration (keys of common/furuta.ini)")
            .add("set", [](const char* par) { return set(par); },
                 "ini -set <secao.chave=valor>: e.g. mpc.Np=8; lists with spaces: mpc.Q=10 100 5 1")
            .add("show", [] { return show(); }, "ini -show: configuration in use")
            .add("reset", [] {
                if (embarcado_ativo() || operacao_ocupada()) return err("a run or operation is in progress");
                embarcado_config_padrao();
                return show();
            }, "ini -reset: back to the built-in common/furuta.ini");
        c.module("pinos", "Bench test of the pins")
            .add("entradas", [] {
                pinos_entradas();
                return uint8_t{RESULT_OK};
            }, "pinos -entradas: raw levels of the switches and of nFAULT")
            .add("i2c", [] {
                pinos_i2c();
                return uint8_t{RESULT_OK};
            }, "pinos -i2c: bus scan and detected encoder")
            .add("motor", [] {
                if (operacao_ocupada()) return err("an operation is in progress");
                const char* e = pinos_motor();
                return e ? err(e) : uint8_t{RESULT_OK};
            }, "pinos -motor: 1/8 of a turn in each microstep mode (only in IDLE)");
    }

    void topics(tracekit::Topics& t) override {
        controle_ = t.topic("controle", tracekit::OnEvent)
                        .f32("t", "s")
                        .f32("theta1", "rad", -kTheta1, kTheta1)
                        .f32("theta2", "rad", -kAng, kAng)   // in [-π, π): 0 = top
                        .f32("dtheta1", "rad/s", -kVel, kVel)
                        .f32("dtheta2", "rad/s", -kVel2, kVel2)
                        .f32("u", "N·m", -kU, kU)
                        .f32("a", "rad/s²", -kAcel, kAcel)
                        .u8("n_qp")
                        .range(0, 10 * kFolga)
                        .u8("n_it")
                        .range(0, 100 * kFolga)
                        .f32("t_calc", "ms", 0, 20 * kFolga)
                        .u16("estouros")
                        .f32("trim", "rad", -0.1, 0.1)   // trim of the θ2 zero ([trim] section of furuta.ini)
                        .fill([this](tracekit::Sample& s) {
                            telemetria_t tl;
                            taskENTER_CRITICAL(&mux_);
                            tl = tel_;
                            taskEXIT_CRITICAL(&mux_);
                            s.put("t", tl.t)
                                .put("theta1", tl.x[0])
                                .put("theta2", wrap(tl.x[1]))
                                .put("dtheta1", tl.x[2])
                                .put("dtheta2", tl.x[3])
                                .put("u", tl.u)
                                .put("a", tl.a)
                                .put("n_qp", tl.n_qp)
                                .put("n_it", tl.n_it)
                                .put("t_calc", tl.t_calc_ms)
                                .put("estouros", tl.estouros)
                                .put("trim", tl.trim);
                        });
        t.topic("sensores", tracekit::Hz(125))   // 8 ms: whole period on the 1 ms scheduler
            .f32("theta1", "rad", -kTheta1, kTheta1)
            .f32("theta2", "rad", -kAngHist, kAngHist)     // only when sending: turns removed with hysteresis (wrap_histerese)
            .f32("theta2_topo", "rad", -kAng, kAng)        // θ2 in [-π, π): 0 = top
            .f32("dtheta1", "rad/s", -kVel, kVel)
            .f32("dtheta2", "rad/s", -kVel2, kVel2)
            .fill([](tracekit::Sample& s) {
                leitura_t x;
                float xs[4];
                if (embarcado_sim_leitura(xs)) {   // furuta -sim: what the simulated plant measures
                    x.t1 = xs[0], x.t2 = xs[1], x.dt1 = xs[2], x.dt2 = xs[3];
                } else {
                    controle_leitura(&x);
                }
                s.put("theta1", x.t1)
                    .put("theta2", wrap_histerese(x.t2))
                    .put("theta2_topo", wrap(x.t2))
                    .put("dtheta1", x.dt1)
                    .put("dtheta2", x.dt2);
            });
        t.topic("temperatura", tracekit::Hz(2))   // driver thermocouple (MAX6675; termopar.c): NAN without a reading
            .f32("driver", "°C", 0, 120)
            .fill([](tracekit::Sample& s) { s.put("driver", termopar_temp()); });
        t.text("maquina", tracekit::Hz(2), [](tracekit::Text& out) {
            estado_t e = controle_estado();
            out.printf("operation %s | loop %s%s%s | run %s | fim_neg %d fim_pos %d nFAULT %d | encoder %s | "
                       "θ1 limit %.3f rad | driver %.1f °C (%s)",
                       operacao_nome(), controle_estado_nome(e), controle_erro()[0] ? " - " : "", controle_erro(),
                       embarcado_fase_nome(embarcado_fase()), controle_fim_neg(), controle_fim_pos(),
                       controle_falha_driver(), encoder_nome(), (double)controle_limite(), (double)termopar_temp(),
                       termopar_estado());
        });
    }

    // Telemetry task: each MPC sample becomes an event of the controle topic. comms (higher priority, same
    // core) wakes up in publish() and calls fill() at once, before the next sample (20 ms later).
    void publica_telemetria() {
        telemetria_t tl;
        for (;;) {
            if (!embarcado_telemetria(&tl, 1000)) continue;
            taskENTER_CRITICAL(&mux_);
            tel_ = tl;
            taskEXIT_CRITICAL(&mux_);
            device().publish(controle_);
        }
    }

private:
    static uint8_t err(const char* motivo) {
        tracekit::log(tracekit::LogLevel::Error, "error: %s", motivo);
        tracekit::printf("error: %s\n", motivo);
        return RESULT_ERROR;
    }

    // Long operation (operacao.c): only the request; the operation task does the rest and writes to the log
    static uint8_t pede(op_pedido p, double arg = 0, int dur = 0) {
        const char* e = operacao_pede(p, arg, dur);
        if (e) return err(e);
        // from the request and not from operacao_nome(): the task may not have left LIVRE yet
        tracekit::printf("%s: started; progress in the log (furuta -stop interrupts it)\n", operacao_pedido_nome(p));
        return RESULT_OK;
    }

    // Long text through the terminal: tracekit::printf formats up to 1 KB per call (the whole answer goes up to 2 KB)
    static void imprime(const char* txt, int n) {
        for (int i = 0; i < n; i += 900) tracekit::printf("%.*s", n - i < 900 ? n - i : 900, txt + i);
    }

    static uint8_t grava_info() {
        static char buf[2000];
        imprime(buf, gravador_info(buf, sizeof(buf)));
        return RESULT_OK;
    }

    static uint8_t dump(uint8_t serie, uint32_t i0) {
        if (gravador_gravando()) return err("recording: wait for the end of the run");
        static char buf[2000];
        imprime(buf, gravador_bloco(serie, (int)i0, buf, sizeof(buf)));
        return RESULT_OK;
    }

    static uint8_t usa_excita(bool grava) {
        const char* e = excitacao_usa(grava);
        if (e) return err(e);
        return RESULT_OK;
    }

    static uint8_t origem() {
        if (embarcado_ativo() || operacao_ocupada()) return err("a run or operation is in progress");
        controle_origem_aqui();
        if (controle_estado() != EST_PRONTO) return err(controle_estado_nome(controle_estado()));
        saida_aviso("ready: half travel %.4f rad, software limit ±%.4f rad", (double)controle_meio_curso(),
                    (double)controle_limite());
        return RESULT_OK;
    }

    static uint8_t driver(uint8_t on) {
        // does not switch the driver off in the middle of the control or of an operation (-stop is what interrupts them)
        if (embarcado_ativo() || operacao_ocupada()) return err("a run or operation is in progress");
        controle_habilita(on != 0U);
        tracekit::printf("driver %s (redo the homing)\n", on ? "on" : "off");
        return RESULT_OK;
    }

    static uint8_t status() {
        leitura_t x;
        controle_leitura(&x);
        tracekit::printf("operation %s\n"
                         "loop %s %s | run %s | fim_neg %d fim_pos %d nFAULT %d | encoder %s\n"
                         "θ1 %.4f θ2 %.4f dθ1 %.3f dθ2 %.3f | half travel %.4f limit %.4f\n"
                         "driver %.2f °C (thermocouple: %s)\n",
                         operacao_nome(), controle_estado_nome(controle_estado()), controle_erro(),
                         embarcado_fase_nome(embarcado_fase()), controle_fim_neg(), controle_fim_pos(),
                         controle_falha_driver(), encoder_nome(), (double)x.t1, (double)x.t2, (double)x.dt1,
                         (double)x.dt2, (double)controle_meio_curso(), (double)controle_limite(),
                         (double)termopar_temp(), termopar_estado());
        return RESULT_OK;
    }

    static uint8_t liga(int modo) {
        if (operacao_ocupada()) return err("an operation is in progress (furuta -stop interrupts it)");
        const char* e = embarcado_liga(modo);
        if (e) return err(e);
        saida_aviso("%s", modo == 1 ? "control on: waiting for the start condition"
                               : modo == 2 ? "dry run on"
                               : modo == 3 ? "bench running on core 1"
                               : modo == 4 ? "simulation on (furuta -stop stops it)"
                                           : "external on: waiting for the start condition");
        return RESULT_OK;
    }

    // furuta -ext: switches mode 5 on (the PC fetches the configuration before, with furuta -ext_cfg)
    static uint8_t ext() {
        if (operacao_ocupada()) return err("an operation is in progress (furuta -stop interrupts it)");
        if (controle_estado() != EST_PRONTO) return err("do the homing first (furuta -home)");
        return liga(5);
    }

    // furuta -ext_cfg <parte>: the configuration for the PC (embarcado_ext_cfg) in pieces of up to EXT_CFG_PEDACO
    // characters, cut between the "secao.chave=valor": the answer to a command through the TraceView bridge is cut
    // at ~200 characters. Prints "ext_cfg <parte>/<total>: <piece>".
    static constexpr int EXT_CFG_PEDACO = 140;
    static uint8_t ext_cfg(int parte) {
        static char buf[1536];
        int n = embarcado_ext_cfg(buf, sizeof(buf));
        if (n >= (int)sizeof(buf)) return err("configuration too large (too many ini -set)");
        int ini[32], fim[32], total = 0;   // pieces [ini, fim), without the ';' between them
        for (int i = 0; i < n && total < 32;) {
            int j = i, corte = -1;
            while (j < n && j - i <= EXT_CFG_PEDACO) {
                if (buf[j] == ';') corte = j;
                j++;
            }
            if (j >= n && j - i <= EXT_CFG_PEDACO) corte = n;   // the rest fits
            if (corte <= i) return err("a secao.chave=valor longer than the piece");
            ini[total] = i, fim[total] = corte, total++;
            i = corte + 1;
        }
        if (parte < 0 || parte >= total) return err("no such part");
        tracekit::printf("ext_cfg %d/%d: %.*s\n", parte, total, fim[parte] - ini[parte], buf + ini[parte]);
        return RESULT_OK;
    }

    static uint8_t set(const char* par) {
        if (embarcado_ativo() || operacao_ocupada()) return err("a run or operation is in progress");
        if (!embarcado_config(par)) return err("unknown key or invalid value (use secao.chave=valor)");
        tracekit::printf("ok: %s\n", par);
        return RESULT_OK;
    }

    static uint8_t show() {
        static char buf[1024];
        embarcado_config_texto(buf, sizeof(buf));
        tracekit::printf("%s\n", buf);
        return RESULT_OK;
    }

    tracekit::Topic controle_;
    telemetria_t tel_ = {};
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

Furuta app;
TraceKit device(app);

void tarefa_telemetria(void*) { app.publica_telemetria(); }

// Text of the C core (saida.h): terminal, and the warnings (1) and errors (2) also in the log panel
void saida_tracekit(int aviso, const char* texto) {
    if (aviso) {
        tracekit::log(aviso == 2 ? tracekit::LogLevel::Error : tracekit::LogLevel::Info, "%s", texto);
        tracekit::printf("%s\n", texto);
    } else {
        tracekit::printf("%s", texto);
    }
}

}  // namespace

#ifdef FURUTA_BENCH_SERIAL
// esp32s3_bench: no BTP/TinyUSB. The boot runs furuta -bench (same mpc task, same stack) with CHRONOS and
// with acados and prints to the USB-JTAG console (pio device monitor). To measure on a bare board, without TraceView.
static void saida_console(int aviso, const char* texto) {
    if (aviso) printf("%s %s\n", aviso == 2 ? "!!" : "!", texto);
    else printf("%s", texto);
    fflush(stdout);
}

static void alocacao_falhou(size_t tam, uint32_t, const char* func) {
    esp_rom_printf("\n!!! allocation failed: %u B (%s), free heap %u B, largest block %u B\n", (unsigned)tam, func,
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                   (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

static void sinal_de_vida(void*) {   // core 0: tells a stuck core 1 from a frozen system
    for (int s = 0;; s += 5) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        printf("[alive %d s, free heap %u B]\n", s + 5, (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT));
    }
}

static void bench_serial(const char* solver, const char* duracao) {
    char a[64], b[64];
    snprintf(a, sizeof a, "mpc.solver=%s", solver);
    snprintf(b, sizeof b, "ensaio.duracao=%s", duracao);
    printf("\n===== bench %s, %s s simulated =====\n", solver, duracao);
    if (!embarcado_config(a) || !embarcado_config(b)) printf("! configuration refused\n");
    const char* r = embarcado_liga(3);
    if (r) printf("! bench refused: %s\n", r);
    vTaskDelay(pdMS_TO_TICKS(200));
    while (embarcado_ativo()) vTaskDelay(pdMS_TO_TICKS(200));
}
#endif

extern "C" void app_main(void) {
    static const char* TAG = "furuta";
#ifdef FURUTA_BENCH_SERIAL
    for (int i = 30; i > 0; i--) {   // time for the monitor to open (the pio upload still takes a while after the reset)
        printf("bench over serial in %d s\n", i);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    embarcado_init();
    saida_registra(saida_console);
    printf("free heap at boot %u B, largest block %u B\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    heap_caps_register_failed_alloc_callback(alocacao_falhou);
    xTaskCreatePinnedToCore(sinal_de_vida, "vivo", 3072, nullptr, 3, nullptr, 0);
    bench_serial("acados", "0.2");   // 10 steps: short rounds first, to have numbers even if it freezes
    bench_serial("acados", "1");
    bench_serial("acados", "3");
    bench_serial("chronos", "30");
    printf("\n===== end of the benches =====\n");
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
#endif
#ifdef FURUTA_DEBUG_BOOT   // esp32s3_debug: the console (USB-JTAG) is visible before TinyUSB takes the USB
    for (int i = 4; i > 0; i--) {
        ESP_LOGI(TAG, "boot: TraceKit in %d s", i);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#endif
    ESP_LOGI(TAG, "controle_init");
    controle_init();   // 1 kHz loop and step ISR on core 0
    termopar_init();   // driver temperature (MAX6675), 4 Hz task on core 0
    ESP_LOGI(TAG, "embarcado_init");
    embarcado_init();  // configuration = built-in common/furuta.ini; MPC task on core 1
    operacao_init();   // task of the long operations (home, auto, lote, calibrations) on core 0
    saida_registra(saida_tracekit);
    ESP_LOGI(TAG, "device.begin (the USB goes to TinyUSB)");
    if (device.begin() != ESP_OK)   // without USB there is no way to show it; in esp32s3_debug it goes to the USB-JTAG console
        ESP_LOGE(TAG, "device.begin: %s: %s", device.last_error().module, device.last_error().message);
    embarcado_inclinacao_carrega();   // the table measured by -inclina (NVS: TraceKit initialises it in begin)
    xTaskCreatePinnedToCore(tarefa_telemetria, "telemetria", 4096, nullptr, 4, nullptr, 0);
}
