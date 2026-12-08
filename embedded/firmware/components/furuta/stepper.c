#include "config.h"
#include "stepper.h"

#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_attr.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"

// Accumulator increment in Q31 (2^31 = 1 step per tick). The STEP pulse stays high for one tick and low
// for at least one tick, so the increment is limited to < 0.5 step/tick (2^30).
#define UM_PASSO   (1u << 31)
#define INC_MAX    ((int32_t)(1u << 30) - 1)

static volatile int32_t s_passos = 0;
static volatile int32_t s_inc = 0;        // steps/tick in Q31, signed
static bool s_habilitado = false;

static bool IRAM_ATTR tick(gptimer_handle_t t, const gptimer_alarm_event_data_t *e, void *ctx)
{
    static uint32_t acc = 0;
    static int dir = 1;
    static bool alto = false;

    int32_t inc = s_inc;
    if (alto) {                                     // closes the pulse of the previous tick
        gpio_ll_set_level(&GPIO, PIN_STEP, 0);
        alto = false;
    } else if (inc != 0 && (inc > 0 ? 1 : -1) != dir) {
        dir = -dir;                                 // changes DIR in a tick without a pulse (setup >= 1 tick)
        gpio_ll_set_level(&GPIO, PIN_DIR, dir * DIR_SINAL > 0);
        return false;
    }
    acc += (uint32_t)(inc >= 0 ? inc : -inc);
    if (acc >= UM_PASSO) {                          // never happens in a tick with the pulse high (inc < 2^30)
        acc -= UM_PASSO;
        gpio_ll_set_level(&GPIO, PIN_STEP, 1);
        alto = true;
        s_passos += dir;
    }
    return false;
}

static void configura_micropasso(void)
{
    int m = 0;                                      // DRV8825 table: M2 M1 M0 = log2(microstep)
    for (int k = MICROPASSO; k > 1; k >>= 1) m++;
    gpio_set_level(PIN_M0, m & 1);
    gpio_set_level(PIN_M1, (m >> 1) & 1);
    gpio_set_level(PIN_M2, (m >> 2) & 1);
}

void stepper_init(void)
{
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_STEP) | (1ULL << PIN_DIR) | (1ULL << PIN_EN) |
                        (1ULL << PIN_M0) | (1ULL << PIN_M1) | (1ULL << PIN_M2),
        .mode = GPIO_MODE_INPUT_OUTPUT,             // reads the level back (pinos -motor gives DIR back the same)
    };
    gpio_hold_dis(PIN_EN);                          // the hold from before the reset (stepper_habilita) is only released here
    gpio_config(&out);
    gpio_set_level(PIN_EN, 1);                      // starts off
    gpio_hold_en(PIN_EN);
    gpio_set_level(PIN_STEP, 0);
    gpio_set_level(PIN_DIR, DIR_SINAL > 0);         // dir = +1
    configura_micropasso();

    gptimer_handle_t timer;
    gptimer_config_t cfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
    };
    gptimer_new_timer(&cfg, &timer);
    gptimer_alarm_config_t alarme = {
        .alarm_count = 1000000 / PASSO_ISR_HZ,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    gptimer_set_alarm_action(timer, &alarme);
    gptimer_event_callbacks_t cbs = {.on_alarm = tick};
    gptimer_register_event_callbacks(timer, &cbs, NULL);
    gptimer_enable(timer);
    gptimer_start(timer);
}

// Off, nENABLE stays at 1 with the pad hold (GPIO6 is RTC on the S3): the hold survives the software reset, and the
// ROM flashing mode (btp -bootloader) and the TraceKit recovery do not touch the pin. Released, the nENBL of the
// DRV8825 has an internal pull-down: the driver would switch on, energising the motor (beeping) while the board does not run this firmware.
void stepper_habilita(bool ligado)
{
    if (!ligado) s_inc = 0;
    if (ligado) gpio_hold_dis(PIN_EN);
    gpio_set_level(PIN_EN, ligado ? 0 : 1);
    if (!ligado) gpio_hold_en(PIN_EN);
    s_habilitado = ligado;
}

bool stepper_habilitado(void) { return s_habilitado; }

float stepper_v_limite(void)
{
    return (float)INC_MAX / (float)UM_PASSO * PASSO_ISR_HZ / PASSOS_POR_RAD;
}

void stepper_velocidade(float rad_s)
{
    double inc = (double)rad_s * PASSOS_POR_RAD / PASSO_ISR_HZ * (double)UM_PASSO;
    if (inc > INC_MAX) inc = INC_MAX;
    if (inc < -INC_MAX) inc = -INC_MAX;
    s_inc = s_habilitado ? (int32_t)inc : 0;
}

int32_t stepper_passos(void) { return s_passos; }
