// Bench test of the pins (`pinos` module of the terminal, src/main.cpp). To check the wiring of the new board.
//
//   pinos -entradas  raw levels of the end stops and of nFAULT (press the switches by hand)
//   pinos -i2c       I2C scan and model of the detected encoder
//   pinos -motor     only in IDLE: switches the driver on and moves 1/8 of a motor revolution each way in each microstep
//                    mode, by direct bit-bang on STEP/DIR. If pins M0..M2 are right, the motor moves the SAME angle
//                    in every mode. Stops at once if an end stop changes state.
// The encoder (θ2) and the switches already show up live in the sensores and maquina topics.
#include "config.h"
#include "controle.h"
#include "embarcado.h"
#include "encoder.h"
#include "pinos.h"
#include "saida.h"

#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static bool ativa(gpio_num_t p) { return gpio_get_level(p) == FIM_NIVEL_ATIVO; }

void pinos_entradas(void)
{
    saida_printf("FIM_NEG(GPIO%d)=%d%s  FIM_POS(GPIO%d)=%d%s  nFAULT(GPIO%d)=%d%s\n", PIN_FIM_NEG,
                 gpio_get_level(PIN_FIM_NEG), ativa(PIN_FIM_NEG) ? " TRIGGERED" : "", PIN_FIM_POS,
                 gpio_get_level(PIN_FIM_POS), ativa(PIN_FIM_POS) ? " TRIGGERED" : "", PIN_FLT, gpio_get_level(PIN_FLT),
                 gpio_get_level(PIN_FLT) == 0 ? " FAULT/no pull-up" : " ok");
}

void pinos_i2c(void)
{
    uint8_t end[16];
    int n = encoder_scan(end, 16);
    saida_printf("I2C SDA=GPIO%d SCL=GPIO%d: %d device(s):", PIN_SDA, PIN_SCL, n);
    for (int i = 0; i < n; i++) saida_printf(" 0x%02X", end[i]);
    saida_printf("\nencoder: %s%s\n", encoder_nome(),
                 encoder_ok() ? "" : " (expected 0x36 = AS5600 or 0x06 = MT6701; nothing: check wires/power)");
}

static void micropasso(int m)
{
    int k = 0;
    for (int v = m; v > 1; v >>= 1) k++;
    gpio_set_level(PIN_M0, k & 1);
    gpio_set_level(PIN_M1, (k >> 1) & 1);
    gpio_set_level(PIN_M2, (k >> 2) & 1);
}

// Moves `passos` (with sign) with a linear velocity ramp. Returns the steps done (stops earlier at a switch).
static int anda(int passos, int m)
{
    int dir = passos >= 0 ? 1 : -1;
    int neg0 = gpio_get_level(PIN_FIM_NEG), pos0 = gpio_get_level(PIN_FIM_POS);   // stops if any of them CHANGES (NO or NC)
    int total = passos * dir;
    gpio_set_level(PIN_DIR, dir * DIR_SINAL > 0);
    esp_rom_delay_us(5);
    // velocity in whole steps/s: starts at 100 and goes up to 400 (≈ 2 rev/s), scaled by the microstep
    const float v0 = 100.0f * m, v1 = 400.0f * m, a = 1500.0f * m;
    float v = v0;
    int dados = 0;
    for (; dados < total; dados++) {
        if (gpio_get_level(PIN_FIM_NEG) != neg0 || gpio_get_level(PIN_FIM_POS) != pos0) {
            saida_printf("  !! end stop changed state, stopped (FIM_NEG=%d FIM_POS=%d)\n",
                         gpio_get_level(PIN_FIM_NEG), gpio_get_level(PIN_FIM_POS));
            break;
        }
        int resta = total - dados;
        float v_freio = v0 + (v1 - v0) * (float)resta / (float)(total / 2 + 1);
        float alvo = v1 < v_freio ? v1 : v_freio;
        v = v < alvo ? v + a / v : alvo;
        int periodo = (int)(1e6f / v);
        gpio_set_level(PIN_STEP, 1);
        esp_rom_delay_us(3);
        gpio_set_level(PIN_STEP, 0);
        esp_rom_delay_us(periodo > 3 ? periodo - 3 : 1);
        if ((dados & 63) == 63) vTaskDelay(1);   // does not hold core 0 (1 kHz loop, BTP)
    }
    return dados * dir;
}

const char *pinos_motor(void)
{
    if (embarcado_ativo()) return "a run is in progress";
    if (controle_estado() != EST_OCIOSO) return "only in IDLE (furuta -driver 0 first)";
    static const int MODOS[] = {1, 2, 4, 8, 16, 32};
    saida_printf("STEP=GPIO%d DIR=GPIO%d EN=GPIO%d M0=GPIO%d M1=GPIO%d M2=GPIO%d\n", PIN_STEP, PIN_DIR, PIN_EN, PIN_M0,
                 PIN_M1, PIN_M2);
    pinos_entradas();
    if (gpio_get_level(PIN_FLT) == 0 && USA_PINO_FALHA)
        saida_printf("nFAULT at 0 before switching on: driver fault or missing pull-up\n");
    int dir0 = gpio_get_level(PIN_DIR);          // the step generator keeps the direction: give it back the same at the end
    gpio_hold_dis(PIN_EN);                       // off, EN stays with hold (stepper_habilita)
    gpio_set_level(PIN_EN, 0);
    vTaskDelay(pdMS_TO_TICKS(50));
    saida_printf("driver on. Each mode: +1/8 of a motor revolution and back. The angle must be the same.\n");
    for (int i = 0; i < (int)(sizeof(MODOS) / sizeof(MODOS[0])); i++) {
        int m = MODOS[i];
        micropasso(m);
        vTaskDelay(pdMS_TO_TICKS(20));
        int ida = anda(MOTOR_PASSOS_VOLTA * m / 8, m);
        vTaskDelay(pdMS_TO_TICKS(300));
        int volta = anda(-ida, m);
        saida_printf("  1/%-2d: %5d steps out, %5d back | nFAULT=%d\n", m, ida, volta, gpio_get_level(PIN_FLT));
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    micropasso(MICROPASSO);
    gpio_set_level(PIN_DIR, dir0);
    gpio_set_level(PIN_EN, 1);
    gpio_hold_en(PIN_EN);
    saida_printf("driver off\n");
    return NULL;
}
