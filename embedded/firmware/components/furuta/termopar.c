/* Driver thermocouple: MAX6675 through hand-made SPI (bit-bang), read only.
 *
 * 16-bit frame, MSB first, valid after CS falls: D15 = 0, D14..D3 = temperature (12 bits, 0.25 °C),
 * D2 = 1 if the thermocouple is open, D1 = id, D0 = state. The bit goes out on the falling edge of SCK; read with SCK
 * low and raise it. Raising CS starts a new conversion (~220 ms): reading faster than that returns the same one and
 * interrupts it. Without the module, SO stays on the pull-up and reads 0xFFFF (D15 of the MAX6675 is always 0).
 *
 * Why it matters: the table sweep (furuta -inclina) keeps the driver on for ~1 min, the motor loses torque and the
 * swing-up right after it is bad (14/11). With the temperature in the topic and in the log one can see how much. */
#include "config.h"
#include "termopar.h"

#include <math.h>
#include <stdint.h>

#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PERIODO_MS 250

static volatile float s_temp = NAN;
static const char *volatile s_estado = "starting";

static uint16_t le_quadro(void)
{
    uint16_t v = 0;
    gpio_set_level(PIN_TC_CS, 0);
    esp_rom_delay_us(2);
    for (int i = 15; i >= 0; i--) {
        gpio_set_level(PIN_TC_SCK, 0);
        esp_rom_delay_us(2);   // MAX6675: SCK up to 4.3 MHz; margin for long wires
        if (gpio_get_level(PIN_TC_SO)) v |= (uint16_t)(1U << i);
        gpio_set_level(PIN_TC_SCK, 1);
        esp_rom_delay_us(2);
    }
    gpio_set_level(PIN_TC_SCK, 0);
    gpio_set_level(PIN_TC_CS, 1);   // starts the next conversion
    return v;
}

static void tarefa(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(300));   // first conversion after CS rises in init
    TickType_t ultimo = xTaskGetTickCount();
    for (;;) {
        uint16_t q = le_quadro();
        if (q == 0xFFFF || (q & 0x8000)) {
            s_temp = NAN, s_estado = "no module";
        } else if (q & 0x0004) {
            s_temp = NAN, s_estado = "open thermocouple";
        } else {
            s_temp = (float)(q >> 3) * 0.25f, s_estado = "ok";
        }
        xTaskDelayUntil(&ultimo, pdMS_TO_TICKS(PERIODO_MS));
    }
}

void termopar_init(void)
{
    gpio_config_t out = {.pin_bit_mask = (1ULL << PIN_TC_SCK) | (1ULL << PIN_TC_CS), .mode = GPIO_MODE_OUTPUT};
    gpio_config(&out);
    gpio_set_level(PIN_TC_SCK, 0);
    gpio_set_level(PIN_TC_CS, 1);
    gpio_config_t in = {.pin_bit_mask = 1ULL << PIN_TC_SO, .mode = GPIO_MODE_INPUT,
                        .pull_up_en = GPIO_PULLUP_ENABLE};   // no module: 0xFFFF
    gpio_config(&in);
    // core 0, below the comms (10) and the telemetry (4): ~70 µs of bit-bang every 250 ms
    xTaskCreatePinnedToCore(tarefa, "termopar", 2560, NULL, 2, NULL, 0);
}

float termopar_temp(void) { return s_temp; }
const char *termopar_estado(void) { return s_estado; }
