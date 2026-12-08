// Absolute magnetic encoder of the pendulum (I2C): AS5600 (0x36, 12 bits) or MT6701 (0x06, 14 bits),
// detected by its address at boot. Unwrapped angle (multi-turn) and velocity from an observer.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t encoder_init(void);           // ESP_ERR_NOT_FOUND if no known encoder answers
const char *encoder_nome(void);          // "AS5600", "MT6701" or "NENHUM" (none)
bool encoder_ok(void);

// Lists the addresses that answer on the bus (diagnosis). Returns how many it found.
int encoder_scan(uint8_t *enderecos, int max);

// One reading + observer update (call at CTRL_HZ). Returns false if the I2C read fails.
bool encoder_atualiza(float dt);

// Sets the zero: the current angle becomes `angulo` (pendulum still, hanging -> pi).
void encoder_define(float angulo);
// Adds `delta` to the measured angle (corrects the zero without depending on the reading of this instant).
void encoder_desloca(float delta);

float encoder_angulo(void);              // rad, continuous
float encoder_velocidade(void);          // rad/s
