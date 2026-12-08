// Step generator of the DRV8825: continuous velocity by phase accumulator (gptimer), position by counting.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "config.h"

#define PASSOS_POR_RAD ((float)(MOTOR_PASSOS_VOLTA * MICROPASSO) * REDUCAO / 6.28318530718f)

void stepper_init(void);
void stepper_habilita(bool ligado);
bool stepper_habilitado(void);

// Arm velocity in rad/s (positive = theta1 increasing). Saturates at the maximum rate of the generator.
void stepper_velocidade(float rad_s);
// Maximum velocity the generator can reach (rad/s).
float stepper_v_limite(void);

// Steps counted since boot (sign of theta1).
int32_t stepper_passos(void);
