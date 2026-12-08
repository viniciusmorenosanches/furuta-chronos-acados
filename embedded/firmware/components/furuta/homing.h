// Search for the end stops: goes to the negative one, then to the positive one, and stops in the middle (theta1 = 0).
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum { HOM_ANDANDO, HOM_OK, HOM_ERRO } hom_status_t;

typedef struct {
    float v_alvo;      // rad/s requested for the ramp
    bool imediato;     // true: apply v_alvo without ramp (stop at the switch)
} hom_saida_t;

void homing_inicia(int32_t passos);
hom_status_t homing_passo(int32_t passos, bool fim_neg, bool fim_pos, float v, hom_saida_t *saida);

int32_t homing_centro(void);             // steps at the middle of the travel
float homing_meio_curso(void);           // rad, half of the travel between the switches
const char *homing_erro(void);
