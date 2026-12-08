// Bench test of the pins (pinos.c), called from the terminal.
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void pinos_entradas(void);
void pinos_i2c(void);
const char *pinos_motor(void);   // NULL if it ran, or the reason for refusing

#ifdef __cplusplus
}
#endif
