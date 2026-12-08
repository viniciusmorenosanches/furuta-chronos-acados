// Driver temperature from a type K thermocouple on a MAX6675 module (termopar.c). The MAX6675 is read-only SPI
// (SCK, CS, SO; pins in config.h), read every 250 ms in its own task (it converts in ~220 ms).
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void termopar_init(void);          // sets up the pins and creates the task (core 0, low priority)
// Last temperature [°C], 0.25 °C resolution. NAN if there is no valid reading (termopar_estado says why).
float termopar_temp(void);
const char *termopar_estado(void);  // "ok", "open thermocouple", "no module" or "starting"

#ifdef __cplusplus
}
#endif
