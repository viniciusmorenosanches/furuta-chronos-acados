// Pins and parameters of the firmware. Everything that depends on the hardware is here.
#pragma once

#include "driver/gpio.h"

// ---------------------------------------------------------------- pins (ESP32-S3)
// PROVISIONAL: the new board had not been assembled yet; replace with the final pins. Avoid on the S3: 19/20 (native
// USB, the BTP link), 0/3/45/46 (strapping), 26-32 (flash) and 33-37 (octal PSRAM of the R8 modules).
// On the classic ESP32 they were: STEP 25, DIR 26, EN 27, FLT 34, M0 32, M1 33, M2 13, END STOPS 18/19, SDA 21, SCL 22.
#define PIN_STEP     GPIO_NUM_4
#define PIN_DIR      GPIO_NUM_5
#define PIN_EN       GPIO_NUM_6    // DRV8825 nENABLE: 0 = driver on
#define PIN_FLT      GPIO_NUM_7    // DRV8825 nFAULT: 0 = fault (open drain, internal pull-up on)
#define PIN_M0       GPIO_NUM_15
#define PIN_M1       GPIO_NUM_16
#define PIN_M2       GPIO_NUM_17
#define PIN_FIM_NEG  GPIO_NUM_10   // end stop on the theta1 < 0 side
#define PIN_FIM_POS  GPIO_NUM_11   // end stop on the theta1 > 0 side
#define PIN_SDA      GPIO_NUM_8
#define PIN_SCL      GPIO_NUM_9
// driver thermocouple (MAX6675 module: read-only SPI, bit-bang in termopar.c). VCC 3.3 V.
#define PIN_TC_SCK   GPIO_NUM_12
#define PIN_TC_CS    GPIO_NUM_13
#define PIN_TC_SO    GPIO_NUM_14
// SLP = RST = 3.3 V (always awake).

// ---------------------------------------------------------------- motor
#define MOTOR_PASSOS_VOLTA 200      // whole steps per revolution
#define MICROPASSO         16       // 1, 2, 4, 8, 16 or 32 (pins M0..M2)
#define REDUCAO            1.0f     // motor revolutions per arm revolution
#define DIR_SINAL          1        // -1 inverts the positive direction of theta1
#define PASSO_ISR_HZ       40000    // rate of the step generator (max. PASSO_ISR_HZ/2 steps/s)
#define V_MAX              25.0f    // rad/s, saturation of the arm velocity
#define A_MAX              300.0f   // rad/s², saturation of the commanded acceleration and braking at the limits

// ---------------------------------------------------------------- end stops
#define FIM_NIVEL_ATIVO    1        // released = 0, pressed = 1 (a loose wire reads 1 = triggered: safe)
#define FIM_PULL_UP        1        // internal pull-up on both pins
#define FIM_DEBOUNCE_MS    3
#define FIM_MARGEM_RAD     0.15f    // software limit = half travel - margin
#define HOMING_V           1.5f     // rad/s
#define HOMING_A           10.0f    // rad/s²
#define HOMING_CURSO_MAX   7.0f     // rad: gives up if it does not find the switch within this travel
#define LIM_SEM_HOMING_RAD 0.5f     // software limit when the origin is set without homing (furuta -origem)

// ---------------------------------------------------------------- encoder
#define ENC_SINAL          1        // -1 inverts the direction of theta2
#define ENC_I2C_HZ         100000   // 400 kHz times out with the internal pull-ups only
#define ENC_BANDA_VEL_HZ   40.0f    // bandwidth of the theta2 velocity observer (20 Hz spoiled the swing-up)
#define ENC_ERROS_MAX      20       // consecutive I2C reads with error before entering the fault state

// ---------------------------------------------------------------- inner loop
#define CTRL_HZ            1000
#define WATCHDOG_MS        200      // no new acceleration for this long: brakes to a stop
#define DESLIGA_OCIOSO_MS  10000    // stopped in READY for this long: switches the driver off and goes back to IDLE
#define USA_PINO_FALHA     1        // 0 ignores nFAULT (pin not connected)
#define FLT_FILTRO         3        // 1 ms readings at 0 (balance) before reporting DRV8825_FAULT: filters the motor noise
