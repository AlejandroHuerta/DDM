#pragma once
// ODrive v3.6 style dual board (STM32F405), from the official v3.5 schematic,
// with one MAX485 per AR49 encoder.

#include <Arduino.h>

// ---- Gate drivers: two DRV8301, shared enable and fault lines ----
#define PIN_EN_GATE   PB12
#define PIN_NFAULT    PD2
#define EN_GATE_PORT  GPIOB
#define EN_GATE_MASK  (1u << 12)
#define PIN_DRV_SCK   PC10
#define PIN_DRV_MISO  PC11
#define PIN_DRV_MOSI  PC12
#define PIN_M0_NCS    PC13
#define PIN_M1_NCS    PC14

// ---- Motor PWM: M0 on TIM1, M1 on TIM8 (AH, AL, BH, BL, CH, CL) ----
#define PINS_M0_PWM   PA8, PB13, PA9, PB14, PA10, PB15
#define PINS_M1_PWM   PC6, PA7, PC7, PB0, PC8, PB1

// ---- Current amplifiers (phases B and C) ----
#define PIN_M0_SO1    PC0   // ADC channel 10
#define PIN_M0_SO2    PC1   // ADC channel 11
#define PIN_M1_SO1    PC3   // ADC channel 13
#define PIN_M1_SO2    PC2   // ADC channel 12

// ---- Encoders ----          RA: USART2            Dec: USART1
#define PIN_RA_TX     PA2   // GPIO3
#define PIN_RA_RX     PA3   // GPIO4
#define PIN_RA_RE     PB4   // M0 A
#define PIN_RA_DE     PB5   // M0 B
#define PIN_DEC_TX    PB6   // M1 A
#define PIN_DEC_RX    PB7   // M1 B
#define PIN_DEC_RE    PC4   // GPIO5
#define PIN_DEC_DE    PC9   // M0 Z

// ---- OnStepX link (UART4) ----
#define PIN_OSX_TX    PA0   // GPIO1
#define PIN_OSX_RX    PA1   // GPIO2
