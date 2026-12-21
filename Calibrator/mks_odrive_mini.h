#pragma once
// MKS ODrive Mini (ODrive v3.6 clone, STM32F405RGT6, DRV8301, single axis).
// Pin names taken from "MKS ODRIVE MINI V1.0 Schematic.pdf".

#include <Arduino.h>

// ---- Motor 0 gate driver (TIM1, 6-PWM into the DRV8301) ----
#define PIN_M0_AH   PA8
#define PIN_M0_BH   PA9
#define PIN_M0_CH   PA10
#define PIN_M0_AL   PB13
#define PIN_M0_BL   PB14
#define PIN_M0_CL   PB15
#define PIN_EN_GATE PB12   // DRV8301 EN_GATE
#define PIN_NFAULT  PD2    // DRV8301 nFAULT, open drain, low = fault
#define PIN_EN_GATE_PORT GPIOB     // same pin, for the over-current interrupt
#define PIN_EN_GATE_MASK (1u << 12)
#define PIN_DRV_NCS PC13   // DRV8301 SPI chip select
#define PIN_DRV_SCK  PC10  // SPI3
#define PIN_DRV_MISO PC11
#define PIN_DRV_MOSI PC12
#define PIN_M0_SO1  PC0    // DRV8301 current amp 1: phase B low-side shunt
#define PIN_VBUS    PA6    // supply voltage through 18k / 1k
#define PIN_M0_SO2  PC1    // DRV8301 current amp 2: phase C low-side shunt

// ---- AR49 over RS-485 (external half-duplex transceiver) ----
// USART2 on the GPIO3/GPIO4 header pins, transceiver direction on the
// M0 encoder header (ENC_A / ENC_B).
#define PIN_RS485_TX PA2   // GPIO3 -> transceiver DI
#define PIN_RS485_RX PA3   // GPIO4 <- transceiver RO
#define PIN_RS485_RE PB4   // M0_ENC_A -> transceiver /RE
#define PIN_RS485_DE PB5   // M0_ENC_B -> transceiver DE
// /RE and DE as one port + bit mask, so both switch in one register write.
#define RS485_DIR_PORT    GPIOB
#define RS485_DIR_MASK    ((1u << 4) | (1u << 5))
#define RS485_USART       USART2
#define RS485_USART_IRQn  USART2_IRQn
