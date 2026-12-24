#pragma once
// Both DRV8301 gate drivers, phase currents and the over-current shutoff.
//
// The 0.5 mOhm shunts sit under the low-side FETs of phases B and C. M0 is
// sampled by ADC1 and M1 by ADC2, both triggered by TIM1 at the middle of the
// low-side on-time; TIM8 runs in step with TIM1. Each ADC's analog watchdog
// turns both gate drivers off in hardware time, whatever loop() is doing.
//
// EN_GATE and nFAULT are shared, so arming and tripping are for the whole
// board. A single axis is switched off through its own PWM outputs.

#include <Arduino.h>
#include <SimpleFOC.h>
#include <SPI.h>
#include "pins.h"
#include "config.h"

class ShuntSense : public CurrentSense {
public:
  ShuntSense(ADC_TypeDef* adc, uint32_t pinB, uint32_t pinC, uint32_t chB, uint32_t chC, uint32_t nCS)
    : adc(adc), nCS(nCS), pinB_(pinB), pinC_(pinC), chB_(chB), chC_(chC) {}

  bool begin(ADC_HandleTypeDef* handle);
  int init() override { initialized = true; return 1; }
  int driverAlign(float, bool) override { return 1; }  // known from the schematic
  PhaseCurrent_s getPhaseCurrents() override;
  float voltsB() const;
  float voltsC() const;

  ADC_TypeDef* const adc;
  const uint32_t nCS;
  ADC_HandleTypeDef* handle = nullptr;
  float tripAmps = TRIP_MIN;

private:
  uint32_t pinB_, pinC_, chB_, chC_;
};

class PowerStage {
public:
  PowerStage();
  // After both driver.init() calls. Sets up the ADCs and puts TIM8 in step.
  bool begin(BLDCDriver6PWM& m0, BLDCDriver6PWM& m1, Print& out);
  // Proves the shutoff, sets up both DRV8301 and zeroes the current sensors.
  // Leaves EN_GATE high with all PWM outputs off.
  bool arm(Print& out);
  void shutDown();            // EN_GATE low; arm() again before driving
  bool armed() const { return armed_; }
  bool tripped() const { return tripped_; }
  void trip();                // also the watchdog interrupt

  ShuntSense m0, m1;

private:
  uint16_t spi(uint32_t nCS, uint16_t word);
  bool writeReg(uint32_t nCS, uint8_t addr, uint16_t value);
  void syncTimers();
  bool checkTiming(Print& out);
  bool setWindow(ShuntSense& s, int lo, int hi);
  bool selfTest(ShuntSense& s, Print& out);
  bool zero(ShuntSense& s, const char* name, Print& out);
  float average(const ShuntSense& s, bool phaseB, float& peakToPeak);
  void gatesOn();

  SPIClass spi_;
  BLDCDriver6PWM* drv0_ = nullptr;
  BLDCDriver6PWM* drv1_ = nullptr;
  bool ready_ = false;
  bool armed_ = false;
  volatile bool tripped_ = false;
};
