#pragma once
// DRV8301 gate driver settings, phase current measurement and the over-current
// shutoff for the MKS ODrive Mini.
//
// Shunts (0.5 mOhm) sit under the low-side FETs of phases B and C; phase A is
// -(B + C). The DRV8301 amplifies them 80x around AVCC/2, so 40 mV per amp.
// The ADC samples once per PWM period while the low sides conduct. The ADC's
// analog watchdog compares every sample with the trip window in hardware, and
// its interrupt turns the gates off, whatever loop() is doing.

#include <Arduino.h>
#include <SimpleFOC.h>
#include <SPI.h>
#include "mks_odrive_mini.h"
#include "config.h"

// SimpleFOC treats a phase that reads exactly 0 as "not fitted", so always
// hand it all three.
class ShuntSense : public LowsideCurrentSense {
public:
  using LowsideCurrentSense::LowsideCurrentSense;
  PhaseCurrent_s getPhaseCurrents() override {
    PhaseCurrent_s i = LowsideCurrentSense::getPhaseCurrents();
    i.a = -(i.b + i.c);
    return i;
  }
};

class PowerStage {
public:
  PowerStage();
  bool begin(BLDCDriver6PWM& driver, Print& out);  // after driver.init()
  bool arm();        // gates are on: configure DRV8301, zero the amps, start the trip
  void disarm();     // before switching the gates off
  void clearTrip();  // before switching the gates on
  bool tripped() const { return tripped_; }
  bool selfTest();   // gates on, no drive: prove the trip really cuts the gates
  void printStatus();
  bool nextSample(PhaseCurrent_s& i);  // wait for the next PWM period's sample
  float busVolts();
  float zeroErrorB() const { return biasB_; }
  float zeroErrorC() const { return biasC_; }
  float noiseAmps() const;
  void onWatchdog(); // interrupt

  ShuntSense sense;
  float tripAmps = TRIP_MIN;   // used by the next arm()

private:
  uint16_t spi(uint16_t word);
  uint16_t readReg(uint8_t addr);
  bool writeReg(uint8_t addr, uint16_t value);
  bool setWindow(int lo, int hi);
  float averageVolts(int pin, float& peakToPeak);

  SPIClass spi_;
  Print* out_ = nullptr;
  ADC_HandleTypeDef* adc_ = nullptr;
  float noiseB_ = 0, noiseC_ = 0;
  float biasB_ = 0, biasC_ = 0;   // zero error the shorted-input zeroing misses [A]
  uint32_t watchCycles_ = 0;
  volatile bool tripped_ = false;
  volatile uint32_t tripCycles_ = 0;
};

// Every way of enabling the motor (calibration, alignment, "ME") goes through
// here, so nothing can drive it without current sensing and the trip.
class GuardedMotor : public BLDCMotor {
public:
  GuardedMotor(int pp, PowerStage& stage) : BLDCMotor(pp), stage_(stage) {}
  void enable() override;
  void disable() override;
private:
  PowerStage& stage_;
};
