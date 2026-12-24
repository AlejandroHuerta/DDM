#pragma once
// One motor, its encoder and the path it is following.
//
// The angle is the encoder's, in radians, counted continuously from power-up
// (0 to 2 pi on the first turn). OnStepX sends where the axis should be every
// 100 ms; the axis follows at that rate in between.

#include <Arduino.h>
#include <SimpleFOC.h>
#include "Ar49.h"
#include "Power.h"
#include "mount_axes.h"

class Axis {
public:
  Axis(const char* name, uint8_t slot, BLDCMotor& motor, BLDCDriver6PWM& driver, Ar49& encoder,
       ShuntSense& sense, PowerStage& stage, const MountAxis* data, Print& log)
    : name_(name), slot_(slot), motor_(motor), driver_(driver), encoder_(encoder), sense_(sense),
      stage_(stage), data_(data), log_(log) {}

  bool setup();                    // after driver.init() and encoder.begin()
  void calibrate(float amps, Stream& usb);  // MC: blocks for about a minute
  bool calibrated() const { return source_ != nullptr; }
  void command(double radians);    // MS: be here now
  void allow(bool on);             // ME1 / ME0
  void disengage(const char* why, bool latch = true);
  void update();                   // every loop()
  double angle() const;            // MG
  bool engaged() const { return motor_.enabled; }
  void printStatus(Print& out) const;

private:
  void engage(double target);
  void apply(int direction, float zero);
  bool start();                    // SimpleFOC init with a known direction and zero

  // Align.cpp
  struct Sweep;
  void holdField(float amps, float theta);
  bool mustStop(float amps, Stream& usb);
  bool holdCurrent(float from, float to, uint32_t ms, float theta, Stream& usb);
  bool sweep(float amps, float& theta, int dir, int sensorDir, Sweep& r, Stream& usb);
  bool align(float amps, int& dir, float& zero, Stream& usb);

  const char* name_;
  const uint8_t slot_;
  BLDCMotor& motor_;
  BLDCDriver6PWM& driver_;
  Ar49& encoder_;
  ShuntSense& sense_;
  PowerStage& stage_;
  const MountAxis* data_;
  Print& log_;

  bool initialised_ = false;       // motor and driver set up
  bool ready_ = false;             // calibrated too, so it may engage
  const char* source_ = nullptr;   // where direction and zero came from
  bool blocked_ = false;           // by a guard or ME0, until ME1
  const char* lastWhy_ = "never engaged";

  double cmd_ = 0;                 // last commanded angle
  float cmdRate_ = 0;              // its rate, from the last two commands
  uint32_t cmdUs_ = 0;
  bool haveCmd_ = false;
  double ref_ = 0;                 // planned position
  float refV_ = 0;                 // planned speed
  uint32_t lastUs_ = 0;
  uint32_t lastNoteMs_ = 0;

  float shakeSum_ = 0;
  uint32_t shakeN_ = 0, shakeStartMs_ = 0, voltsSinceMs_ = 0;
};
