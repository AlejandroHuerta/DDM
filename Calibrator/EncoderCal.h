#pragma once
// Non-blocking AR49 single-turn auto-calibration, AN102 "ST Auto-Calibration
// without Accuracy Correction" (Figure 12):
//   unlock page 9 -> spin at constant speed -> 0x04 = 02h -> poll 0x28
//   -> 0x04 = 00h, retry up to 10x.
// The motor is driven open loop by SimpleFOC; the encoder is used only to
// check that the rotor really turns at the commanded speed and direction.

#include <Arduino.h>
#include <SimpleFOC.h>
#include "AR49.h"

class EncoderCal {
public:
  EncoderCal(BLDCMotor& motor, AR49& encoder, Print& out);

  void startCalibration();   // full procedure
  void startSpinTest();      // spin and report speed/ripple only, until stop()
  void stop();               // abort and spin down
  void update();             // call every loop()
  bool busy() const { return state_ != State::Idle; }

  float rpm = 0;             // calibration speed
  int8_t countDir = +1;      // required encoder counting direction
  int8_t motorDir = +1;      // sign of the open-loop target that gives countDir

private:
  enum class State : uint8_t {
    Idle, Prepare, SpinUp, Settle, StartAttempt, Poll, ClearAttempt, Pause, SpinDown,
  };
  enum class Result : uint8_t { None, Success, Failed, Aborted };

  void goTo(State s);
  void finish(Result r, const __FlashStringHelper* why = nullptr);
  void sampleSpeed();
  void rampTarget(float goal);
  float radPerSec(float rpmValue) const { return rpmValue * _2PI / 60.0f; }
  void printReport();

  BLDCMotor& motor_;
  AR49& enc_;
  Print& out_;

  State state_ = State::Idle;
  Result result_ = Result::None;
  bool spinTest_ = false;
  uint32_t stateStartMs_ = 0;
  uint32_t lastActionMs_ = 0;
  uint32_t lastRampUs_ = 0;
  uint8_t attempt_ = 0;
  uint8_t commFails_ = 0;
  bool reversedOnce_ = false;

  // speed measurement (encoder sampled every SAMPLE_MS)
  static constexpr uint32_t SAMPLE_MS = 10;
  uint32_t lastSampleMs_ = 0;
  uint32_t lastSampleUs_ = 0;
  uint32_t lastPos_ = 0;
  bool havePos_ = false;
  // running stats over the current window, in rpm
  float winSum_ = 0, winSumSq_ = 0, winMin_ = 1e9f, winMax_ = -1e9f;
  uint32_t winN_ = 0, winFlagged_ = 0;
  uint32_t lastPrintMs_ = 0;
  void resetWindow() { winSum_ = winSumSq_ = 0; winMin_ = 1e9f; winMax_ = -1e9f; winN_ = winFlagged_ = 0; }
  float winMean() const { return winN_ ? winSum_ / winN_ : 0; }
  float winRipplePct() const;
  void printSpeed();
};
