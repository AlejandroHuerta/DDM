#pragma once
// Closed-loop tests with the aligned encoder: hold, track at a constant rate,
// and map the current needed over a full turn. The target is kept in encoder
// units (2^32 per turn), so a slow track is not limited by float resolution.

#include <Arduino.h>
#include <SimpleFOC.h>
#include "AR49.h"
#include "config.h"

class MotionTest {
public:
  MotionTest(BLDCMotor& motor, AR49& encoder) : motor_(motor), enc_(encoder) {}
  // rate in arcsec/s along increasing encoder counts, 0 = hold
  bool startTrack(float rate, float seconds);
  bool startMap(float rate);       // one turn each way, 5 degree bins
  void update();                   // call every loop(), after motor.loopFOC()
  void stop(const char* why);
  bool busy() const { return busy_; }

private:
  bool shaking(uint32_t nowMs);
  bool begin(float rate, float seconds);
  void endLeg();

  BLDCMotor& motor_;
  AR49& enc_;
  bool busy_ = false, map_ = false;
  int leg_ = 0;
  float rate_ = 0, seconds_ = 0;
  uint32_t startPos_ = 0, startUs_ = 0, lastPrintMs_ = 0, badStart_ = 0;
  double elapsed_ = 0;
  float shakeSum_ = 0, shakeMax_ = 0;
  uint32_t shakeN_ = 0, shakeStartMs_ = 0;

  struct Stats {
    uint32_t n; double sum, sq; float worst, iqLo, iqHi;
    void clear() { n = 0; sum = sq = 0; worst = 0; iqLo = 1e9f; iqHi = -1e9f; }
    void add(float e, float iq) {
      n++; sum += e; sq += (double)e * e;
      if (fabsf(e) > fabsf(worst)) worst = e;
      if (iq < iqLo) iqLo = iq;
      if (iq > iqHi) iqHi = iq;
    }
    float mean() const { return n ? sum / n : 0; }
    float rms() const { const double m = mean(); return n ? sqrt(max(0.0, sq / n - m * m)) : 0; }
  } sec_, all_;

  static constexpr int BINS = 72;
  float iq_[2][BINS];
  uint32_t cnt_[2][BINS];
};
