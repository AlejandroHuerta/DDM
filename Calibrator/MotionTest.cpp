#include "MotionTest.h"
#include "Report.h"

static constexpr float ARCSEC = 1296000.0f;             // per turn
static constexpr double COUNTS_PER_ARCSEC = 4294967296.0 / 1296000.0;
static constexpr float RAD_PER_ARCSEC = 6.28318531f / ARCSEC;
static constexpr float LEAD_ARCSEC = 10 * 3600.0f;      // map: take up friction first

bool MotionTest::begin(float rate, float seconds)
{
  uint32_t pos;
  if (!enc_.readPosition(pos)) return false;
  rate_ = rate;
  seconds_ = seconds;
  startPos_ = pos;
  elapsed_ = 0;
  sec_.clear();
  all_.clear();
  badStart_ = enc_.badReads();
  startUs_ = micros();
  lastPrintMs_ = millis();
  shakeSum_ = shakeMax_ = 0;
  shakeN_ = 0;
  shakeStartMs_ = lastPrintMs_ + 300;   // the start itself is not smooth
  return true;
}

bool MotionTest::startTrack(float rate, float seconds)
{
  if (!begin(rate, seconds)) return false;
  map_ = false;
  enc_.init();
  motor_.linkSensor(&enc_);     // an open-loop spin since the alignment unlinks it
  motor_.controller = MotionControlType::velocity;
  motor_.target = 0;
  motor_.enable();
  if (!motor_.enabled) return false;
  uint32_t pos;                       // enabling takes a moment, start from here
  if (enc_.readPosition(pos)) startPos_ = pos;
  startUs_ = micros();
  return busy_ = true;
}

bool MotionTest::startMap(float rate)
{
  memset(iq_, 0, sizeof iq_);
  memset(cnt_, 0, sizeof cnt_);
  leg_ = 0;
  if (!startTrack(rate, (ARCSEC + LEAD_ARCSEC) / fabsf(rate))) return false;
  map_ = true;
  return true;
}

void MotionTest::stop(const char* why)
{
  if (!busy_) return;
  busy_ = false;
  motor_.disable();
  motor_.target = 0;
  Serial.print(F("Test stopped: "));
  Serial.println(why);
  Report("motion_end").b("ok", false).s("why", why).f("shake", shakeMax_, 3);
  reportDone("T", false);
}

// An unstable loop swings the shaft to and fro, so its speed is far from the
// speed asked for even though the average looks fine.
bool MotionTest::shaking(uint32_t nowMs)
{
  if ((int32_t)(nowMs - shakeStartMs_) < 0) return false;
  const float dir = motor_.sensor_direction == Direction::CW ? 1.0f : -1.0f;
  const float d = motor_.shaft_velocity - dir * RAD_PER_ARCSEC * rate_;
  shakeSum_ += d * d;
  shakeN_++;
  if (nowMs - shakeStartMs_ < SHAKE_WINDOW_MS) return false;
  const float rms = sqrtf(shakeSum_ / shakeN_);
  shakeMax_ = max(shakeMax_, rms);
  shakeSum_ = 0;
  shakeN_ = 0;
  shakeStartMs_ = nowMs;
  return rms > SHAKE_VELOCITY;
}

void MotionTest::endLeg()
{
  if (map_ && leg_ == 0) {
    leg_ = 1;
    if (!begin(-rate_, seconds_)) stop("encoder read failed");
    return;
  }
  busy_ = false;
  motor_.disable();
  motor_.target = 0;
  if (map_) {
    for (int k = 0; k < BINS; k++) {
      Report("map").f("deg", (k + 0.5f) * 360.0f / BINS, 1)
        .f("up", cnt_[0][k] ? iq_[0][k] / cnt_[0][k] : NAN, 3)
        .f("down", cnt_[1][k] ? iq_[1][k] / cnt_[1][k] : NAN, 3);
    }
  }
  Report("motion_end").b("ok", true).s("why", "")
    .f("rms", all_.rms(), 3).f("mean", all_.mean(), 3).f("worst", all_.worst, 2)
    .f("iq_lo", all_.iqLo, 2).f("iq_hi", all_.iqHi, 2).f("shake", shakeMax_, 3)
    .u("bad", enc_.badReads() - badStart_);
  Serial.print(F("Test done, motor off. rms ")); Serial.print(all_.rms(), 2);
  Serial.print(F(" arcsec, worst ")); Serial.println(all_.worst, 2);
  reportDone("T", true);
}

void MotionTest::update()
{
  if (!busy_) return;
  if (!motor_.enabled) { stop("motor switched off"); return; }

  const uint32_t now = micros();
  elapsed_ += (uint32_t)(now - startUs_) * 1e-6;
  startUs_ = now;
  if (elapsed_ >= seconds_) { endLeg(); return; }

  const uint32_t target = startPos_ + (uint32_t)(int64_t)(elapsed_ * rate_ * COUNTS_PER_ARCSEC);
  const uint32_t pos = enc_.lastPosition();     // read by motor.loopFOC()
  const float err = (float)(int32_t)(pos - target) / (float)COUNTS_PER_ARCSEC;
  if (enc_.badReads() - badStart_ > 100) { stop("too many bad encoder readings"); return; }
  if (shaking(millis())) { stop("the motor was vibrating"); return; }
  if (fabsf(err) > 2 * 3600.0f) { stop("strayed more than 2 degrees"); return; }

  const float dir = motor_.sensor_direction == Direction::CW ? 1.0f : -1.0f;
  const float v = dir * RAD_PER_ARCSEC * (rate_ - motor_.P_angle.P * err);
  motor_.target = _constrain(v, -TEST_VELOCITY_MAX, TEST_VELOCITY_MAX);

  const float iq = motor_.current.q;
  if (elapsed_ > 1.0) { sec_.add(err, iq); all_.add(err, iq); }
  if (map_ && fabs(elapsed_ * rate_) > LEAD_ARCSEC) {
    const int k = (int)(((uint64_t)pos * BINS) >> 32);
    iq_[leg_][k] += iq;
    cnt_[leg_][k]++;
  }

  const uint32_t ms = millis();
  if (ms - lastPrintMs_ >= 1000) {
    lastPrintMs_ = ms;
    if (sec_.n) {
      Report("motion").f("s", elapsed_, 1).f("of", seconds_, 0).i("leg", leg_)
        .f("rms", sec_.rms(), 3).f("mean", sec_.mean(), 3).f("worst", sec_.worst, 2)
        .f("iq_lo", sec_.iqLo, 2).f("iq_hi", sec_.iqHi, 2)
        .f("deg", pos * (360.0 / 4294967296.0), 3);
    }
    sec_.clear();
  }
}
