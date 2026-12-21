#include "EncoderCal.h"
#include "config.h"
#include "Report.h"

using namespace ar49;

EncoderCal::EncoderCal(BLDCMotor& motor, AR49& encoder, Print& out)
  : motor_(motor), enc_(encoder), out_(out)
{
  rpm = CAL_RPM;
  countDir = CAL_COUNT_DIR;
}

void EncoderCal::goTo(State s)
{
  state_ = s;
  stateStartMs_ = millis();
  lastActionMs_ = 0;
}

void EncoderCal::startCalibration()
{
  if (busy()) { out_.println(F("Busy. Send CA to abort first.")); return; }
  spinTest_ = false;
  attempt_ = 0;
  commFails_ = 0;
  reversedOnce_ = false;
  result_ = Result::None;
  out_.print(F("Encoder calibration: no accuracy correction, "));
  out_.print(rpm, 0);
  out_.println(F(" rpm"));
  goTo(State::Prepare);
}

void EncoderCal::startSpinTest()
{
  if (busy()) { out_.println(F("Busy. Send CA to abort first.")); return; }
  spinTest_ = true;
  reversedOnce_ = true;  // just report, never auto-reverse in a spin test
  result_ = Result::None;
  out_.print(F("Spin test at "));
  out_.print(rpm, 0);
  out_.println(F(" rpm. Send CA to stop."));
  goTo(State::Prepare);
}

void EncoderCal::stop()
{
  if (!busy()) return;
  if (state_ == State::Poll || state_ == State::StartAttempt || state_ == State::ClearAttempt
      || state_ == State::Pause) {
    enc_.memWrite(REG_AUTOCAL, 0x00);
  }
  finish(Result::Aborted, F("Aborted."));
}

void EncoderCal::finish(Result r, const __FlashStringHelper* why)
{
  result_ = r;
  if (why) out_.println(why);
  if (motor_.enabled) goTo(State::SpinDown);
  else { goTo(State::Idle); printReport(); }
}

static bool rampReached(float target, float goal) { return fabsf(target - goal) < 1e-4f; }

void EncoderCal::rampTarget(float goal)
{
  const uint32_t now = micros();
  float dt = (now - lastRampUs_) * 1e-6f;
  lastRampUs_ = now;
  if (dt > 0.1f) dt = 0.1f;
  const float step = radPerSec(CAL_ACCEL_RPM_S) * dt;
  const float t = motor_.target;
  if (fabsf(goal - t) <= step) motor_.target = goal;
  else motor_.target = t + (goal > t ? step : -step);
}

float EncoderCal::winRipplePct() const
{
  if (winN_ < 2) return 0;
  const float m = winMean();
  const float var = winSumSq_ / winN_ - m * m;
  return m != 0 ? 100.0f * sqrtf(var > 0 ? var : 0) / fabsf(m) : 0;
}

void EncoderCal::sampleSpeed()
{
  const uint32_t nowMs = millis();
  if (nowMs - lastSampleMs_ < SAMPLE_MS) return;
  lastSampleMs_ = nowMs;
  uint32_t pos;
  uint8_t sf = 0;
  if (!enc_.readPosition(pos, &sf, true)) return;
  if (sf & SF_EA0) winFlagged_++;
  const uint32_t nowUs = micros();
  if (havePos_) {
    const int32_t d = (int32_t)(pos - lastPos_);  // wraps correctly across zero
    const float dtS = (nowUs - lastSampleUs_) * 1e-6f;
    if (dtS > 0) {
      const float r = (float)d / 4294967296.0f / dtS * 60.0f;
      winSum_ += r; winSumSq_ += r * r; winN_++;
      if (r < winMin_) winMin_ = r;
      if (r > winMax_) winMax_ = r;
    }
  }
  lastPos_ = pos;
  lastSampleUs_ = nowUs;
  havePos_ = true;
}

void EncoderCal::printSpeed()
{
  if (winN_ == 0) { out_.println(F("  no encoder readings")); return; }
  out_.print(F("  measured "));
  out_.print(winMean(), 1);
  out_.print(F(" rpm, ripple "));
  out_.print(winRipplePct(), 2);
  out_.print(F("% (min "));
  out_.print(winMin_, 1);
  out_.print(F(", max "));
  out_.print(winMax_, 1);
  out_.print(F("), encoder error flag on "));
  out_.print(winFlagged_); out_.print('/'); out_.print(winN_);
  out_.println(F(" readings"));
  Report("spin").f("rpm", winMean(), 2).f("ripple", winRipplePct(), 2)
    .f("min", winMin_, 1).f("max", winMax_, 1).u("flagged", winFlagged_).u("n", winN_);
}

void EncoderCal::update()
{
  const uint32_t now = millis();
  const uint32_t inState = now - stateStartMs_;

  if (motor_.enabled && state_ != State::Idle && state_ != State::Prepare) sampleSpeed();

  switch (state_) {
  case State::Idle:
    break;

  case State::Prepare: {
    // Motor is off here, so the blocking 18 ms page switch is harmless.
    motor_.disable();
    motor_.sensor = nullptr;  // pure open loop; we read the encoder ourselves
    motor_.controller = MotionControlType::velocity_openloop;
    motor_.target = 0;
    if (!spinTest_) {
      if (!enc_.setPage(PAGE_SYSTEM)
          || !enc_.memWrite(REG_UNLOCK, UNLOCK_KEY)
          || !enc_.memWrite(REG_AUTOCAL, 0x00)) {
        finish(Result::Failed, F("Encoder did not accept page 9 / unlock. Check RS-485 (E command)."));
        enc_.printStats(out_);
        return;
      }
    }
    motor_.enable();
    if (!motor_.enabled) { finish(Result::Failed, F("The motor could not be switched on.")); return; }
    lastRampUs_ = micros();
    havePos_ = false;
    goTo(State::SpinUp);
    break;
  }

  case State::SpinUp: {
    const float goal = motorDir * radPerSec(rpm);
    rampTarget(goal);
    if (rampReached(motor_.target, goal)) {
      resetWindow();
      lastPrintMs_ = now;
      goTo(State::Settle);
    }
    break;
  }

  case State::Settle:
    if (spinTest_) {
      if (now - lastPrintMs_ >= 1000) { printSpeed(); resetWindow(); lastPrintMs_ = now; }
      if (inState > SPIN_TEST_MAX_S * 1000UL) finish(Result::Success, F("Spin test time is up."));
      break;
    }
    if (inState < CAL_SETTLE_MS) break;
    printSpeed();
    {
      const float m = winMean();
      const bool rightWay = (m > 0) == (countDir > 0);
      if (fabsf(fabsf(m) - rpm) > CAL_SPEED_TOL * rpm) {
        finish(Result::Failed, F("Measured speed does not match the command: the rotor is slipping or "
                                 "stalled. Raise the current (IA<amps>) or lower the speed (CR<rpm>)."));
        return;
      }
      if (!rightWay) {
        if (reversedOnce_) { finish(Result::Failed, F("Direction check failed twice.")); return; }
        reversedOnce_ = true;
        motorDir = -motorDir;
        out_.println(F("Encoder counts the wrong way for calibration; reversing the motor."));
        goTo(State::SpinUp);
        return;
      }
    }
    resetWindow();
    lastPrintMs_ = now;
    goTo(State::StartAttempt);
    break;

  case State::StartAttempt:
    if (enc_.memWrite(REG_AUTOCAL, AUTOCAL_NOACC)) {
      attempt_++;
      out_.print(F("Attempt "));
      out_.print(attempt_);
      out_.print('/');
      out_.println(CAL_MAX_ATTEMPTS);
      Report("cal_attempt").i("n", attempt_).i("of", CAL_MAX_ATTEMPTS);
      goTo(State::Poll);
    } else if (++commFails_ > 20) {
      finish(Result::Failed, F("Lost RS-485 while starting calibration."));
    }
    break;

  case State::Poll: {
    if (now - lastPrintMs_ >= 1000) { printSpeed(); resetWindow(); lastPrintMs_ = now; }
    if (now - lastActionMs_ < 20) break;
    lastActionMs_ = now;
    uint8_t st;
    if (!enc_.memRead(REG_CAL_STATUS, st)) {
      if (++commFails_ > 50) finish(Result::Failed, F("Lost RS-485 while polling calibration status."));
      break;
    }
    if (st & CAL_ERROR) {
      out_.print(F("  encoder reports calibration error, 0x28=0x"));
      out_.println(st, HEX);
      result_ = Result::Failed;
      goTo(State::ClearAttempt);
    } else if (st & CAL_DONE) {
      out_.print(F("  calibration done after "));
      out_.print(inState);
      out_.println(F(" ms"));
      result_ = Result::Success;
      goTo(State::ClearAttempt);
    } else if (inState > CAL_ATTEMPT_TIMEOUT_MS) {
      out_.println(F("  timed out waiting for the encoder"));
      result_ = Result::Failed;
      goTo(State::ClearAttempt);
    }
    break;
  }

  case State::ClearAttempt:
    if (!enc_.memWrite(REG_AUTOCAL, 0x00)) {
      if (++commFails_ > 20) finish(Result::Failed, F("Could not clear the calibration register."));
      break;
    }
    if (result_ == Result::Success) {
      goTo(State::SpinDown);
    } else if (attempt_ < CAL_MAX_ATTEMPTS) {
      goTo(State::Pause);
    } else {
      out_.println(F("Out of attempts. AN102: check codewheel and module assembly."));
      goTo(State::SpinDown);
    }
    break;

  case State::Pause:
    if (inState >= 200) goTo(State::StartAttempt);
    break;

  case State::SpinDown:
    rampTarget(0);
    if (rampReached(motor_.target, 0)) {
      motor_.disable();
      goTo(State::Idle);
      printReport();
    }
    break;
  }
}

void EncoderCal::printReport()
{
  if (spinTest_) { out_.println(F("Spin test stopped.")); reportDone("CT", result_ != Result::Failed); return; }
  uint8_t s28 = 0, s29 = 0, e22 = 0, e23 = 0;
  const bool ok = enc_.memRead(REG_CAL_STATUS, s28) && enc_.memRead(REG_CAL_DETAIL, s29)
               && enc_.memRead(REG_ERR0, e22) && enc_.memRead(REG_ERR1, e23);
  out_.println(F("---- calibration report ----"));
  out_.print(F("result: "));
  switch (result_) {
    case Result::Success: out_.println(F("SUCCESS")); break;
    case Result::Failed:  out_.println(F("FAILED")); break;
    case Result::Aborted: out_.println(F("aborted")); break;
    default:              out_.println(F("-")); break;
  }
  out_.print(F("attempts: ")); out_.println(attempt_);
  out_.print(F("motor direction sign: ")); out_.println(motorDir);
  if (ok) {
    out_.print(F("0x28 status=0x")); out_.print(s28, HEX);
    out_.print(F("  0x29 detail=0x")); out_.print(s29, HEX);
    out_.print(F("  0x22 err=0x")); out_.print(e22, HEX);
    out_.print(F("  0x23 err=0x")); out_.println(e23, HEX);
    if (e22 & 0x10) out_.println(F("  TempErr"));
    if (e22 & 0x08) out_.println(F("  MemoryErr"));
    if (e22 & 0x04) out_.println(F("  ConfigCodeErr"));
    if (e22 & 0x02) out_.println(F("  STErr"));
    if (e22 & 0x01) out_.println(F("  MLSErr"));
    if (e23 & 0x02) out_.println(F("  LisErr (IncErr)"));
    if (e23 & 0x01) out_.println(F("  LedErr"));
  } else {
    out_.println(F("could not read status registers"));
  }
  enc_.printStats(out_);
  Report("cal").b("success", result_ == Result::Success).i("attempts", attempt_).i("motor_dir", motorDir)
    .b("regs_ok", ok).i("r28", s28).i("r29", s29).i("r22", e22).i("r23", e23);
  reportDone("CS", result_ == Result::Success);
  if (result_ == Result::Success) {
    out_.println(F("Next: F runs SimpleFOC alignment with the calibrated encoder."));
  }
}
