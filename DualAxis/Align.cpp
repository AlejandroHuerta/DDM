// Finds an axis's sensor direction and zero electrical angle, so the motor
// wires may be on the outputs in any order. The method is the calibrator's "F":
// drive the field round one mechanical turn each way and average, so cogging
// averages out over the turn and friction lag cancels between directions.
#include "Axis.h"
#include "config.h"
#include "pins.h"
#include "CalStore.h"

struct Axis::Sweep {
  float travel;      // rotor travel [rad]
  float c, s;        // sums of cos / sin of the electrical offset
  uint32_t n;        // samples
};

// One step of current control with the field at rotor electrical angle theta.
void Axis::holdField(float amps, float theta)
{
  const float el = _normalizeAngle(_3PI_2 + theta);
  const DQCurrent_s i = sense_.getFOCCurrents(el);
  motor_.current.q = motor_.LPF_current_q(i.q);
  motor_.current.d = motor_.LPF_current_d(i.d);
  motor_.voltage.q = motor_.PID_current_q(amps - motor_.current.q);
  motor_.voltage.d = motor_.PID_current_d(-motor_.current.d);
  motor_.setPhaseVoltage(motor_.voltage.q, motor_.voltage.d, el);
}

// Says why and returns true if driving has to stop now.
bool Axis::mustStop(float amps, Stream& usb)
{
  if (stage_.tripped()) { usb.println(F("Over-current shutoff.")); return true; }
  if (digitalRead(PIN_NFAULT) == LOW) {
    delay(1);
    if (digitalRead(PIN_NFAULT) == LOW) { usb.println(F("A DRV8301 reports a fault.")); return true; }
  }
  while (usb.available()) {
    const int c = usb.read();
    if (c != '\r' && c != '\n') { usb.println(F("Stopped from USB.")); return true; }
  }
  if (!encoder_.fresh()) { usb.println(F("Encoder stopped answering.")); return true; }
  // At (nearly) standstill the loop never needs much voltage. If it does, the
  // current is not being measured: open wire or dead sensor.
  const float v = sqrtf(motor_.voltage.q * motor_.voltage.q + motor_.voltage.d * motor_.voltage.d);
  if (v > STANDSTILL_VOLTAGE(amps) || (v > 0.5f && fabsf(motor_.current.q) < 0.3f)) {
    motor_.setPhaseVoltage(0, 0, 0);
    usb.print(F("Needed too much voltage (")); usb.print(v, 2);
    usb.print(F(" V) for ")); usb.print(motor_.current.q, 2);
    usb.println(F(" A. Is the motor connected?"));
    return true;
  }
  return false;
}

// Ramp the current with the field standing still.
bool Axis::holdCurrent(float from, float to, uint32_t ms, float theta, Stream& usb)
{
  const uint32_t t0 = millis();
  uint32_t t;
  while ((t = millis() - t0) < ms) {
    const float amps = from + (to - from) * t / ms;
    holdField(amps, theta);
    if (mustStop(amps, usb)) return false;
    delayMicroseconds(50);
  }
  return true;
}

// One electrical turn to take up the friction lag, then one mechanical turn.
// sensorDir 0 only measures how far the rotor went.
bool Axis::sweep(float amps, float& theta, int dir, int sensorDir, Sweep& r, Stream& usb)
{
  const float rate = _2PI * ALIGN_ELEC_HZ;
  const float lead = _2PI, length = _2PI * motor_.pole_pairs;
  const float start = theta;
  uint32_t last = micros(), lastSample = last;
  bool have = false;
  uint32_t prev = 0;
  r = Sweep{0, 0, 0, 0};
  for (;;) {
    const uint32_t now = micros();
    theta += dir * rate * (now - last) * 1e-6f;
    last = now;
    const float done = fabsf(theta - start);
    if (done >= lead + length) return true;
    holdField(amps, theta);
    if (now - lastSample < 2000) continue;
    lastSample = now;
    if (mustStop(amps, usb)) return false;
    if (done < lead) continue;
    const uint32_t pos = (uint32_t)encoder_.position();
    if (have) r.travel += (float)(int32_t)(pos - prev) * (_2PI / 4294967296.0f);
    prev = pos;
    have = true;
    if (sensorDir) {
      const float mech = (float)((double)pos * (_2PI / 4294967296.0));
      const float z = _normalizeAngle(sensorDir * motor_.pole_pairs * mech - _normalizeAngle(theta));
      r.c += cosf(z);
      r.s += sinf(z);
    }
    r.n++;
  }
}

static float signedDeg(float rad)
{
  rad = _normalizeAngle(rad);
  return (rad > _PI ? rad - _2PI : rad) * 180.0f / _PI;
}

// The four sweeps and the checks on them. Leaves the motor disabled.
bool Axis::align(float amps, int& dir, float& zero, Stream& usb)
{
  float theta = 0;
  Sweep a, b, fwd, back;
  motor_.enable();
  motor_.voltage.q = motor_.voltage.d = 0;
  motor_.current.q = motor_.current.d = 0;

  // The first pair finds the sensor direction, the second measures the offset.
  bool ok = holdCurrent(0, amps, 500, theta, usb);
  if (ok) { usb.println(F("Sweep 1 of 4")); ok = sweep(amps, theta, 1, 0, a, usb); }
  if (ok) { usb.println(F("Sweep 2 of 4")); ok = sweep(amps, theta, -1, 0, b, usb); }
  if (ok) {
    usb.print(F("Rotor moved ")); usb.print(a.travel * 180.0f / _PI, 1);
    usb.print(F(" / ")); usb.print(b.travel * 180.0f / _PI, 1); usb.println(F(" degrees, want 360 each way."));
    dir = a.travel > 0 ? 1 : -1;
    if (a.travel * b.travel >= 0 || fabsf(a.travel) < 6.0f || fabsf(b.travel) < 6.0f) {
      usb.println(F("The rotor did not follow the field. Try more current, such as MC6."));
      ok = false;
    }
  }
  if (ok) { usb.println(F("Sweep 3 of 4")); ok = sweep(amps, theta, 1, dir, fwd, usb); }
  if (ok) { usb.println(F("Sweep 4 of 4")); ok = sweep(amps, theta, -1, dir, back, usb); }
  motor_.setPhaseVoltage(0, 0, 0);
  motor_.disable();
  if (!ok || stage_.tripped()) return false;

  const float travel = 0.5f * (fabsf(fwd.travel) + fabsf(back.travel));
  const float pp = _2PI * motor_.pole_pairs / travel;
  const float zf = atan2f(fwd.s, fwd.c), zb = atan2f(back.s, back.c);
  const float halfLag = 0.5f * signedDeg(zb - zf);
  const float qf = sqrtf(fwd.c * fwd.c + fwd.s * fwd.s) / fwd.n;
  const float qb = sqrtf(back.c * back.c + back.s * back.s) / back.n;
  zero = _normalizeAngle(zf + halfLag * _PI / 180.0f);

  usb.print(F("Pole pairs ")); usb.print(pp, 3);
  usb.print(F(", friction lag ")); usb.print(fabsf(halfLag), 1);
  usb.print(F(" electrical degrees, consistency ")); usb.print(qf, 4);
  usb.print(F(" / ")); usb.println(qb, 4);
  if (fabsf(pp - motor_.pole_pairs) >= 0.2f || qf <= 0.9f || qb <= 0.9f || fabsf(halfLag) >= 45.0f) {
    usb.println(F("The result is not trustworthy."));
    return false;
  }
  return true;
}

void Axis::calibrate(float amps, Stream& usb)
{
  const char* why = nullptr;
  if (!initialised_) why = "the motor driver did not start";
  else if (!stage_.armed()) why = "send I first";
  else if (!encoder_.answered() || !encoder_.fresh()) why = "its encoder is not answering";
  if (why) { usb.print(name_); usb.print(F(" not calibrated: ")); usb.println(why); return; }

  if (amps <= 0) amps = data_->drive_current;
  amps = constrain(amps, CAL_AMPS_MIN, CAL_AMPS_MAX);
  usb.print(name_); usb.print(F(" calibration at ")); usb.print(amps, 1);
  usb.println(F(" A: the shaft turns fully both ways, twice, for about a minute. Send X to stop."));
  while (usb.available()) usb.read();

  disengage("calibrating", false);
  ready_ = false;                  // the old values are not used if this fails
  haveCmd_ = false;
  cmdRate_ = 0;

  int dir = 0;
  float zero = 0;
  const bool ok = align(amps, dir, zero, usb);
  stage_.shutDown();               // nothing may be driven while flash is written

  if (!ok) {
    lastWhy_ = "calibration failed";
    usb.print(name_); usb.println(F(" calibration FAILED, nothing saved. Power stage off."));
    return;
  }
  usb.print(name_); usb.print(F(" sensor_direction ")); usb.print(dir > 0 ? F("CW") : F("CCW"));
  usb.print(F(", zero_electric_angle ")); usb.println(zero, 6);
  const Calibration c = { (int8_t)dir, (uint8_t)motor_.pole_pairs, zero };
  const bool saved = saveCalibration(slot_, c);
  apply(dir, zero);
  source_ = saved ? "saved on board" : "not saved";
  lastWhy_ = "just calibrated";
  delay(5);                        // fresh encoder readings after the flash write
  const bool started = start();
  usb.println(saved ? F("Saved on the board.") : F("Saving FAILED: good until power is removed."));
  if (!started) usb.println(F("The axis could not be started."));
  usb.println(F("Power stage off. Send I to arm again."));
}
