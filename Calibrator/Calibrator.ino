// DDM motor calibrator
// MKS ODrive Mini + SimpleFOC + Broadcom AR49-M25S over RS-485.
//
// Stage 1 (C):  AR49 single-turn auto-calibration. SimpleFOC spins the motor
//               open loop at constant speed while the encoder calibrates itself.
// Stage 2 (F):  SimpleFOC sensor alignment with the calibrated AR49: finds the
//               sensor direction, zero electrical angle and checks pole pairs.
//               Record those numbers for the dual-motor firmware.
//
// Serial is the ODrive's USB port (CDC). See README.md for board settings,
// wiring and the full command list. Send ? for a command summary.

#include <SimpleFOC.h>
#include "mks_odrive_mini.h"
#include "config.h"
#include "AlignSweep.h"
#include "AR49.h"
#include "EncoderCal.h"
#include "PowerStage.h"
#include "MotionTest.h"
#include "Report.h"

PowerStage stage;
GuardedMotor motor(MOTOR_POLE_PAIRS, stage);
BLDCDriver6PWM driver(PIN_M0_AH, PIN_M0_AL, PIN_M0_BH, PIN_M0_BL, PIN_M0_CH, PIN_M0_CL, PIN_EN_GATE);
AR49 encoder(PIN_RS485_RX, PIN_RS485_TX, PIN_RS485_RE, PIN_RS485_DE, AR49_BAUD);
EncoderCal cal(motor, encoder, Serial);
MotionTest motion(motor, encoder);
Commander commander(Serial, '\n', false);

bool streamPosition = false;
bool focReady = false;
float driveAmps = DRIVE_CURRENT;
float supplyVolts = SUPPLY_VOLTAGE;
bool shutoffOk = false;   // I has passed since power-up
bool currentOk = false;   // IR has passed since power-up
uint32_t faultSinceMs = 0;

// ---------------------------------------------------------------- helpers

void printPosition()
{
  uint32_t pos;
  uint8_t sf = 0;
  if (!encoder.readPosition(pos, &sf)) {
    Serial.print(F("read failed, SF=0x"));
    Serial.println(sf, HEX);
    encoder.printStats(Serial);
    return;
  }
  const uint32_t counts = pos >> (32 - encoder.resolutionBits());
  Serial.print(F("pos "));
  Serial.print(counts);
  Serial.print(F(" / "));
  Serial.print(1UL << encoder.resolutionBits());
  Serial.print(F("  "));
  Serial.print((double)pos * (360.0 / 4294967296.0), 4);
  Serial.print(F(" deg  SF=0x"));
  Serial.println(sf, HEX);
}

void printReg(uint8_t page, uint8_t addr, const __FlashStringHelper* name)
{
  uint8_t v;
  Serial.print(F("  p")); Serial.print(page);
  Serial.print(F(" 0x")); if (addr < 0x10) Serial.print('0'); Serial.print(addr, HEX);
  Serial.print(F(" ")); Serial.print(name); Serial.print(F(" = "));
  if (encoder.memRead(addr, v)) { Serial.print(F("0x")); Serial.println(v, HEX); }
  else Serial.println(F("(no answer)"));
}

void dumpEncoder()
{
  if (cal.busy() || motor.enabled) { Serial.println(F("Stop the motor first (X).")); return; }
  Serial.println(F("AR49 registers:"));
  if (encoder.setPage(ar49::PAGE_CONFIG)) {
    printReg(7, ar49::REG_ENID, F("ENID"));
    printReg(7, ar49::REG_RS485_CFG, F("RS-485 config"));
    printReg(7, ar49::REG_DIRECTION, F("direction"));
  }
  if (encoder.setPage(ar49::PAGE_SYSTEM)) {
    printReg(9, ar49::REG_AUTOCAL, F("autocal ctrl"));
    printReg(9, ar49::REG_ERR0, F("errors 0"));
    printReg(9, ar49::REG_ERR1, F("errors 1"));
    printReg(9, ar49::REG_CAL_STATUS, F("cal status"));
    printReg(9, ar49::REG_CAL_DETAIL, F("cal detail"));
  }
  encoder.printStats(Serial);
}

// AN102 "Memory Programming". Makes page 5..8 changes survive a power cycle.
void programEncoderMemory()
{
  if (cal.busy() || motor.enabled) { Serial.println(F("Stop the motor first (X).")); return; }
  if (encoder.setPage(ar49::PAGE_SYSTEM)
      && encoder.memWrite(ar49::REG_UNLOCK, ar49::UNLOCK_KEY)
      && encoder.memWrite(ar49::REG_PROGRAM, ar49::PROGRAM_KEY)) {
    delay(400);  // AN102: at least 320 ms
    Serial.println(F("Encoder memory programmed. Power cycle the encoder now."));
    reportDone("CP", true);
  } else {
    Serial.println(F("Memory program command was not accepted."));
    reportDone("CP", false);
  }
}

void stopAll()
{
  motion.stop("stopped");
  cal.stop();
  if (!cal.busy()) {
    motor.disable();
    motor.target = 0;
  }
  streamPosition = false;
}

// One step of current control with the field at rotor electrical angle theta.
// SimpleFOC's own alignment uses 3PI/2 on the q axis for "rotor at electrical
// zero", so theta adds to that.
static void holdField(float amps, float theta)
{
  const float el = _normalizeAngle(_3PI_2 + theta);
  const DQCurrent_s i = stage.sense.getFOCCurrents(el);
  motor.current.q = motor.LPF_current_q(i.q);
  motor.current.d = motor.LPF_current_d(i.d);
  motor.voltage.q = motor.PID_current_q(amps - motor.current.q);
  motor.voltage.d = motor.PID_current_d(-motor.current.d);
  motor.setPhaseVoltage(motor.voltage.q, motor.voltage.d, el);
}

// At (nearly) standstill the loop never needs much voltage. If it does, the
// current is not being measured: open wire or dead sensor.
static bool overVoltage(float amps)
{
  const float v = sqrtf(motor.voltage.q * motor.voltage.q + motor.voltage.d * motor.voltage.d);
  if (v <= STANDSTILL_VOLTAGE(amps) && !(v > 0.5f && fabsf(motor.current.q) < 0.3f)) return false;
  motor.setPhaseVoltage(0, 0, 0);
  Serial.print(F("Needed too much voltage ("));
  Serial.print(v, 2);
  Serial.print(F(" V); current reads "));
  Serial.print(motor.current.q, 2);
  Serial.println(F(" A. Is the motor connected?"));
  return true;
}

static bool alignAborted()
{
  if (stage.tripped()) { Serial.println(F("Over-current shutoff.")); return true; }
  if (digitalRead(PIN_NFAULT) == LOW) {
    delay(1);
    if (digitalRead(PIN_NFAULT) == LOW) { Serial.println(F("DRV8301 nFAULT asserted. Stopping.")); return true; }
  }
  if (Serial.available()) {  // anything typed stops the sweep
    while (Serial.available()) Serial.read();
    Serial.println(F("Alignment aborted."));
    return true;
  }
  return false;
}

// SimpleFOC aligns at a single point, where friction and cogging can hold the
// rotor well away from the field. Instead sweep one mechanical turn each way
// and average: cogging averages out over the turn, friction lag cancels
// between the two directions.
static bool sweepTurn(float& theta, int dir, int sensorDir, AlignSweep& r)
{
  const float rate = _2PI * ALIGN_ELEC_HZ;
  const float lead = _2PI, length = _2PI * motor.pole_pairs;
  const float start = theta;
  uint32_t last = micros(), lastSample = 0;
  bool have = false;
  uint32_t prev = 0;
  r = AlignSweep{0, 0, 0, 0, 0};
  for (;;) {
    const uint32_t now = micros();
    theta += dir * rate * (now - last) * 1e-6f;
    last = now;
    const float done = fabsf(theta - start);
    if (done >= lead + length) return true;
    holdField(driveAmps, theta);
    if (overVoltage(driveAmps)) return false;
    if (now - lastSample < 2000) continue;
    lastSample = now;
    if (alignAborted()) return false;
    uint32_t pos;
    if (!encoder.readPosition(pos)) {
      if (++r.bad > 50) { Serial.println(F("Too many bad encoder readings.")); return false; }
      continue;
    }
    if (done < lead) continue;  // take up the friction lag first
    if (have) r.travel += (float)(int32_t)(pos - prev) * (_2PI / 4294967296.0f);
    prev = pos;
    have = true;
    if (sensorDir) {
      const float mech = (float)((double)pos * (_2PI / 4294967296.0));
      const float z = _normalizeAngle(sensorDir * motor.pole_pairs * mech - _normalizeAngle(theta));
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

// Ramp the current at a fixed field angle. Fails on a trip, a key press, or if
// the loop needs more voltage than a working motor and sensor ever would.
static bool holdCurrent(float from, float to, uint32_t ms, float theta)
{
  const uint32_t t0 = millis();
  uint32_t t;
  while ((t = millis() - t0) < ms) {
    const float amps = from + (to - from) * t / ms;
    holdField(amps, theta);
    if (alignAborted() || overVoltage(amps)) return false;
    delayMicroseconds(50);
  }
  return true;
}

static bool readyToDrive()
{
  if (shutoffOk && currentOk) return true;
  Serial.println(F("Run I, then IR, first: they prove the current sensing since power-up."));
  return false;
}

static bool isBusy()
{
  if (!cal.busy() && !motion.busy() && !motor.enabled) return false;
  Serial.println(F("Stop the motor first (X)."));
  return true;
}

// Step the voltage a little on top of a steady current and time the rise. The
// samples come once per PWM period; the first two are skipped because the new
// duty cycle only takes effect at the next period.
static float measureInductance(float amps, float r)
{
  const float dv = 0.1f, period = 40e-6f;
  const int used = 6, reps = 150;
  float mean[used] = {0};
  for (int n = 0; n < reps; n++) {
    float v0 = 0, i0 = 0;
    for (int k = 0; k < 100; k++) {
      holdField(amps, 0);
      if (k >= 60) { v0 += motor.voltage.q / 40; i0 += motor.current.q / 40; }
      if (stage.tripped()) return NAN;
      delayMicroseconds(50);
    }
    motor.setPhaseVoltage(v0 + dv, 0, _3PI_2);
    PhaseCurrent_s i;
    for (int k = 0; k < used + 2; k++) {
      if (!stage.nextSample(i)) return NAN;
      if (k >= 2) mean[k - 2] += (i.a - i0) / reps;   // the field is along phase A
    }
    motor.setPhaseVoltage(v0, 0, _3PI_2);
  }
  // straight-line slope per period, and the average rise for the I*R term
  float avg = 0, num = 0, den = 0;
  for (int k = 0; k < used; k++) avg += mean[k] / used;
  for (int k = 0; k < used; k++) { const float x = k - 0.5f * (used - 1); num += x * mean[k]; den += x * x; }
  const float slope = num / den;
  if (slope < 0.002f) return NAN;
  return (dv - r * avg) * period / slope;
}

// Current sensors and shutoff, without driving the motor.
static bool sensingCheck()
{
  shutoffOk = false;
  motor.disable();
  motor.enable();
  if (!motor.enabled) return false;
  stage.printStatus();
  if (stage.tripped()) Serial.println(F("Over-current shutoff fired with no drive."));
  else shutoffOk = stage.selfTest();
  motor.disable();
  Serial.println(shutoffOk ? F("Current sensing OK, motor off.") : F("Current sensing FAILED, motor off."));
  Report("sense").b("shutoff", shutoffOk).f("zero_b", stage.sense.offset_ib).f("zero_c", stage.sense.offset_ic)
    .f("bias_b", stage.zeroErrorB(), 2).f("bias_c", stage.zeroErrorC(), 2).f("noise", stage.noiseAmps(), 2)
    .f("vbus", stage.busVolts(), 2);
  return shutoffOk;
}

void checkCurrentSensing()
{
  if (isBusy()) return;
  reportDone("I", sensingCheck());
}

// Hold steady currents at a fixed angle and read the voltage they need. The
// slope between two currents cancels most of the PWM dead time.
static bool resistanceTest()
{
  if (!shutoffOk) { Serial.println(F("Run I first.")); return false; }
  currentOk = false;
  const float amps[3] = {1.0f, 2.0f, 3.0f};
  float volts[3] = {0, 0, 0}, got[3] = {0, 0, 0};
  while (Serial.available()) Serial.read();
  motor.disable();
  motor.enable();
  if (!motor.enabled) return false;
  Serial.println(F("Resistance test: up to 3 A for about 3 s. The shaft may jump. Send X to stop."));
  bool ok = true;
  float prev = 0;
  for (int k = 0; k < 3 && ok; k++) {
    ok = holdCurrent(prev, amps[k], 500, 0) && holdCurrent(amps[k], amps[k], 300, 0);
    prev = amps[k];
    for (int i = 0; i < 2000 && ok; i++) {
      holdField(amps[k], 0);
      volts[k] += motor.voltage.q / 2000;
      got[k] += motor.current.q / 2000;
      if (stage.tripped()) { ok = false; Serial.println(F("Over-current shutoff.")); }
      delayMicroseconds(50);
    }
    if (!ok) break;
    Serial.print(F("  ")); Serial.print(got[k], 3); Serial.print(F(" A needs "));
    Serial.print(volts[k], 4); Serial.println(F(" V"));
    if (fabsf(got[k] - amps[k]) > 0.2f * amps[k]) { ok = false; Serial.println(F("Current did not settle.")); }
  }
  const float r = ok ? (volts[2] - volts[1]) / (got[2] - got[1]) : NAN;
  float henry = NAN;
  if (ok) {
    ok = holdCurrent(3, 2, 200, 0);
    if (ok) henry = measureInductance(2, r);
    if (stage.tripped()) ok = false;
  }
  motor.setPhaseVoltage(0, 0, 0);
  motor.disable();
  if (!ok) { Serial.println(F("Resistance test failed, motor off.")); return false; }
  Serial.print(F("phase resistance about ")); Serial.print(r, 4);
  Serial.print(F(" ohm (")); Serial.print(2 * r, 4); Serial.println(F(" between two wires), including the FETs"));
  if (!isnan(henry)) { Serial.print(F("phase inductance about ")); Serial.print(henry * 1e6f, 1); Serial.println(F(" uH")); }
  currentOk = r > 0;
  Report("resist").f("ohm", r, 5).f("uh", henry * 1e6f, 2).f("v1", volts[0]).f("v2", volts[1]).f("v3", volts[2]);
  Serial.println(F("Motor off."));
  return currentOk;
}

void measureResistance()
{
  if (isBusy()) return;
  reportDone("IR", resistanceTest());
}

static bool focAlignment()
{
  if (!readyToDrive()) return false;
  Serial.println(F("Alignment sweep: one turn forward, back, forward, back (about 1 minute). Send X to stop."));
  while (Serial.available()) Serial.read();
  focReady = false;
  motor.disable();
  motor.target = 0;
  motor.sensor = nullptr;
  motor.controller = MotionControlType::velocity_openloop;
  motor.enable();
  if (!motor.enabled) { Serial.println(F("Alignment failed.")); return false; }

  float theta = 0;
  if (!holdCurrent(0, driveAmps, 500, theta)) { motor.disable(); Serial.println(F("Alignment failed.")); return false; }

  // First pair finds the sensor direction, second pair measures the offset.
  AlignSweep a, b, fwd, back;
  int dir = 0;
  bool ok = sweepTurn(theta, 1, 0, a) && sweepTurn(theta, -1, 0, b);
  if (ok) {
    dir = a.travel > 0 ? 1 : -1;
    ok = a.travel * b.travel < 0;
    Serial.print(F("rotor moved [deg]: ")); Serial.print(a.travel * 180.0f / _PI, 1);
    Serial.print(F(" / ")); Serial.print(b.travel * 180.0f / _PI, 1); Serial.println(F(", want 360 each way"));
    Report("follow").f("fwd", a.travel * 180.0f / _PI, 1).f("back", b.travel * 180.0f / _PI, 1);
    if (fabsf(a.travel) < 6.0f || fabsf(b.travel) < 6.0f) ok = false;   // [rad], a full turn is 6.28
    if (!ok) Serial.println(F("Rotor did not follow the field. Raise the current (IA<amps>)."));
  }
  ok = ok && sweepTurn(theta, 1, dir, fwd) && sweepTurn(theta, -1, dir, back);
  motor.setPhaseVoltage(0, 0, 0);
  motor.disable();
  if (!ok) { Serial.println(F("Alignment failed.")); return false; }

  const float travel = 0.5f * (fabsf(fwd.travel) + fabsf(back.travel));
  const float pp = _2PI * motor.pole_pairs / travel;
  const float zf = atan2f(fwd.s, fwd.c), zb = atan2f(back.s, back.c);
  const float halfLag = 0.5f * signedDeg(zb - zf);
  const float zero = _normalizeAngle(zf + halfLag * _PI / 180.0f);
  const float qf = sqrtf(fwd.c * fwd.c + fwd.s * fwd.s) / fwd.n;
  const float qb = sqrtf(back.c * back.c + back.s * back.s) / back.n;
  const bool ppOk = fabsf(pp - motor.pole_pairs) < 0.2f;
  const bool good = ppOk && qf > 0.9f && qb > 0.9f && fabsf(halfLag) < 45.0f;

  Serial.println(F("---- FOC alignment ----"));
  Serial.print(F("samples: ")); Serial.print(fwd.n); Serial.print('+'); Serial.print(back.n);
  Serial.print(F(", bad readings: ")); Serial.println(a.bad + b.bad + fwd.bad + back.bad);
  Serial.print(F("measured pole pairs: ")); Serial.print(pp, 3);
  Serial.println(ppOk ? F("  OK") : F("  FAIL"));
  Serial.print(F("forward / back offset [elec deg]: "));
  Serial.print(signedDeg(zf), 2); Serial.print(F(" / ")); Serial.print(signedDeg(zb), 2);
  Serial.print(F(", friction lag +/-")); Serial.println(fabsf(halfLag), 2);
  Serial.print(F("consistency over the turn (1 = perfect): "));
  Serial.print(qf, 4); Serial.print(F(" / ")); Serial.println(qb, 4);
  Serial.print(F("sensor_direction: ")); Serial.println(dir > 0 ? F("CW") : F("CCW"));
  Serial.print(F("zero_electric_angle: ")); Serial.println(zero, 6);
  Report("align").b("good", good).s("dir", dir > 0 ? "CW" : "CCW").f("zero", zero, 6).f("pp", pp, 3)
    .f("lag", fabsf(halfLag), 2).f("q_fwd", qf).f("q_back", qb).f("amps", driveAmps, 1);
  if (!good) { Serial.println(F("Alignment failed: result not trustworthy, not used.")); return false; }

  Serial.println(F("For the dual-motor firmware:"));
  Serial.print(F("  motor.sensor_direction = Direction::"));
  Serial.print(dir > 0 ? F("CW") : F("CCW"));
  Serial.print(F("; motor.zero_electric_angle = "));
  Serial.print(zero, 6);
  Serial.println(F("f;"));

  encoder.init();
  motor.linkSensor(&encoder);
  motor.sensor_direction = dir > 0 ? Direction::CW : Direction::CCW;
  motor.zero_electric_angle = zero;
  motor.controller = MotionControlType::velocity;
  motor.target = 0;
  focReady = motor.initFOC();
  motor.disable();
  Serial.println(focReady ? F("Alignment done, motor off. ME enables closed-loop velocity (target 0), X stops.")
                          : F("Alignment failed in initFOC."));
  return focReady;
}

void runFocAlignment()
{
  if (isBusy()) return;
  reportDone("F", focAlignment());
}

// Everything the GUI needs to know about the board's state.
void reportInfo()
{
  Report("info").i("fw", FIRMWARE_VERSION).i("pp", motor.pole_pairs).f("supply", supplyVolts, 2)
    .f("vbus", stage.busVolts(), 2).f("amps", driveAmps, 1).f("trip", stage.tripAmps, 1).f("amps_max", DRIVE_CURRENT_MAX, 1)
    .b("shutoff_ok", shutoffOk).b("current_ok", currentOk).b("aligned", focReady)
    .f("zero", focReady ? motor.zero_electric_angle : NAN, 6)
    .s("dir", motor.sensor_direction == Direction::CW ? "CW" : "CCW")
    .b("busy", cal.busy() || motion.busy() || motor.enabled)
    .i("bits", encoder.resolutionBits()).f("cal_rpm", cal.rpm, 0)
    .f("cur_p", motor.PID_current_q.P, 5).f("cur_i", motor.PID_current_q.I, 3).f("cur_tf", motor.LPF_current_q.Tf, 5)
    .f("vel_p", motor.PID_velocity.P).f("vel_i", motor.PID_velocity.I, 2).f("vel_tf", motor.LPF_velocity.Tf, 5)
    .f("angle_p", motor.P_angle.P, 2);
}

void reportEncoder()
{
  uint32_t pos = 0;
  uint8_t sf = 0;
  const bool ok = encoder.readPosition(pos, &sf, true);
  const AR49::Stats& st = encoder.stats();
  Report("enc").b("ok", ok).u("pos", pos).i("sf", sf).u("reads", st.ok).u("bad", encoder.badReads())
    .u("timeouts", st.timeouts).u("crc", st.crcErrors);
}

void onInfo(char*) { reportInfo(); }

void onSetting(char* cmd)
{
  if (isBusy()) { reportDone("S", false); return; }
  const float v = atof(cmd + 1);
  bool ok = false;
  if (cmd[0] == 'P' && v >= 1 && v <= 60) {
    motor.pole_pairs = (int)v;
    ok = true;
  } else if (cmd[0] == 'V' && v >= 12 && v <= 30) {
    supplyVolts = v;
    driver.voltage_power_supply = v;
    ok = true;
  } else if (cmd[0] == 'G') {
    // speed P, speed I, speed filter, position P
    float g[4];
    char* p = cmd + 1;
    int n = 0;
    for (; n < 4; n++) {
      char* end;
      g[n] = strtod(p, &end);
      if (end == p) break;
      p = *end == ',' ? end + 1 : end;
    }
    if (n == 4 && g[0] > 0 && g[0] <= 20 && g[1] >= 0 && g[1] <= 1000 && g[2] >= 0.0002f && g[2] <= 0.05f && g[3] >= 0 && g[3] <= 200) {
      motor.PID_velocity.P = g[0];
      motor.PID_velocity.I = g[1];
      motor.LPF_velocity.Tf = g[2];
      motor.P_angle.P = g[3];
      reportDone("S", true);
      return;                    // the alignment does not depend on these
    }
  }
  if (ok) focReady = false;
  else Serial.println(F("SP<pole pairs>, SV<supply volts 12..30>, SG<vel P>,<vel I>,<vel filter s>,<angle P>"));
  reportDone("S", ok);
}

static bool startMotion(char* cmd)
{
  if (isBusy() || !readyToDrive()) return false;
  if (!focReady) { Serial.println(F("Run the alignment (F) first.")); return false; }
  char* comma = strchr(cmd, ',');
  const float a = atof(cmd + 1), b = comma ? atof(comma + 1) : 0;
  switch (cmd[0]) {
    case 'H': return a > 0 && a <= 120 && motion.startTrack(0, a);
    case 'T': return fabsf(a) <= 40000 && b > 0 && b <= 1800 && motion.startTrack(a, b);
    case 'M': return motion.startMap(6 * 3600.0f);   // 1 rpm
    default:  Serial.println(F("TH<s>, TT<arcsec/s>,<s>, TM")); return false;
  }
}

void onTest(char* cmd) { if (!startMotion(cmd)) reportDone("T", false); }

// ---------------------------------------------------------------- commands

void onMotor(char* cmd)
{
  if (cmd[0] == 'E' && cmd[1] != '0' && !readyToDrive()) return;
  commander.motor(&motor, cmd);
}

void onCurrent(char* cmd)
{
  switch (cmd[0]) {
    case '\0':
    case '\n':
    case '\r':
    case 'S': checkCurrentSensing(); break;
    case 'R': measureResistance(); break;
    case 'A': {
      const float a = atof(cmd + 1);
      if (isBusy()) { reportDone("IA", false); break; }
      if (!(a >= 0.5f && a <= DRIVE_CURRENT_MAX)) { Serial.print(F("IA<amps>, 0.5..")); Serial.println(DRIVE_CURRENT_MAX, 0); reportDone("IA", false); break; }
      driveAmps = a;
      motor.updateCurrentLimit(a);
      stage.tripAmps = max(TRIP_MIN, TRIP_FOR(a));
      Serial.print(F("drive current ")); Serial.print(a, 1);
      Serial.print(F(" A, shutoff at ")); Serial.print(stage.tripAmps, 1); Serial.println(F(" A"));
      reportDone("IA", true);
      break;
    }
    default:  Serial.println(F("I[S|R|A<amps>]")); break;
  }
}

void onEncoder(char* cmd)
{
  switch (cmd[0]) {
    case '\0':
    case '\n':  // Commander leaves the line ending on a bare command
    case '\r':
    case 'P': printPosition(); break;
    case 'J': reportEncoder(); break;
    case 'W': streamPosition = !streamPosition; break;
    case 'S': encoder.printStats(Serial); break;
    case 'R': encoder.resetStats(); Serial.println(F("stats cleared")); break;
    case 'C': dumpEncoder(); break;
    case 'D':
      if (cal.busy() || motor.enabled) Serial.println(F("Stop the motor first (X)."));
      else encoder.diagnose(Serial);
      break;
    case 'T':
      if (cal.busy() || motor.enabled) Serial.println(F("Stop the motor first (X)."));
      else encoder.togglePins(Serial);
      break;
    case 'F':
      if (cal.busy() || motor.enabled) Serial.println(F("Stop the motor first (X)."));
      else encoder.findPins(Serial);
      break;
    case 'L':
      if (cal.busy() || motor.enabled) Serial.println(F("Stop the motor first (X)."));
      else encoder.linkTest(Serial);
      break;
    default:  Serial.println(F("E[P|W|S|R|C|D|T|F|L]")); break;
  }
}

void onCalibration(char* cmd)
{
  switch (cmd[0]) {
    case '\0':
    case '\n':  // Commander leaves the line ending on a bare command
    case '\r':
    case 'S': if (!isBusy() && readyToDrive()) cal.startCalibration(); else reportDone("CS", false); break;
    case 'T': if (!isBusy() && readyToDrive()) cal.startSpinTest(); else reportDone("CT", false); break;
    case 'A': cal.stop(); break;
    case 'R': {
      const float r = atof(cmd + 1);
      if (r < 10 || r > 3000) { Serial.println(F("CR<rpm>, 10..3000")); break; }
      cal.rpm = r;
      Serial.print(F("calibration speed ")); Serial.print(r, 0); Serial.println(F(" rpm"));
      if (r < 60 || r > 1000) Serial.println(F("note: AN102 recommends 60..1000 rpm"));
      break;
    }
    case 'D':
      cal.countDir = -cal.countDir;
      Serial.print(F("required encoder count direction: "));
      Serial.println(cal.countDir > 0 ? F("increasing") : F("decreasing"));
      break;
    case 'P': programEncoderMemory(); break;
    default:  Serial.println(F("C[S|T|A|R<rpm>|D|P]")); break;
  }
}

void onFoc(char*) { runFocAlignment(); }
void onStop(char*) { stopAll(); Serial.println(F("stopped")); reportDone("X", true); }

void printHelp()
{
  Serial.println(F(
    "\nDDM calibrator commands\n"
    "  E   / EP   read encoder position once\n"
    "  EW         toggle position stream (10 Hz)\n"
    "  ES / ER    RS-485 stats / reset stats\n"
    "  EC         dump AR49 registers (motor stopped)\n"
    "  ED         RS-485 wiring check (motor stopped)\n"
    "  ET         toggle TX, DE, /RE slowly for a multimeter (24 s, motor stopped)\n"
    "  EF         find which pins are joined to PA2/PA3 (DI and RO unplugged)\n"
    "  EL         link test: show request on the bus, try all addresses (read only)\n"
    "  C   / CS   run AR49 self-calibration (open-loop spin)\n"
    "  CT         spin test: report measured speed and ripple, no calibration\n"
    "  CA         abort calibration / spin test\n"
    "  CR<rpm>    set calibration speed (default CAL_RPM in config.h)\n"
    "  CD         flip the required encoder count direction\n"
    "  CP         program AR49 memory (only if calibration is lost on power cycle)\n"
    "  I          check current sensors and shutoff, no drive (needed before IR)\n"
    "  IR         measure motor resistance, up to 3 A (needed before C, CT, F, ME)\n"
    "  IA<amps>   set drive current for C, CT, F, M (shutoff follows)\n"
    "  F          alignment sweep with the AR49; motor off afterwards\n"
    "  TH<s>      hold still and measure (needs F)\n"
    "  TT<r>,<s>  track at r arcsec/s for s seconds and measure\n"
    "  TM         full turn each way at 1 rpm, current needed every 5 degrees\n"
    "  SP<n>      motor pole pairs        SV<volts>  supply voltage\n"
    "  SG<P>,<I>,<Tf>,<AP>  speed loop P, I, filter and position P\n"
    "  J  / EJ    board state / encoder reading for the GUI\n"
    "  M...       SimpleFOC motor commands (e.g. M2 = target 2 rad/s, ME/MD)\n"
    "  X          stop everything\n"));
}
void onHelp(char*) { printHelp(); }

// ---------------------------------------------------------------- setup / loop

void setup()
{
  pinMode(PIN_DRV_NCS, OUTPUT);
  digitalWrite(PIN_DRV_NCS, HIGH);
  pinMode(PIN_NFAULT, INPUT_PULLUP);

  Serial.begin(115200);
  const uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) {}
  SimpleFOCDebug::enable(&Serial);
  Serial.println(F("\nDDM calibrator: MKS ODrive Mini / SimpleFOC / AR49 RS-485"));

  encoder.begin(&Serial);
  printPosition();

  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.voltage_limit = DRIVER_VOLTAGE_MAX;
  if (!driver.init()) { Serial.println(F("Driver init failed!")); return; }
  motor.linkDriver(&driver);
  if (!stage.begin(driver, Serial)) { Serial.println(F("Current sensing init failed! Motor stays off.")); return; }
  motor.linkCurrentSense(&stage.sense);

  motor.torque_controller = TorqueControlType::foc_current;
  motor.PID_current_q.P = motor.PID_current_d.P = CUR_P;
  motor.PID_current_q.I = motor.PID_current_d.I = CUR_I;
  motor.PID_current_q.D = motor.PID_current_d.D = 0;
  motor.LPF_current_q.Tf = motor.LPF_current_d.Tf = CUR_LPF_TF;
  motor.current_limit = driveAmps;
  motor.controller = MotionControlType::velocity_openloop;
  motor.voltage_limit = MOTOR_VOLTAGE_MAX;
  motor.voltage_sensor_align = 0.1f;   // not used, F does its own alignment
  motor.velocity_limit = 3000.0f * _2PI / 60.0f;
  motor.PID_velocity.P = VEL_P;
  motor.PID_velocity.I = VEL_I;
  motor.PID_velocity.D = VEL_D;
  motor.LPF_velocity.Tf = VEL_LPF_TF;
  motor.P_angle.P = ANGLE_P;

  if (!motor.init()) { Serial.println(F("Motor init failed!")); return; }
  motor.initFOC();   // no sensor linked yet: open loop only
  motor.target = 0;
  motor.disable();

  commander.add('E', onEncoder, "encoder");
  commander.add('C', onCalibration, "calibration");
  commander.add('I', onCurrent, "current sensing");
  commander.add('J', onInfo, "state as JSON");
  commander.add('S', onSetting, "settings");
  commander.add('T', onTest, "closed-loop tests");
  commander.add('F', onFoc, "FOC alignment");
  commander.add('M', onMotor, "motor");
  commander.add('X', onStop, "stop");
  commander.add('H', onHelp, "help");
  printHelp();
}

void loop()
{
  motor.loopFOC();
  motion.update();
  motor.move();
  cal.update();
  commander.run();

  if (motor.enabled && stage.tripped()) {
    motor.disable();
    Serial.println(F("Over-current shutoff. Motor off."));
    Report("event").s("what", "over-current shutoff");
    motion.stop("over-current shutoff");
    cal.stop();
  }

  // DRV8301 fault: nFAULT low for more than 50 ms while driving.
  if (motor.enabled && digitalRead(PIN_NFAULT) == LOW) {
    if (!faultSinceMs) faultSinceMs = millis();
    else if (millis() - faultSinceMs > 50) {
      Serial.println(F("DRV8301 nFAULT asserted. Stopping."));
      Report("event").s("what", "motor driver fault");
      motion.stop("motor driver fault");
      cal.stop();
      motor.disable();
      faultSinceMs = 0;
    }
  } else {
    faultSinceMs = 0;
  }

  static uint32_t lastStreamMs = 0;
  if (streamPosition && !cal.busy() && millis() - lastStreamMs >= 100) {
    lastStreamMs = millis();
    if (focReady && motor.sensor) {
      Serial.print(F("angle ")); Serial.print(motor.shaft_angle, 4);
      Serial.print(F(" rad  vel ")); Serial.print(motor.shaft_velocity, 3);
      Serial.println(F(" rad/s"));
    } else {
      printPosition();
    }
  }
}
