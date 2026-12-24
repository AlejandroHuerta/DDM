#include "Axis.h"
#include "config.h"
#include "CalStore.h"

static constexpr double COUNT_TO_RAD = 6.283185307179586 / 4294967296.0;

static float pick(float fromFile, float fallback) { return fromFile > 0 ? fromFile : fallback; }

bool Axis::setup()
{
  motor_.linkDriver(&driver_);
  motor_.pole_pairs = data_->pole_pairs;
  motor_.linkSensor(&encoder_);
  motor_.linkCurrentSense(&sense_);
  sense_.init();
  const float amps = constrain(data_->drive_current, 0.5f, DRIVE_CURRENT_MAX);
  sense_.tripAmps = max(TRIP_MIN, TRIP_FOR(amps));

  motor_.torque_controller = TorqueControlType::foc_current;
  motor_.controller = MotionControlType::velocity;
  motor_.PID_current_q.P = motor_.PID_current_d.P = pick(data_->cur_p, CUR_P);
  motor_.PID_current_q.I = motor_.PID_current_d.I = pick(data_->cur_i, CUR_I);
  motor_.PID_current_q.D = motor_.PID_current_d.D = 0;
  motor_.LPF_current_q.Tf = motor_.LPF_current_d.Tf = pick(data_->cur_tf, CUR_LPF_TF);
  motor_.PID_velocity.P = pick(data_->vel_p, VEL_P);
  motor_.PID_velocity.I = pick(data_->vel_i, VEL_I);
  motor_.PID_velocity.D = 0;
  motor_.LPF_velocity.Tf = pick(data_->vel_tf, VEL_LPF_TF);
  motor_.P_angle.P = pick(data_->angle_p, ANGLE_P);
  motor_.current_limit = amps;
  motor_.voltage_limit = MOTOR_VOLTAGE_MAX;
  motor_.velocity_limit = 3 * MAX_SPEED;
  if (!motor_.init()) return false;
  motor_.disable();
  initialised_ = true;

  // What MC stored wins over mount_axes.h.
  Calibration c;
  if (loadCalibration(slot_, c) && c.pole_pairs == motor_.pole_pairs) {
    apply(c.direction, c.zero);
    source_ = "saved on board";
  } else if (data_->sensor_direction != Direction::UNKNOWN) {
    apply(data_->sensor_direction == Direction::CW ? 1 : -1, data_->zero_electric_angle);
    source_ = "from mount_axes.h";
  } else {
    return false;                  // not calibrated: never driven
  }
  return start();
}

void Axis::apply(int direction, float zero)
{
  motor_.sensor_direction = direction > 0 ? Direction::CW : Direction::CCW;
  motor_.zero_electric_angle = zero;
}

// initFOC would move the motor to find unknown values, so only call this after
// apply().
bool Axis::start()
{
  if (!encoder_.answered() || !encoder_.fresh()) return false;
  encoder_.init();                 // start the speed estimate from here
  ready_ = motor_.initFOC();       // direction and zero are known: nothing moves
  motor_.disable();
  return ready_;
}

double Axis::angle() const { return encoder_.position() * COUNT_TO_RAD; }

void Axis::disengage(const char* why, bool latch)
{
  const bool was = motor_.enabled;
  if (ready_) motor_.disable();
  motor_.target = 0;
  if (latch) blocked_ = true;
  lastWhy_ = why;
  if (was) { log_.print(name_); log_.print(F(" off: ")); log_.println(why); }
}

void Axis::allow(bool on)
{
  if (on) blocked_ = false;
  else disengage("ME0");
}

// Engage only where the axis already is, so a wrong or default first target
// (such as 0 after a lost reply) cannot swing the telescope round.
void Axis::engage(double target)
{
  const char* why = nullptr;
  if (blocked_) why = "switched off, send ME1 or NE1";
  else if (!ready_) why = "not calibrated or no encoder";
  else if (!stage_.armed()) why = "power stage not armed, send I on USB";
  else if (!encoder_.fresh()) why = "encoder not answering";
  else if (fabs(target - angle()) > ENGAGE_WINDOW) why = "target is not where the axis is";
  if (why) {
    lastWhy_ = why;
    if (millis() - lastNoteMs_ > 2000) {
      lastNoteMs_ = millis();
      log_.print(name_); log_.print(F(" staying off: ")); log_.println(why);
    }
    return;
  }

  ref_ = angle();
  refV_ = 0;
  motor_.enable();
  // SimpleFOC keeps the last run's target current, and counts a pause as one
  // long time step. One call with zero error brings the controllers up to date.
  motor_.current_sp = 0;
  motor_.PID_current_q(0);
  motor_.PID_current_d(0);
  motor_.PID_velocity(0);
  motor_.target = 0;
  lastUs_ = micros();
  shakeSum_ = 0; shakeN_ = 0; shakeStartMs_ = millis(); voltsSinceMs_ = 0;
  log_.print(name_); log_.println(F(" engaged"));
}

void Axis::command(double radians)
{
  if (!isfinite(radians)) return;
  // OnStepX moves its target in small steps. A leap means it lost track of the
  // axis (a failed read gives 0), so do not chase it.
  if (motor_.enabled && fabs(radians - cmd_) > JUMP_LIMIT) { disengage("the target jumped"); return; }
  const uint32_t now = micros();
  const float dt = (now - cmdUs_) * 1e-6f;
  if (haveCmd_ && dt > 0.02f && dt < 0.5f) {
    const float rate = constrain((float)(radians - cmd_) / dt, -MAX_SPEED, MAX_SPEED);
    cmdRate_ = 0.5f * (cmdRate_ + rate);
  } else {
    cmdRate_ = 0;
  }
  cmd_ = radians;
  cmdUs_ = now;
  haveCmd_ = true;
  if (!motor_.enabled) engage(radians);
}

void Axis::update()
{
  if (!ready_) return;
  motor_.loopFOC();
  if (!motor_.enabled) return;

  const uint32_t now = micros();
  const float dt = min((now - lastUs_) * 1e-6f, 0.01f);
  lastUs_ = now;
  if (!encoder_.fresh()) { disengage("encoder stopped answering"); return; }

  // Where should we be? Carry the commanded rate on for up to 0.2 s. If
  // commands stop, hold the last one.
  const float age = (now - cmdUs_) * 1e-6f;
  if (age > 0.5f) cmdRate_ = 0;
  const double goal = cmd_ + cmdRate_ * min(age, 0.2f);

  // Move the planned position there within the speed and acceleration limits.
  const float d = (float)(goal - ref_);
  const float approach = min(min(20.0f * fabsf(d), sqrtf(2 * MAX_ACCEL * fabsf(d))), MAX_SPEED);
  const float want = constrain(cmdRate_ + (d < 0 ? -approach : approach), -MAX_SPEED, MAX_SPEED);
  refV_ += constrain(want - refV_, -MAX_ACCEL * dt, MAX_ACCEL * dt);
  ref_ += refV_ * dt;

  const float err = (float)(ref_ - angle());
  if (fabsf(err) > FOLLOW_LIMIT) { disengage("fell behind the planned path"); return; }

  const float dir = motor_.sensor_direction == Direction::CW ? 1.0f : -1.0f;
  motor_.target = dir * constrain(refV_ + motor_.P_angle.P * err, -2 * MAX_SPEED, 2 * MAX_SPEED);
  motor_.move();

  // An unstable loop swings the shaft to and fro.
  const uint32_t ms = millis();
  const float off = motor_.shaft_velocity - motor_.target;
  shakeSum_ += off * off;
  shakeN_++;
  if (ms - shakeStartMs_ >= SHAKE_WINDOW_MS) {
    const float rms = sqrtf(shakeSum_ / shakeN_);
    shakeSum_ = 0; shakeN_ = 0; shakeStartMs_ = ms;
    if (rms > SHAKE_VELOCITY) { disengage("the motor was vibrating"); return; }
  }

  // At (nearly) standstill the loop never needs much voltage. If it does, the
  // current is not being measured: open wire or dead sensor.
  const float v = sqrtf(motor_.voltage.q * motor_.voltage.q + motor_.voltage.d * motor_.voltage.d);
  if (fabsf(motor_.shaft_velocity) < 0.2f && v > STANDSTILL_VOLTAGE(motor_.current_limit)) {
    if (!voltsSinceMs_) voltsSinceMs_ = ms;
    else if (ms - voltsSinceMs_ > 100) disengage("needed too much voltage; is the motor connected?");
  } else {
    voltsSinceMs_ = 0;
  }
}

void Axis::printStatus(Print& out) const
{
  out.print(name_);
  out.print(F("  encoder ")); out.print(encoder_.bits()); out.print(F("-bit "));
  out.print(encoder_.fresh() ? F("ok") : F("SILENT"));
  out.print(F(", good ")); out.print(encoder_.good());
  out.print(F(", no reply ")); out.print(encoder_.silent());
  out.print(F(", corrupted ")); out.print(encoder_.corrupt());
  out.print(F(", angle ")); out.print(angle(), 6);
  out.print(F(" rad, "));
  if (motor_.enabled) { out.print(F("engaged, Iq ")); out.print(motor_.current.q, 2); out.print(F(" A")); }
  else { out.print(F("off (")); out.print(lastWhy_); out.print(F(")")); }
  if (!source_) { out.println(F(", not calibrated")); return; }
  out.print(motor_.sensor_direction == Direction::CW ? F(", CW zero ") : F(", CCW zero "));
  out.print(motor_.zero_electric_angle, 6);
  out.print(' '); out.println(source_);
}
