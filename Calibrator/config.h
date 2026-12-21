#pragma once
#define FIRMWARE_VERSION    4       // the GUI checks this
// Everything you are likely to tune lives here.

// ---- Power and motor ----
#define SUPPLY_VOLTAGE      18.5f   // bus voltage of your supply [V]
#define DRIVER_VOLTAGE_MAX  6.0f    // sine PWM is centred on half of this [V]. This does
                                    // not limit the motor; MOTOR_VOLTAGE_MAX does.
#define MOTOR_POLE_PAIRS    14
#define MOTOR_PHASE_RES     0.06f   // [ohm] Turnigy 9017, measured with IR (includes the
                                    // FETs). The listed 20 ohm is wrong.
#define MOTOR_KV            105.0f  // [rpm/V], informational

// ---- Current ----
// The motor is driven by current, not voltage: at this resistance a volt is
// tens of amps. All values are peak phase amps.
#define SHUNT_OHMS          0.0005f // phases B and C
#define SHUNT_GAIN          80.0f   // DRV8301 amplifier, set over SPI
#define DRIVE_CURRENT       2.0f    // spin, alignment and closed-loop limit at power-up;
                                    // change it with IA<amps> [A]
#define DRIVE_CURRENT_MAX   10.0f   // most IA accepts [A]
// Any sampled phase above this turns the gates off [A].
#define TRIP_FOR(amps)      (1.4f * (amps) + 2.5f)
#define TRIP_MIN            5.0f
#define MOTOR_VOLTAGE_MAX   2.0f    // most the current loop may apply [V]: dead time
                                    // (0.5), 10 A x 0.06 ohm, back-EMF at 120 rpm (0.7)
// Needing more than this at (nearly) standstill means the current is not being
// measured: stop.
#define STANDSTILL_VOLTAGE(amps) (0.7f + 0.08f * (amps))
// Current loop. Low gains on purpose, the inductance is not known yet.
#define CUR_P               0.03f
#define CUR_I               30.0f
#define CUR_LPF_TF          0.0005f

// FOC alignment sweep (F): one full turn forward and back, twice.
#define ALIGN_ELEC_HZ       1.0f    // electrical turns per second during the sweep

#define TEST_VELOCITY_MAX   0.5f    // closed-loop tests [rad/s]
#define SHAKE_VELOCITY      0.4f    // closed-loop tests stop if the speed is off by more than
#define SHAKE_WINDOW_MS     200     // this [rad/s rms] over this time: the motor is vibrating
#define SPIN_TEST_MAX_S     60      // CT stops by itself after this long

// ---- AR49 encoder self-calibration (AN102, "ST Auto-Calibration without
//      Accuracy Correction") ----
#define AR49_BAUD           2500000  // factory default 2.5 Mb/s
#define CAL_RPM             120.0f   // AN102: 60..1000 rpm, constant speed, lowest ripple
#define CAL_ACCEL_RPM_S     60.0f    // ramp rate for spin up / spin down [rpm/s]
#define CAL_SETTLE_MS       2000     // wait at speed before starting calibration
#define CAL_SPEED_TOL       0.10f    // measured speed must be within +/-10% of CAL_RPM
#define CAL_MAX_ATTEMPTS    10       // AN102: repeat up to 10 times
#define CAL_ATTEMPT_TIMEOUT_MS 15000 // give up on one attempt after this long
// Direction the encoder must count while calibrating: +1 = counts increasing.
// AN102 asks for "clockwise". The AR49 counts up CCW seen from the PCB (top)
// side, which is CW seen from the shaft end, so +1 is our best reading of
// the note. Flip it with the "CD" command if calibration keeps failing.
#define CAL_COUNT_DIR       +1

// ---- Closed-loop test after FOC alignment ----
// Soft starting values, output in amps. The GUI's control gains step finds the
// real ones at 1 rpm. Do not tune at star speed only: friction steadies the
// shaft there, and 8 / 300 / 0.002 / 100 vibrated badly once it really turned.
#define VEL_P               1.5f
#define VEL_I               34.0f
#define VEL_D               0.0f
#define VEL_LPF_TF          0.001f
#define ANGLE_P             45.0f   // position loop (MC2)

static_assert(TRIP_FOR(DRIVE_CURRENT_MAX) < 25.0f, "trip must stay below the DRV8301 shutoff");
static_assert(MOTOR_VOLTAGE_MAX * 1.415f < DRIVER_VOLTAGE_MAX / 2, "PWM would clip");
