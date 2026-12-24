#pragma once
// Everything you are likely to tune.

#define SUPPLY_VOLTAGE       18.5f
#define DRIVER_VOLTAGE_MAX   6.0f     // sine PWM is centred on half of this [V]
#define MOTOR_VOLTAGE_MAX    2.0f     // most the current loop may apply [V]

#define SHUNT_OHMS           0.0005f
#define SHUNT_GAIN           80.0f    // DRV8301 amplifier, set over SPI

// Any sampled phase above this turns both gate drivers off [A].
#define TRIP_FOR(amps)       (1.4f * (amps) + 2.5f)
#define TRIP_MIN             5.0f
#define DRIVE_CURRENT_MAX    10.0f    // a larger value in mount_axes.h is cut to this

// Defaults, used where mount_axes.h has zeros. The current loop and soft speed
// loop are the calibrator's. Retune with the telescope mounted.
#define CUR_P                0.03f
#define CUR_I                30.0f
#define CUR_LPF_TF           0.0005f
#define VEL_P                1.5f
#define VEL_I                34.0f
#define VEL_LPF_TF           0.001f
#define ANGLE_P              45.0f

// ---- Motion ----
#define MAX_SPEED            0.105f   // [rad/s] 1 rpm, the fastest tested so far
#define MAX_ACCEL            0.1f     // [rad/s^2]
#define ENGAGE_WINDOW        0.035f   // first command must be within 2 degrees [rad]
#define JUMP_LIMIT           0.087f   // a command 5 degrees from the last one is a fault [rad]

// ---- Guards: each one switches that axis off until ME1 / NE1 ----
#define FOLLOW_LIMIT         0.052f   // 3 degrees behind the planned path [rad]
#define SHAKE_VELOCITY       0.4f     // speed error rms [rad/s] ...
#define SHAKE_WINDOW_MS      200      // ... over this time
#define STANDSTILL_VOLTAGE(amps) (0.7f + 0.08f * (amps))

// ---- Calibration (MC / NC) ----
#define CAL_AMPS_MIN         1.0f
#define CAL_AMPS_MAX         6.0f     // stays well under the trip for drive_current
#define ALIGN_ELEC_HZ        1.0f     // electrical turns per second while sweeping

#define ENCODER_HZ           10000    // background position reads per second
#define ENCODER_BAUD         2500000
#define ENCODER_STALE_US     2000     // no good reading for this long: axis off
#define OSX_BAUD             115200
