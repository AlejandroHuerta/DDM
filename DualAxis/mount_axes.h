// Per-axis calibration. Replace this file with the mount_axes.h that the
// calibrator GUI exports once both axes are done.
//
// The RA values below were copied by hand from the GUI's ra.json (the export
// did not exist yet: the full-turn map had not passed). Zero gains mean "use
// the defaults in config.h". Each zero angle and direction only fits motor
// wires on the same outputs (A, B, C) as during calibration, with the encoder
// as mounted then.
#pragma once
#include <SimpleFOC.h>

struct MountAxis {
  const char* name;
  int   pole_pairs;
  float phase_resistance;     // ohm, including the FETs
  float phase_inductance;     // H, 0 = not measured
  float kv;                   // rpm/V, from the listing
  Direction sensor_direction;
  float zero_electric_angle;
  float drive_current;        // A, turned a bare shaft
  int   encoder_bits;
  float cur_p, cur_i, cur_tf; // current loop [V/A]
  float vel_p, vel_i, vel_tf; // speed loop [A per rad/s]
  float angle_p;              // position loop [1/s]
};

#define MOUNT_HAS_RA 1
constexpr MountAxis AXIS_RA = {
  "RA", 14, 0.053f, 0.0f, 105.0f,
  Direction::CW, 3.875094f, 4.0f, 25,
  0.0f, 0.0f, 0.0f,
  0.0f, 0.0f, 0.0f, 0.0f,
};

// Dec: not calibrated yet, so the firmware never drives it.
