// Motor values for each axis. Direction and zero angle are normally measured on
// this board with MC / NC, which saves them in flash and overrides this file, so
// they are left unknown here. The calibrator GUI's export can replace this file.
//
// Zero gains mean "use the defaults in config.h".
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
  Direction::UNKNOWN, 0.0f, 4.0f, 25,
  0.0f, 0.0f, 0.0f,
  0.0f, 0.0f, 0.0f, 0.0f,
};

#define MOUNT_HAS_DEC 1
constexpr MountAxis AXIS_DEC = {
  "Dec", 14, 0.053f, 0.0f, 105.0f,
  Direction::UNKNOWN, 0.0f, 4.0f, 24,
  0.0f, 0.0f, 0.0f,
  0.0f, 0.0f, 0.0f, 0.0f,
};
