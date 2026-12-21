#pragma once
#include <stdint.h>

// Sums collected over one sweep of the alignment in Calibrator.ino. In a header
// because the Arduino builder puts function prototypes above the sketch's types.
struct AlignSweep {
  float travel;   // rotor travel [rad]
  float c, s;     // sums of cos / sin of the electrical offset
  uint32_t n;     // samples
  uint32_t bad;   // failed encoder reads
};
