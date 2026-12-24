#pragma once
// Each axis's sensor direction and zero electrical angle, kept in the last flash
// sector. A normal DFU upload leaves it alone; a mass erase removes it.

#include <Arduino.h>

struct Calibration {
  int8_t  direction;   // +1 = CW, -1 = CCW, 0 = none stored
  uint8_t pole_pairs;
  float   zero;        // zero electrical angle [rad]
};

// slot 0 = RA, 1 = Dec
bool loadCalibration(uint8_t slot, Calibration& c);
// Erases a flash sector, which stalls the whole chip for a second or two, so
// the gate drivers must be off. Reads back what it wrote.
bool saveCalibration(uint8_t slot, const Calibration& c);
