#include "CalStore.h"
#include <EEPROM.h>

namespace {

struct Block {
  uint32_t magic;
  Calibration axis[2];
  uint32_t sum;
};

constexpr uint32_t MAGIC = 0x44444D31;   // "DDM1"

uint32_t checksum(const Block& b)        // FNV-1a over everything before sum
{
  const uint8_t* p = reinterpret_cast<const uint8_t*>(&b);
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < offsetof(Block, sum); i++) h = (h ^ p[i]) * 16777619u;
  return h;
}

bool readBlock(Block& b)
{
  eeprom_buffer_fill();
  uint8_t* p = reinterpret_cast<uint8_t*>(&b);
  for (size_t i = 0; i < sizeof(b); i++) p[i] = eeprom_buffered_read_byte(i);
  return b.magic == MAGIC && b.sum == checksum(b);
}

}  // namespace

bool loadCalibration(uint8_t slot, Calibration& c)
{
  Block b;
  if (slot > 1 || !readBlock(b) || !b.axis[slot].direction) return false;
  c = b.axis[slot];
  return true;
}

bool saveCalibration(uint8_t slot, const Calibration& c)
{
  if (slot > 1) return false;
  Block b;
  if (!readBlock(b)) memset(&b, 0, sizeof(b));
  b.magic = MAGIC;
  b.axis[slot] = c;
  b.sum = checksum(b);
  const uint8_t* p = reinterpret_cast<const uint8_t*>(&b);
  for (size_t i = 0; i < sizeof(b); i++) eeprom_buffered_write_byte(i, p[i]);
  eeprom_buffer_flush();               // one erase for the whole block
  Block check;
  return readBlock(check) && !memcmp(&check, &b, sizeof(b));
}
