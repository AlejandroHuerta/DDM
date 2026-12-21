#pragma once
// Broadcom AR49-M25S absolute encoder over half-duplex RS-485.
// Protocol: AR49-Series-AN102, "General Specification of RS-485 Serial
// Communication" (Tables 36-43). Also usable as a SimpleFOC position sensor.

#include <Arduino.h>
#include <SimpleFOC.h>

// STM32duino 3.x renamed the STM32 UART class from HardwareSerial to Uart.
#if defined(STM32_CORE_VERSION_MAJOR) && (STM32_CORE_VERSION_MAJOR >= 3)
using AR49Uart = Uart;
#else
using AR49Uart = HardwareSerial;
#endif

namespace ar49 {

// Control field codes, default sync code 010 (Table 36)
constexpr uint8_t CF_READ_ID0  = 0x02;  // 24-bit format: CF SF ABS0..2 CRC
constexpr uint8_t CF_READ_ID2  = 0x92;  // CF SF ENID CRC
constexpr uint8_t CF_READ_ID4  = 0xA2;  // 25-bit format: CF SF ABS0..3 CRC
constexpr uint8_t CF_MEM_WRITE = 0x32;  // CF ADF EDF CRC
constexpr uint8_t CF_MEM_READ  = 0xEA;  // CF ADF CRC -> CF ADF EDF CRC

// Status field error flags (Table 38)
constexpr uint8_t SF_EA0 = 0x10;  // encoder counting error
constexpr uint8_t SF_EA1 = 0x20;  // multi-turn counting error
constexpr uint8_t SF_CA0 = 0x40;  // parity error in our request
constexpr uint8_t SF_CA1 = 0x80;  // end bit error in our request

constexpr uint8_t ADF_BUSY = 0x80;  // memory busy flag in the echoed ADF

// Any page
constexpr uint8_t REG_PAGE = 0x7F;
constexpr uint32_t PAGE_SWITCH_MS = 18;  // AN102: wait 18 ms after a page change

// Page 9 (Table 2)
constexpr uint8_t PAGE_SYSTEM      = 9;
constexpr uint8_t REG_UNLOCK       = 0x00;  constexpr uint8_t UNLOCK_KEY  = 0xAB;
constexpr uint8_t REG_PROGRAM      = 0x01;  constexpr uint8_t PROGRAM_KEY = 0xC0;
constexpr uint8_t REG_AUTOCAL      = 0x04;
constexpr uint8_t AUTOCAL_FULL     = 0x01;  // bit0: with accuracy correction (needs a +/-0.2% servo)
constexpr uint8_t AUTOCAL_NOACC    = 0x02;  // bit1: without accuracy correction
constexpr uint8_t REG_ERR0         = 0x22;  // TempErr MemoryErr ConfigCodeErr STErr MLSErr
constexpr uint8_t REG_ERR1         = 0x23;  // LisErr LedErr
constexpr uint8_t REG_CAL_STATUS   = 0x28;  // bit0 Auto_Cal_Done, bit1 AutoCal_Error
constexpr uint8_t CAL_DONE         = 0x01;
constexpr uint8_t CAL_ERROR        = 0x02;
constexpr uint8_t REG_CAL_DETAIL   = 0x29;  // per-step done / error bits

// Page 7
constexpr uint8_t PAGE_CONFIG      = 7;
constexpr uint8_t REG_ENID         = 0x01;
constexpr uint8_t REG_DIRECTION    = 0x20;  // bit6 counting direction
constexpr uint8_t REG_RS485_CFG    = 0x1D;  // Table 43
constexpr uint8_t RS485_CFG_25BIT  = 0x40;

uint8_t crc8(const uint8_t* data, size_t len);  // G(X) = X^8 + 1

}  // namespace ar49

class AR49 : public Sensor {
public:
  // rePin and dePin must be on the same GPIO port (see board.h).
  AR49(uint32_t rxPin, uint32_t txPin, uint32_t rePin, uint32_t dePin, uint32_t baud);

  // Sets up the UART and reads the RS-485 config register (page 7) to learn
  // whether the encoder sends 24- or 25-bit positions. Leaves page 9 active.
  bool begin(Print* log = nullptr);

  // One position read. pos32 is the single-turn position scaled to the full
  // 32-bit range (2^32 = one revolution), for both 24- and 25-bit formats.
  // acceptFlagged: also return positions the encoder marks with a counting
  // error (EA0). Only for speed measurement before calibration, where an
  // uncalibrated encoder may flag itself; never for commutation.
  bool readPosition(uint32_t& pos32, uint8_t* sf = nullptr, bool acceptFlagged = false);

  bool memRead(uint8_t addr, uint8_t& value, bool* busy = nullptr);
  bool memWrite(uint8_t addr, uint8_t value);
  // Blocking: waits PAGE_SWITCH_MS. Do not call while spinning open loop.
  bool setPage(uint8_t page);
  uint8_t page() const { return page_; }

  bool format25() const { return format25_; }
  uint8_t resolutionBits() const { return format25_ ? 25 : 24; }

  struct Stats {
    uint32_t ok, timeouts, crcErrors, frameErrors, echoErrors, sfErrors;
    uint8_t lastSF;
  };
  const Stats& stats() const { return stats_; }
  void resetStats() { memset(&stats_, 0, sizeof(stats_)); }
  void printStats(Print& out) const;

  // Wiring check: is RO driven, does a byte loop through the transceiver, and
  // what raw bytes come back from read-only requests. Motor must be stopped.
  void diagnose(Print& out);

  // Switches TX, DE and /RE together, 2 s low / 2 s high, so each can be
  // followed with a multimeter. Blocks for about 24 s. Motor must be stopped.
  void togglePins(Print& out);

  // Drives PA3, then PA2, and lists every safe pin that follows, to find where
  // a jumper really goes. Motor must be off.
  void findPins(Print& out);

  // Shows our request as it appears on the bus and any reply, then tries every
  // sync code at 2.5 and 5 Mb/s. Read requests only. Motor must be off.
  void linkTest(Print& out);

  // SimpleFOC Sensor
  void init() override;
  float getSensorAngle() override;

  uint32_t lastPosition() const { return lastPos_; }  // from the last good getSensorAngle()
  uint32_t badReads() const {
    return stats_.timeouts + stats_.crcErrors + stats_.frameErrors + stats_.echoErrors + stats_.sfErrors;
  }

private:
  bool transact(const uint8_t* tx, uint8_t txLen, uint8_t* rx, uint8_t rxLen);

  AR49Uart serial_;
  uint32_t rePin_, dePin_, baud_;
  GPIO_TypeDef* dirPort_ = nullptr;
  uint32_t dirMask_ = 0;  // RE and DE bits, switched together
  void transmitMode() { dirPort_->BSRR = dirMask_; }
  void receiveMode()  { dirPort_->BSRR = dirMask_ << 16; }
  uint32_t cyclesPerUs_ = 168;
  bool format25_ = true;
  uint8_t page_ = 0xFF;
  float lastAngle_ = 0;
  uint32_t lastPos_ = 0;
  Stats stats_ = {};
};
