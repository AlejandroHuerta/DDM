#pragma once
// Broadcom AR49 over half-duplex RS-485, read in the background.
//
// A timer interrupt sends one request per encoder, waits the few microseconds
// until it has left, and turns the transceiver around. DMA collects the reply,
// which the next interrupt checks. Both encoders are read at the same time and
// the motor loop never waits for them.

#include <Arduino.h>
#include <SimpleFOC.h>

struct Ar49Port {
  uint32_t rx, tx, re, de;          // re and de must be on the same GPIO port
  USART_TypeDef* usart;
  IRQn_Type irq;
  DMA_Stream_TypeDef* dma;          // the stream that serves this USART's RX
  uint32_t dmaChannel;
  volatile uint32_t* dmaClear;      // its flag clear register
  uint32_t dmaClearMask;
};

class Ar49 : public Sensor {
public:
  explicit Ar49(const Ar49Port& port) : p_(port), serial_(port.rx, port.tx) {}

  // Blocking. Reads the encoder's format, then sets up DMA.
  bool begin();

  // Timer interrupt, in this order for all encoders: collect, send, listen.
  void collect();
  void send();
  void listen();

  bool fresh() const;               // a good reading within ENCODER_STALE_US
  int64_t position() const;         // continuous, 2^32 per turn
  uint8_t bits() const { return format25_ ? 25 : 24; }
  bool answered() const { return configured_; }
  uint32_t good() const { return good_; }
  uint32_t silent() const { return silent_; }
  uint32_t corrupt() const { return corrupt_; }

  // SimpleFOC: hands over the newest background reading, with its own time.
  void init() override;
  void update() override;
  float getSensorAngle() override;

private:
  void transmit() { dirPort_->BSRR = dirMask_; }
  void receive()  { dirPort_->BSRR = dirMask_ << 16; }
  bool transact(const uint8_t* tx, uint8_t txLen, uint8_t* rx, uint8_t rxLen);
  bool setPage(uint8_t page);

  Ar49Port p_;
  HardwareSerial serial_;
  GPIO_TypeDef* dirPort_ = nullptr;
  uint32_t dirMask_ = 0;

  bool configured_ = false, format25_ = false;
  uint8_t request_ = 0x02, replyLen_ = 6;
  uint8_t buf_[8] = {0};
  bool listening_ = false;
  uint32_t sentUs_ = 0;

  volatile bool have_ = false;
  volatile int64_t cont_ = 0;
  volatile uint32_t stamp_ = 0;
  uint32_t last_ = 0;
  volatile uint32_t good_ = 0, silent_ = 0, corrupt_ = 0;
};
