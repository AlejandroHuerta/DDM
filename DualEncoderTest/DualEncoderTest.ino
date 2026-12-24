// DualEncoderTest: reads two Broadcom AR49 encoders through two MAX485 modules
// on an ODrive v3.6 dual board (STM32F405). The motor drivers stay off.
//
// Build with the same board settings as the Calibrator sketch (STM32duino 2.x,
// Generic F405RGTx, USB CDC). No libraries needed. Open the USB serial monitor.
//
//   MAX485    RA module    Dec module
//   DI        GPIO3        M1 A
//   RO        GPIO4        M1 B
//   RE        M0 A         GPIO5
//   DE        M0 B         M0 Z
//
// Once a second each encoder is read 1000 times. A good link shows 1000/1000.

#include <Arduino.h>

#if defined(STM32_CORE_VERSION_MAJOR) && (STM32_CORE_VERSION_MAJOR >= 3)
using PortUart = Uart;
#else
using PortUart = HardwareSerial;
#endif

#define PIN_EN_GATE    PB12     // low = both DRV8301 gate drivers off
#define ENCODER_BAUD   2500000
#define READS_PER_LINE 1000

// Run from the board's 8 MHz crystal so USB gets an accurate 48 MHz.
extern "C" void SystemClock_Config(void)
{
  RCC_OscInitTypeDef osc = {};
  RCC_ClkInitTypeDef clk = {};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState = RCC_HSE_ON;
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM = 8;
  osc.PLL.PLLN = 336;
  osc.PLL.PLLP = RCC_PLLP_DIV2;
  osc.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV4;   // 42 MHz (USART2)
  clk.APB2CLKDivider = RCC_HCLK_DIV2;   // 84 MHz (USART1)
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

static uint8_t crc8(const uint8_t* data, size_t len)  // G(X) = X^8 + 1
{
  uint8_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int j = 0; j < 8; j++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x01) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

// One encoder link: a UART and the two direction pins of its MAX485.
// RE and DE of a channel must be on the same GPIO port.
class Channel {
public:
  Channel(const char* name, uint32_t rx, uint32_t tx, uint32_t re, uint32_t de,
          USART_TypeDef* usart, IRQn_Type irq)
    : name_(name), serial_(rx, tx), rePin_(re), dePin_(de), usart_(usart), irq_(irq) {}

  void setup()
  {
    pinMode(rePin_, OUTPUT);
    pinMode(dePin_, OUTPUT);
    port_ = digitalPinToPort(rePin_);
    mask_ = digitalPinToBitMask(rePin_) | digitalPinToBitMask(dePin_);
    receive();
    serial_.begin(ENCODER_BAUD, SERIAL_8N1);
    HAL_NVIC_DisableIRQ(irq_);  // transfers below poll the registers
  }

  // Reads the encoder's RS-485 config to learn its position format.
  bool connect()
  {
    uint8_t cfg = 0;
    const bool ok = setPage(7) && memRead(0x1D, cfg);
    if (ok) format25_ = cfg & 0x40;
    setPage(9);
    connected_ = ok;
    return ok;
  }

  void report(Print& out)
  {
    uint32_t good = 0, silent = 0, corrupt = 0, pos = 0;
    for (int i = 0; i < READS_PER_LINE; i++) {
      switch (readPosition(pos)) {
        case Reply::Good:    good++; break;
        case Reply::Silent:  silent++; break;
        case Reply::Corrupt: corrupt++; break;
      }
    }
    out.print(name_);
    out.print(good); out.print('/'); out.print(READS_PER_LINE); out.print(F(" good"));
    if (good) {
      out.print(F("  "));
      out.print((double)pos * (360.0 / 4294967296.0), 4);
      out.print(F(" deg"));
      if (good < READS_PER_LINE) {
        out.print(F("  (no reply ")); out.print(silent);
        out.print(F(", corrupted ")); out.print(corrupt);
        out.print(F(": check for a loose wire)"));
      }
      out.println();
      if (!connected_) connect();
    } else if (loopback()) {
      out.println(F("  module echo OK, encoder not answering: check DATA+ to A, DATA- to B, encoder 5V and GND"));
      connect();
    } else {
      out.println(F("  no module echo: check DI, RO, RE, DE, 5V and GND on this MAX485"));
    }
  }

private:
  enum class Reply { Good, Silent, Corrupt };

  void transmit() { port_->BSRR = mask_; }         // RE high, DE high
  void receive()  { port_->BSRR = mask_ << 16; }   // RE low, DE low

  void flush()
  {
    while (usart_->SR & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) (void)usart_->DR;
  }

  // Driver and receiver both on: what we send must come back through the
  // module. None of these bytes carries the encoder's sync code.
  bool loopback()
  {
    const uint8_t pattern[3] = { 0x55, 0x0F, 0xF0 };
    port_->BSRR = digitalPinToBitMask(dePin_) | (digitalPinToBitMask(rePin_) << 16);
    delayMicroseconds(5);
    flush();
    bool ok = true;
    for (uint8_t i = 0; i < 3; i++) {
      while (!(usart_->SR & USART_SR_TXE)) {}
      usart_->DR = pattern[i];
      const uint32_t start = micros();
      while (!(usart_->SR & USART_SR_RXNE) && micros() - start < 100) {}
      if (!(usart_->SR & USART_SR_RXNE) || (uint8_t)usart_->DR != pattern[i]) ok = false;
    }
    receive();
    return ok;
  }

  Reply transact(const uint8_t* tx, uint8_t txLen, uint8_t* rx, uint8_t rxLen)
  {
    const uint32_t cyclesPerUs = SystemCoreClock / 1000000;
    const uint32_t byteUs = (10u * 1000000u + ENCODER_BAUD - 1) / ENCODER_BAUD;
    const uint32_t timeout = (20u + rxLen * byteUs * 2u) * cyclesPerUs;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();  // the reply starts about 3 us after our last stop bit
    transmit();
    for (uint8_t i = 0; i < txLen; i++) {
      while (!(usart_->SR & USART_SR_TXE)) {}
      usart_->DR = tx[i];
    }
    while (!(usart_->SR & USART_SR_TC)) {}
    receive();
    flush();

    uint8_t n = 0;
    bool frameError = false;
    const uint32_t start = DWT->CYCCNT;
    while (n < rxLen) {
      const uint32_t sr = usart_->SR;
      if (sr & USART_SR_RXNE) {
        if (sr & (USART_SR_FE | USART_SR_NE | USART_SR_ORE)) frameError = true;
        rx[n++] = (uint8_t)usart_->DR;
      } else if (DWT->CYCCNT - start > timeout) {
        break;
      }
    }
    __set_PRIMASK(primask);

    if (n == 0) return Reply::Silent;
    if (n < rxLen || frameError || crc8(rx, rxLen - 1) != rx[rxLen - 1] || rx[0] != tx[0]) {
      return Reply::Corrupt;
    }
    return Reply::Good;
  }

  // pos32 is scaled so that 2^32 is one turn, for 24- and 25-bit formats.
  Reply readPosition(uint32_t& pos32)
  {
    uint8_t rx[7];
    const uint8_t request = format25_ ? 0xA2 : 0x02;
    const Reply r = transact(&request, 1, rx, format25_ ? 7 : 6);
    if (r != Reply::Good) return r;
    if (rx[1] & 0x10) return Reply::Corrupt;  // encoder counting error
    if (format25_) {
      pos32 = (uint32_t)rx[2] | (uint32_t)rx[3] << 8 | (uint32_t)rx[4] << 16 | (uint32_t)rx[5] << 24;
    } else {
      pos32 = ((uint32_t)rx[2] | (uint32_t)rx[3] << 8 | (uint32_t)rx[4] << 16) << 8;
    }
    return Reply::Good;
  }

  bool memRead(uint8_t addr, uint8_t& value)
  {
    uint8_t tx[3] = { 0xEA, addr, 0 }, rx[4];
    tx[2] = crc8(tx, 2);
    if (transact(tx, 3, rx, 4) != Reply::Good || (rx[1] & 0x7F) != addr) return false;
    value = rx[2];
    return true;
  }

  // Selecting a register page. Nothing is programmed into the encoder.
  bool setPage(uint8_t page)
  {
    uint8_t tx[4] = { 0x32, 0x7F, page, 0 }, rx[4];
    tx[3] = crc8(tx, 3);
    if (transact(tx, 4, rx, 4) != Reply::Good || rx[2] != page) return false;
    delay(18);
    return true;
  }

  const char* name_;
  PortUart serial_;
  uint32_t rePin_, dePin_;
  USART_TypeDef* usart_;
  IRQn_Type irq_;
  GPIO_TypeDef* port_ = nullptr;
  uint32_t mask_ = 0;
  bool format25_ = false;  // the mount's encoders are set to 24-bit
  bool connected_ = false;
};

//             name    RX    TX    RE    DE
Channel ra ("RA   ", PA3,  PA2,  PB4,  PB5,  USART2, USART2_IRQn);
Channel dec("Dec  ", PB7,  PB6,  PC4,  PC9,  USART1, USART1_IRQn);

void setup()
{
  pinMode(PIN_EN_GATE, OUTPUT);
  digitalWrite(PIN_EN_GATE, LOW);

  Serial.begin(115200);
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  ra.setup();
  dec.setup();
  delay(500);  // encoder start-up time
  ra.connect();
  dec.connect();
}

void loop()
{
  ra.report(Serial);
  dec.report(Serial);
  Serial.println();
  delay(1000);
}
