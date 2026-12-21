#include "AR49.h"
#include "mks_odrive_mini.h"

uint8_t ar49::crc8(const uint8_t* data, size_t len)
{
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int j = 0; j < 8; j++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x01) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

AR49::AR49(uint32_t rxPin, uint32_t txPin, uint32_t rePin, uint32_t dePin, uint32_t baud)
  : serial_(rxPin, txPin), rePin_(rePin), dePin_(dePin), baud_(baud)
{
}

// UART, pin and clock registers, to prove the setup on the chip itself.
static void printRegs(Print& out, const __FlashStringHelper* when)
{
  const uint32_t moder = GPIOA->MODER, afr = GPIOA->AFR[0], otyper = GPIOA->OTYPER;
  const uint32_t pupdr = GPIOA->PUPDR, idr = GPIOA->IDR, odr = GPIOA->ODR;
  const uint32_t sr = RS485_USART->SR;
  out.print(F("Registers ")); out.println(when);
  for (uint8_t pin = 2; pin <= 3; pin++) {
    out.print(F("  PA")); out.print(pin);
    out.print(F(" mode=")); out.print((moder >> (2 * pin)) & 3);
    out.print(F(" AF=")); out.print((afr >> (4 * pin)) & 15);
    out.print(F(" opendrain=")); out.print((otyper >> pin) & 1);
    out.print(F(" pull=")); out.print((pupdr >> (2 * pin)) & 3);
    out.print(F(" in=")); out.print((idr >> pin) & 1);
    out.print(F(" out=")); out.print((odr >> pin) & 1);
    out.println(F("  (want mode=2 AF=7 opendrain=0)"));
  }
  const uint32_t cr1 = RS485_USART->CR1;
  out.print(F("  USART2 clock=")); out.print((RCC->APB1ENR & RCC_APB1ENR_USART2EN) ? 1 : 0);
  out.print(F(" UE=")); out.print((cr1 & USART_CR1_UE) ? 1 : 0);
  out.print(F(" TE=")); out.print((cr1 & USART_CR1_TE) ? 1 : 0);
  out.print(F(" RE=")); out.print((cr1 & USART_CR1_RE) ? 1 : 0);
  out.println(F("  (want all 1)"));
  out.print(F("  CR1=0x")); out.print(cr1, HEX);
  out.print(F(" CR2=0x")); out.print(RS485_USART->CR2, HEX);
  out.print(F(" CR3=0x")); out.print(RS485_USART->CR3, HEX);
  out.print(F(" BRR=0x")); out.print(RS485_USART->BRR, HEX);
  out.print(F(" SR=0x")); out.println(sr, HEX);
  out.print(F("  SYSCLK=")); out.print(SystemCoreClock);
  out.print(F(" PCLK1=")); out.println(HAL_RCC_GetPCLK1Freq());
}

bool AR49::begin(Print* log)
{
  pinMode(rePin_, OUTPUT);
  pinMode(dePin_, OUTPUT);
  // Drive /RE and DE with one BSRR write so the bus turns around in a single
  // cycle (the AR49 answers ~3 us after our last stop bit).
  dirPort_ = RS485_DIR_PORT;
  dirMask_ = RS485_DIR_MASK;
  receiveMode();

  // Let HardwareSerial set up pins, clock and baud rate, then take the
  // interrupt away from it: transactions below poll the USART registers
  // directly with interrupts off, so a 4 us byte time at 2.5 Mb/s can never
  // be missed because some other ISR (USB, SysTick) ran.
  serial_.begin(baud_, SERIAL_8N1);
  HAL_NVIC_DisableIRQ(RS485_USART_IRQn);
  if (log) printRegs(*log, F("after UART begin:"));

  // Cycle counter for microsecond timeouts with interrupts disabled.
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  cyclesPerUs_ = SystemCoreClock / 1000000;

  delay(500);  // AR49 initialization time after power up

  uint8_t cfg = 0;
  bool ok = setPage(ar49::PAGE_CONFIG) && memRead(ar49::REG_RS485_CFG, cfg);
  if (ok) {
    format25_ = cfg & ar49::RS485_CFG_25BIT;
    if (log) {
      log->print(F("AR49 RS-485 config 0x"));
      log->print(cfg, HEX);
      log->print(F(": "));
      log->print(resolutionBits());
      log->print(F("-bit, "));
      const uint8_t b = (cfg >> 3) & 0x03;
      log->print(b == 0 ? F("2.5") : b == 2 ? F("5") : b == 3 ? F("10") : F("?"));
      log->print(F(" Mb/s, address "));
      log->println(cfg & 0x07, BIN);
    }
  } else if (log) {
    log->println(F("AR49 did not answer. Check wiring, RE/DE and baud rate."));
  }
  setPage(ar49::PAGE_SYSTEM);
  return ok;
}

bool AR49::transact(const uint8_t* tx, uint8_t txLen, uint8_t* rx, uint8_t rxLen)
{
  USART_TypeDef* u = RS485_USART;
  // 10 bits per frame; allow the encoder's ~3 us turnaround plus margin.
  const uint32_t byteUs = (10u * 1000000u + baud_ - 1) / baud_;
  const uint32_t timeoutCycles = (20u + rxLen * byteUs * 2u) * cyclesPerUs_;

  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  transmitMode();   // /RE high (receiver off), DE high (driver on)
  for (uint8_t i = 0; i < txLen; i++) {
    while (!(u->SR & USART_SR_TXE)) {}
    u->DR = tx[i];
  }
  while (!(u->SR & USART_SR_TC)) {}
  receiveMode();

  // Drop anything picked up while the receiver was off (also clears ORE/FE).
  while (u->SR & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
    (void)u->DR;
  }

  uint8_t n = 0;
  bool frameErr = false;
  const uint32_t start = DWT->CYCCNT;
  while (n < rxLen) {
    const uint32_t sr = u->SR;
    if (sr & USART_SR_RXNE) {
      if (sr & (USART_SR_FE | USART_SR_NE | USART_SR_ORE)) frameErr = true;
      rx[n++] = (uint8_t)u->DR;
    } else if (DWT->CYCCNT - start > timeoutCycles) {
      break;
    }
  }

  __set_PRIMASK(primask);

  if (n < rxLen) { stats_.timeouts++; return false; }
  if (frameErr) { stats_.frameErrors++; return false; }
  if (ar49::crc8(rx, rxLen - 1) != rx[rxLen - 1]) { stats_.crcErrors++; return false; }
  if (rx[0] != tx[0]) { stats_.echoErrors++; return false; }
  return true;
}

bool AR49::readPosition(uint32_t& pos32, uint8_t* sf, bool acceptFlagged)
{
  uint8_t rx[7];
  const uint8_t cf = format25_ ? ar49::CF_READ_ID4 : ar49::CF_READ_ID0;
  const uint8_t len = format25_ ? 7 : 6;
  if (!transact(&cf, 1, rx, len)) return false;

  stats_.lastSF = rx[1];
  if (sf) *sf = rx[1];
  if (rx[1] & ar49::SF_EA0) {
    stats_.sfErrors++;
    if (!acceptFlagged) return false;
  }

  if (format25_) {
    // ABS0..ABS3, LSB first; the low 7 bits of ABS0 are always 0, so this is
    // already the 25-bit position scaled to 32 bits.
    pos32 = (uint32_t)rx[2] | (uint32_t)rx[3] << 8 | (uint32_t)rx[4] << 16 | (uint32_t)rx[5] << 24;
  } else {
    pos32 = ((uint32_t)rx[2] | (uint32_t)rx[3] << 8 | (uint32_t)rx[4] << 16) << 8;
  }
  stats_.ok++;
  return true;
}

bool AR49::memRead(uint8_t addr, uint8_t& value, bool* busy)
{
  uint8_t tx[3] = { ar49::CF_MEM_READ, (uint8_t)(addr & 0x7F), 0 };
  tx[2] = ar49::crc8(tx, 2);
  uint8_t rx[4];
  if (!transact(tx, 3, rx, 4)) return false;
  if ((rx[1] & 0x7F) != (addr & 0x7F)) { stats_.echoErrors++; return false; }
  if (busy) *busy = rx[1] & ar49::ADF_BUSY;
  value = rx[2];
  stats_.ok++;
  return true;
}

bool AR49::memWrite(uint8_t addr, uint8_t value)
{
  uint8_t tx[4] = { ar49::CF_MEM_WRITE, (uint8_t)(addr & 0x7F), value, 0 };
  tx[3] = ar49::crc8(tx, 3);
  uint8_t rx[4];
  if (!transact(tx, 4, rx, 4)) return false;
  if ((rx[1] & 0x7F) != (addr & 0x7F) || rx[2] != value) { stats_.echoErrors++; return false; }
  stats_.ok++;
  return true;
}

bool AR49::setPage(uint8_t page)
{
  if (!memWrite(ar49::REG_PAGE, page)) return false;
  delay(ar49::PAGE_SWITCH_MS);
  page_ = page;
  return true;
}

void AR49::printStats(Print& out) const
{
  out.print(F("RS-485 ok=")); out.print(stats_.ok);
  out.print(F(" timeout=")); out.print(stats_.timeouts);
  out.print(F(" crc=")); out.print(stats_.crcErrors);
  out.print(F(" frame=")); out.print(stats_.frameErrors);
  out.print(F(" echo=")); out.print(stats_.echoErrors);
  out.print(F(" countErr=")); out.print(stats_.sfErrors);
  out.print(F(" lastSF=0x")); out.println(stats_.lastSF, HEX);
}

// Raw transfer for diagnose(): sends tx, then collects whatever arrives until
// the timeout. With loopback the receiver stays on while the driver is on.
static uint8_t rawExchange(const uint8_t* tx, uint8_t txLen, uint8_t* rx, uint8_t rxMax,
                           bool loopback, uint8_t& errFlags)
{
  USART_TypeDef* u = RS485_USART;
  const uint32_t re = digitalPinToBitMask(PIN_RS485_RE);
  const uint32_t de = digitalPinToBitMask(PIN_RS485_DE);
  const uint32_t limit = 200u * (SystemCoreClock / 1000000);
  uint8_t n = 0, sent = 0;
  bool turned = loopback;
  errFlags = 0;

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  RS485_DIR_PORT->BSRR = loopback ? (de | (re << 16)) : (de | re);
  delayMicroseconds(5);
  while (u->SR & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) (void)u->DR;

  uint32_t start = DWT->CYCCNT;
  while (DWT->CYCCNT - start < limit) {
    const uint32_t sr = u->SR;
    if (sent < txLen) {
      if (sr & USART_SR_TXE) { u->DR = tx[sent++]; start = DWT->CYCCNT; }
    } else if (!turned && (sr & USART_SR_TC)) {
      RS485_DIR_PORT->BSRR = (de | re) << 16;
      while (u->SR & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) (void)u->DR;
      turned = true;
      start = DWT->CYCCNT;
      continue;
    }
    if (turned && (sr & USART_SR_RXNE)) {
      errFlags |= sr & (USART_SR_FE | USART_SR_NE | USART_SR_ORE);
      const uint8_t b = (uint8_t)u->DR;
      if (n < rxMax) rx[n++] = b;
    }
  }
  RS485_DIR_PORT->BSRR = (de | re) << 16;
  __set_PRIMASK(primask);
  return n;
}

static void printRaw(Print& out, const uint8_t* rx, uint8_t n, uint8_t errFlags)
{
  out.print(n); out.print(F(" bytes:"));
  for (uint8_t i = 0; i < n; i++) { out.print(rx[i] < 0x10 ? F(" 0") : F(" ")); out.print(rx[i], HEX); }
  if (errFlags) { out.print(F("  UART errors 0x")); out.print(errFlags, HEX); }
  out.println();
}

// Hands the TX pin from the USART to plain GPIO output and back.
static const uint32_t TX_MASK = 1u << 2;  // PA2
static const uint32_t RX_MASK = 1u << 3;  // PA3
static_assert(PIN_RS485_TX == PA2 && PIN_RS485_RX == PA3, "update TX_MASK / RX_MASK");
static void txAsGpio()
{
  LL_GPIO_SetOutputPin(GPIOA, TX_MASK);
  LL_GPIO_SetPinMode(GPIOA, TX_MASK, LL_GPIO_MODE_OUTPUT);
}
static void txAsUart()
{
  LL_GPIO_SetOutputPin(GPIOA, TX_MASK);
  LL_GPIO_SetPinMode(GPIOA, TX_MASK, LL_GPIO_MODE_ALTERNATE);
}

void AR49::togglePins(Print& out)
{
  out.println(F("TX, DE and /RE switch together. Measure each against GND."));
  txAsGpio();
  for (uint8_t i = 0; i < 6; i++) {
    LL_GPIO_ResetOutputPin(GPIOA, TX_MASK);
    receiveMode();
    out.println(F("  LOW  (0 V)"));
    delay(2000);
    LL_GPIO_SetOutputPin(GPIOA, TX_MASK);
    transmitMode();
    out.println(F("  HIGH (3.3 V)"));
    delay(2000);
  }
  receiveMode();
  txAsUart();
  out.println(F("done"));
}

void AR49::diagnose(Print& out)
{
  uint8_t rx[16], err, n;
  printRegs(out, F("now:"));

  // 1. Receive mode, bus idle. Pull RX down, then up: if it follows the pull,
  //    nothing is driving RO.
  receiveMode();
  const uint32_t rxPos = STM_PIN(digitalPinToPinName(PIN_RS485_RX));
  GPIO_TypeDef* rxPort = get_GPIO_Port(STM_PORT(digitalPinToPinName(PIN_RS485_RX)));
  LL_GPIO_SetPinPull(rxPort, 1u << rxPos, LL_GPIO_PULL_DOWN);
  delay(2);
  const bool withDown = rxPort->IDR & (1u << rxPos);
  LL_GPIO_SetPinPull(rxPort, 1u << rxPos, LL_GPIO_PULL_UP);
  delay(2);
  const bool withUp = rxPort->IDR & (1u << rxPos);
  out.print(F("1. RO when idle: "));
  if (withDown && withUp) out.println(F("driven high (normal)"));
  else if (!withDown && !withUp) out.println(F("driven low (A/B reversed?)"));
  else out.println(F("not driven (RO wire, /RE wire or transceiver power?)"));

  // 2. Loopback. None of these bytes carries the 010 sync code, so the encoder
  //    ignores them.
  const uint8_t pattern[3] = { 0x55, 0x0F, 0xF0 };
  n = rawExchange(pattern, 3, rx, sizeof(rx), true, err);
  out.print(F("2. Loopback, sent 55 0F F0: "));
  printRaw(out, rx, n, err);
  out.println(n == 3 && memcmp(rx, pattern, 3) == 0 ? F("   PASS") : F("   FAIL"));

  // Same path at DC: drive TX as a plain output, driver and receiver both on.
  // Each level is read back against the opposite pull resistor.
  bool txBack[2], rxSees[2];
  digitalWrite(dePin_, HIGH);
  digitalWrite(rePin_, LOW);
  txAsGpio();
  for (uint8_t level = 0; level < 2; level++) {
    const uint32_t pull = level ? LL_GPIO_PULL_DOWN : LL_GPIO_PULL_UP;
    LL_GPIO_SetPinPull(GPIOA, TX_MASK, pull);
    LL_GPIO_SetPinPull(GPIOA, RX_MASK, pull);
    if (level) LL_GPIO_SetOutputPin(GPIOA, TX_MASK); else LL_GPIO_ResetOutputPin(GPIOA, TX_MASK);
    delay(2);
    txBack[level] = GPIOA->IDR & TX_MASK;
    rxSees[level] = GPIOA->IDR & RX_MASK;
  }
  LL_GPIO_SetPinPull(GPIOA, TX_MASK, LL_GPIO_PULL_UP);
  LL_GPIO_SetPinPull(GPIOA, RX_MASK, LL_GPIO_PULL_UP);
  txAsUart();
  receiveMode();
  out.print(F("   Slow test, TX low/high: TX pin reads "));
  out.print(txBack[0]); out.print('/'); out.print(txBack[1]);
  out.print(F(", RX pin reads ")); out.print(rxSees[0]); out.print('/'); out.print(rxSees[1]);
  out.println(F(" (0/1 is right)"));

  // 3. Read-only requests, raw replies.
  const uint8_t req[3] = { ar49::CF_READ_ID0, ar49::CF_READ_ID2, ar49::CF_READ_ID4 };
  for (uint8_t i = 0; i < 3; i++) {
    n = rawExchange(&req[i], 1, rx, sizeof(rx), false, err);
    out.print(F("3. Request 0x")); if (req[i] < 0x10) out.print('0');
    out.print(req[i], HEX); out.print(F(": "));
    printRaw(out, rx, n, err);
    delay(2);
  }
}

// ---- Pin finder: which MCU pins are joined to PA2 / PA3? ----
// Pins that may be read with a weak pull. Left out on purpose, never touched:
//   motor 0 gates PA8-10 PB13-15, EN_GATE PB12, DRV8301 nCS PC13, nFAULT PD2,
//   motor 1 gates PA7 PB0 PB1 PC6-8, brake resistor gates PB10 PB11,
//   USB PA11/12, SWD PA13/14, crystal PH0/1.
struct ScanPort { GPIO_TypeDef* port; char name; uint32_t mask; };
static const ScanPort SCAN[3] = {
  { GPIOA, 'A', 0x807F },  // 0-6, 15
  { GPIOB, 'B', 0x03FC },  // 2-9
  { GPIOC, 'C', 0xDE3F },  // 0-5, 9-12, 14, 15
};
static_assert((0x807F & 0x7F80) == 0 && (0x03FC & 0xFC03) == 0 && (0xDE3F & 0x21C0) == 0,
              "scan mask touches a protected pin");

static const char* pinNote(char port, uint8_t pin)
{
  if (port == 'A') switch (pin) {
    case 0: return "GPIO_1"; case 1: return "GPIO_2";
    case 2: return "GPIO_3, TX"; case 3: return "GPIO_4, RX";
  }
  if (port == 'B') switch (pin) { case 4: return "M0_ENC_A, /RE"; case 5: return "M0_ENC_B, DE"; }
  if (port == 'C' && pin == 9) return "M0_ENC_Z";
  return "";
}

// Drive one port A pin low/high; every other scanned pin is an input pulled the
// opposite way, so only a pin really joined to the driven one can follow it.
static void scanFrom(Print& out, uint8_t drivePin)
{
  const uint32_t drive = 1u << drivePin;
  uint32_t moder[3], pupdr[3], follows[3];
  const uint32_t odrA = GPIOA->ODR & drive;
  for (uint8_t p = 0; p < 3; p++) {
    moder[p] = SCAN[p].port->MODER;
    pupdr[p] = SCAN[p].port->PUPDR;
    follows[p] = SCAN[p].mask;
    for (uint8_t i = 0; i < 16; i++) {
      if (SCAN[p].mask & (1u << i)) LL_GPIO_SetPinMode(SCAN[p].port, 1u << i, LL_GPIO_MODE_INPUT);
    }
  }
  follows[0] &= ~drive;

  bool held = false, heldLevel = false;
  for (uint8_t step = 0; step < 6 && !held; step++) {
    const bool level = step & 1;
    for (uint8_t p = 0; p < 3; p++) {
      for (uint8_t i = 0; i < 16; i++) {
        if (SCAN[p].mask & (1u << i)) {
          LL_GPIO_SetPinPull(SCAN[p].port, 1u << i, level ? LL_GPIO_PULL_DOWN : LL_GPIO_PULL_UP);
        }
      }
    }
    GPIOA->BSRR = level ? drive : drive << 16;
    LL_GPIO_SetPinMode(GPIOA, drive, LL_GPIO_MODE_OUTPUT);
    delayMicroseconds(20);
    if ((bool)(GPIOA->IDR & drive) != level) {  // shorted to a rail: let go at once
      LL_GPIO_SetPinMode(GPIOA, drive, LL_GPIO_MODE_INPUT);
      held = true;
      heldLevel = !level;
      break;
    }
    delay(20);  // lets RC-filtered analog inputs settle
    for (uint8_t p = 0; p < 3; p++) {
      const uint32_t in = SCAN[p].port->IDR;
      follows[p] &= level ? in : ~in;
    }
  }

  // Put back exactly the fields that were changed.
  LL_GPIO_SetPinMode(GPIOA, drive, LL_GPIO_MODE_INPUT);
  GPIOA->BSRR = odrA ? drive : drive << 16;
  for (uint8_t p = 0; p < 3; p++) {
    for (uint8_t i = 0; i < 16; i++) {
      if (!(SCAN[p].mask & (1u << i))) continue;
      LL_GPIO_SetPinPull(SCAN[p].port, 1u << i, (pupdr[p] >> (2 * i)) & 3u);
      LL_GPIO_SetPinMode(SCAN[p].port, 1u << i, (moder[p] >> (2 * i)) & 3u);
    }
  }

  out.print(F("Driving PA")); out.print(drivePin);
  out.print(F(" (")); out.print(pinNote('A', drivePin)); out.print(F("): "));
  if (held) {
    out.println(heldLevel ? F("held HIGH by something outside the chip")
                          : F("held LOW by something outside the chip"));
    return;
  }
  bool any = false;
  for (uint8_t p = 0; p < 3; p++) {
    for (uint8_t i = 0; i < 16; i++) {
      if (!(follows[p] & (1u << i))) continue;
      out.print(any ? F(", P") : F("joined to P")); any = true;
      out.print(SCAN[p].name); out.print(i);
      const char* note = pinNote(SCAN[p].name, i);
      if (*note) { out.print(F(" (")); out.print(note); out.print(')'); }
    }
  }
  out.println(any ? F("") : F("no other pin follows"));
}

void AR49::findPins(Print& out)
{
  out.println(F("Pin finder (DI and RO must be unplugged)"));
  scanFrom(out, 3);
  scanFrom(out, 2);
  receiveMode();
}

// ---- Link test ----
// Send one byte with DE switched exactly as in normal use, but with the
// receiver left on, so our own request shows up followed by any reply.
static uint8_t watchRequest(uint8_t req, uint8_t* rx, uint8_t rxMax, uint32_t& deCycles)
{
  USART_TypeDef* u = RS485_USART;
  const uint32_t re = digitalPinToBitMask(PIN_RS485_RE);
  const uint32_t de = digitalPinToBitMask(PIN_RS485_DE);
  const uint32_t limit = 2000u * (SystemCoreClock / 1000000);
  uint8_t n = 0;
  bool released = false;

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  RS485_DIR_PORT->BSRR = de | (re << 16);
  delayMicroseconds(5);
  while (u->SR & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) (void)u->DR;
  (void)u->SR;            // SR read + DR write clears TC
  u->DR = req;
  uint32_t start = DWT->CYCCNT;
  while (DWT->CYCCNT - start < limit) {
    const uint32_t sr = u->SR;
    if (!released && (sr & USART_SR_TC)) {
      RS485_DIR_PORT->BSRR = de << 16;
      deCycles = DWT->CYCCNT - start;
      released = true;
      start = DWT->CYCCNT;
    }
    if (sr & USART_SR_RXNE) {
      const uint8_t b = (uint8_t)u->DR;
      if (n < rxMax) rx[n++] = b;
    }
  }
  RS485_DIR_PORT->BSRR = (de | re) << 16;
  __set_PRIMASK(primask);
  return n;
}

// Bit-bang one frame, then count falling edges on RX for 2 ms. This needs no
// matching baud rate on the receive side, so any reply at all is noticed.
// TX must already be a GPIO. Returns the edge count; firstCycles = first edge.
static uint32_t pokeAndListen(uint8_t req, uint32_t bitRate, uint32_t& firstCycles)
{
  const uint32_t re = digitalPinToBitMask(PIN_RS485_RE);
  const uint32_t de = digitalPinToBitMask(PIN_RS485_DE);
  const uint32_t bitQ8 = (uint32_t)(((uint64_t)SystemCoreClock << 8) / bitRate);
  const uint32_t limit = 2000u * (SystemCoreClock / 1000000);
  uint32_t word[10];
  const uint16_t frame = 0x200u | ((uint16_t)req << 1);  // start 0, LSB first, stop 1
  for (uint8_t i = 0; i < 10; i++) word[i] = (frame >> i) & 1 ? TX_MASK : TX_MASK << 16;

  uint32_t edges = 0;
  firstCycles = 0;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  RS485_DIR_PORT->BSRR = de | (re << 16);
  delayMicroseconds(5);
  const uint32_t t0 = DWT->CYCCNT + 200;
  for (uint8_t i = 0; i < 10; i++) {
    const uint32_t due = t0 + ((bitQ8 * i) >> 8);
    while ((int32_t)(DWT->CYCCNT - due) < 0) {}
    GPIOA->BSRR = word[i];
  }
  const uint32_t end = t0 + ((bitQ8 * 10) >> 8);
  while ((int32_t)(DWT->CYCCNT - end) < 0) {}
  RS485_DIR_PORT->BSRR = de << 16;
  bool last = true;
  while (DWT->CYCCNT - end < limit) {
    const bool now = GPIOA->IDR & RX_MASK;
    if (last && !now) {
      if (!edges) firstCycles = DWT->CYCCNT - end;
      edges++;
    }
    last = now;
  }
  __set_PRIMASK(primask);
  return edges;
}

void AR49::linkTest(Print& out)
{
  uint8_t rx[16];
  const uint32_t perUs = SystemCoreClock / 1000000;
  out.println(F("Link test (position / ID reads only)"));
  const uint8_t req[3] = { ar49::CF_READ_ID0, ar49::CF_READ_ID2, ar49::CF_READ_ID4 };
  for (uint8_t i = 0; i < 3; i++) {
    uint32_t deCycles = 0;
    const uint8_t n = watchRequest(req[i], rx, sizeof(rx), deCycles);
    out.print(F("  sent 0x")); out.print(req[i], HEX);
    out.print(F(", driver on ")); out.print((float)deCycles / perUs, 2);
    out.print(F(" us (want ~4), on the bus:"));
    for (uint8_t k = 0; k < n; k++) { out.print(' '); out.print(rx[k], HEX); }
    out.println(n == 0 ? F(" nothing") : n == 1 ? F("  (our request only)") : F("  (REPLY)"));
    delay(2);
  }

  // Encoder ID read (data ID 2) for each sync code and two baud rates. ID 2 is
  // valid in both the 24-bit and 25-bit formats; ID 0 is not listed for 25-bit
  // (AN102 tables 39, 40). Bit 7 is parity; AN102 only gives it for sync code
  // 010, so try both. 10 Mb/s is beyond the MAX485.
  static const uint32_t rates[2] = { 2500000, 5000000 };
  txAsGpio();
  for (uint8_t r = 0; r < 2; r++) {
    for (uint8_t k2 = 0; k2 < 16; k2++) {
      const uint8_t request = (k2 & 1 ? 0x10 : 0x90) | (k2 >> 1);
      uint32_t best = 0, first = 0;
      for (uint8_t k = 0; k < 5; k++) {
        uint32_t f;
        const uint32_t e = pokeAndListen(request, rates[r], f);
        if (e > best) { best = e; first = f; }
        delay(2);
      }
      out.print(F("  ")); out.print(rates[r] / 1e6f, 1);
      out.print(F(" Mb/s, request 0x")); out.print(request, HEX);
      if (best) {
        out.print(F(": REPLY, ")); out.print(best);
        out.print(F(" edges, first after ")); out.print((float)first / perUs, 2); out.println(F(" us"));
      } else {
        out.println(F(": silent"));
      }
    }
  }
  txAsUart();
  receiveMode();
  while (RS485_USART->SR & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) (void)RS485_USART->DR;
}

void AR49::init()
{
  // begin() must have been called already; this just primes SimpleFOC's state.
  Sensor::init();
}

float AR49::getSensorAngle()
{
  uint32_t pos;
  if (readPosition(pos)) {
    lastPos_ = pos;
    lastAngle_ = (float)((double)pos * (_2PI / 4294967296.0));
  }
  return lastAngle_;  // on a failed read, hold the last good angle
}
