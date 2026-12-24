#include "Ar49.h"
#include "config.h"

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

// Polled transfer, only used by begin().
bool Ar49::transact(const uint8_t* tx, uint8_t txLen, uint8_t* rx, uint8_t rxLen)
{
  USART_TypeDef* u = p_.usart;
  const uint32_t timeout = 100u * (SystemCoreClock / 1000000);
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  transmit();
  for (uint8_t i = 0; i < txLen; i++) {
    while (!(u->SR & USART_SR_TXE)) {}
    u->DR = tx[i];
  }
  while (!(u->SR & USART_SR_TC)) {}
  receive();
  while (u->SR & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) (void)u->DR;
  uint8_t n = 0;
  const uint32_t start = DWT->CYCCNT;
  while (n < rxLen && DWT->CYCCNT - start < timeout) {
    if (u->SR & USART_SR_RXNE) rx[n++] = (uint8_t)u->DR;
  }
  __set_PRIMASK(primask);
  return n == rxLen && crc8(rx, rxLen - 1) == rx[rxLen - 1] && rx[0] == tx[0];
}

bool Ar49::setPage(uint8_t page)
{
  uint8_t tx[4] = { 0x32, 0x7F, page, 0 }, rx[4];
  tx[3] = crc8(tx, 3);
  if (!transact(tx, 4, rx, 4) || rx[2] != page) return false;
  delay(18);
  return true;
}

bool Ar49::begin()
{
  pinMode(p_.re, OUTPUT);
  pinMode(p_.de, OUTPUT);
  dirPort_ = digitalPinToPort(p_.re);
  dirMask_ = digitalPinToBitMask(p_.re) | digitalPinToBitMask(p_.de);
  receive();
  min_elapsed_time = 0.00005f;                // readings are 100 us apart
  serial_.begin(ENCODER_BAUD, SERIAL_8N1);   // pins, clock, baud rate
  HAL_NVIC_DisableIRQ(p_.irq);
  p_.usart->CR1 &= ~(USART_CR1_RXNEIE | USART_CR1_PEIE | USART_CR1_TXEIE | USART_CR1_TCIE);
  p_.usart->CR3 &= ~USART_CR3_EIE;
  delay(500);                                 // encoder start-up time

  // Page 7, register 0x1D: bit 6 set means 25-bit positions.
  uint8_t tx[3] = { 0xEA, 0x1D, 0 }, rx[4];
  tx[2] = crc8(tx, 2);
  for (int attempt = 0; attempt < 3 && !configured_; attempt++) {
    if (setPage(7) && transact(tx, 3, rx, 4) && (rx[1] & 0x7F) == 0x1D) {
      format25_ = rx[2] & 0x40;
      configured_ = true;
    }
  }
  setPage(9);
  request_ = format25_ ? 0xA2 : 0x02;
  replyLen_ = format25_ ? 7 : 6;

  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();
  p_.dma->CR = 0;
  while (p_.dma->CR & DMA_SxCR_EN) {}
  p_.dma->FCR = 0;
  p_.dma->PAR = (uint32_t)&p_.usart->DR;
  p_.dma->CR = (p_.dmaChannel << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_PL_1;
  p_.usart->CR3 |= USART_CR3_DMAR;
  return configured_;
}

void Ar49::collect()
{
  if (!listening_) return;
  listening_ = false;
  const bool complete = p_.dma->NDTR == 0;
  p_.dma->CR &= ~DMA_SxCR_EN;
  if (!complete) { silent_++; return; }

  if (buf_[0] != request_ || crc8(buf_, replyLen_ - 1) != buf_[replyLen_ - 1] || (buf_[1] & 0x10)) {
    corrupt_++;
    return;
  }
  uint32_t pos = (uint32_t)buf_[2] | (uint32_t)buf_[3] << 8 | (uint32_t)buf_[4] << 16;
  pos = format25_ ? pos | (uint32_t)buf_[5] << 24 : pos << 8;

  if (!have_) {
    cont_ = pos;
    have_ = true;
  } else {
    const int32_t d = (int32_t)(pos - last_);
    // The encoder's CRC is weak, so also reject impossible jumps (5.6 degrees
    // between readings), unless readings were missing for a while.
    if ((d > (1 << 26) || d < -(1 << 26)) && sentUs_ - stamp_ < ENCODER_STALE_US) {
      corrupt_++;
      return;
    }
    cont_ += d;
  }
  last_ = pos;
  stamp_ = sentUs_;
  good_++;
}

void Ar49::send()
{
  for (int i = 0; i < 100 && (p_.dma->CR & DMA_SxCR_EN); i++) {}
  *p_.dmaClear = p_.dmaClearMask;
  transmit();
  (void)p_.usart->SR;            // SR read then DR write clears TC
  p_.usart->DR = request_;
  sentUs_ = micros();
}

void Ar49::listen()
{
  for (int i = 0; i < 2000 && !(p_.usart->SR & USART_SR_TC); i++) {}
  receive();
  (void)p_.usart->SR;
  (void)p_.usart->DR;
  p_.dma->M0AR = (uint32_t)buf_;
  p_.dma->NDTR = replyLen_;
  p_.dma->CR |= DMA_SxCR_EN;
  listening_ = true;
}

int64_t Ar49::position() const
{
  noInterrupts();
  const int64_t c = cont_;
  interrupts();
  return c;
}

bool Ar49::fresh() const
{
  noInterrupts();
  const bool ok = have_ && micros() - stamp_ < ENCODER_STALE_US;
  interrupts();
  return ok;
}

void Ar49::update()
{
  noInterrupts();
  const int64_t c = cont_;
  const uint32_t t = stamp_;
  interrupts();
  full_rotations = (int32_t)(c >> 32);
  angle_prev = (float)(uint32_t)c * (_2PI / 4294967296.0f);
  angle_prev_ts = t;
}

void Ar49::init()
{
  update();
  vel_angle_prev = angle_prev;
  vel_full_rotations = full_rotations;
  vel_angle_prev_ts = angle_prev_ts;
}

float Ar49::getSensorAngle()
{
  return (float)(uint32_t)position() * (_2PI / 4294967296.0f);
}
