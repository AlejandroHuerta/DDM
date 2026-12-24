#include "Power.h"
#include <drivers/hardware_specific/stm32/stm32_mcu.h>

extern ADC_HandleTypeDef hadc[];   // SimpleFOC's handles; its ADC_IRQHandler serves them

static PowerStage* self = nullptr;

static constexpr uint8_t DRV_STATUS1 = 0, DRV_CTRL1 = 2, DRV_CTRL2 = 3;
// Control 1: 1.7 A gate drive, 6 PWM inputs, latched shutdown when a FET drops
// more than 0.060 V, the lowest setting. Second line of defence.
static constexpr uint16_t CTRL1 = (1u << 4);
// Control 2: amplifier gain 80; bits 4 and 5 short the amp inputs for zeroing.
static constexpr uint16_t CTRL2 = (3u << 2);
static constexpr uint16_t CTRL2_ZERO = CTRL2 | (1u << 4) | (1u << 5);

static constexpr float ADC_TO_V = 3.3f / 4096.0f;
static constexpr float VOLTS_PER_AMP = SHUNT_OHMS * SHUNT_GAIN;

// ---------------------------------------------------------------- ADC

bool ShuntSense::begin(ADC_HandleTypeDef* h)
{
  handle = h;
  pinMode(pinB_, INPUT_ANALOG);
  pinMode(pinC_, INPUT_ANALOG);
  if (adc == ADC1) __HAL_RCC_ADC1_CLK_ENABLE(); else __HAL_RCC_ADC2_CLK_ENABLE();
  h->Instance = adc;
  h->Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  h->Init.Resolution = ADC_RESOLUTION_12B;
  h->Init.ScanConvMode = ENABLE;
  h->Init.ContinuousConvMode = DISABLE;
  h->Init.DiscontinuousConvMode = DISABLE;
  h->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  h->Init.ExternalTrigConv = ADC_SOFTWARE_START;
  h->Init.DataAlign = ADC_DATAALIGN_RIGHT;
  h->Init.NbrOfConversion = 1;
  h->Init.DMAContinuousRequests = DISABLE;
  h->Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(h) != HAL_OK) return false;

  ADC_InjectionConfTypeDef c = {};
  c.InjectedNbrOfConversion = 2;
  c.InjectedSamplingTime = ADC_SAMPLETIME_3CYCLES;
  c.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONVEDGE_RISING;
  c.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJECCONV_T1_TRGO;
  c.AutoInjectedConv = DISABLE;
  c.InjectedDiscontinuousConvMode = DISABLE;
  c.InjectedOffset = 0;
  c.InjectedChannel = chB_;
  c.InjectedRank = 1;
  if (HAL_ADCEx_InjectedConfigChannel(h, &c) != HAL_OK) return false;
  c.InjectedChannel = chC_;
  c.InjectedRank = 2;
  if (HAL_ADCEx_InjectedConfigChannel(h, &c) != HAL_OK) return false;

  gain_b = gain_c = 1.0f / VOLTS_PER_AMP;
  offset_ib = offset_ic = 1.65f;
  return HAL_ADCEx_InjectedStart(h) == HAL_OK;
}

float ShuntSense::voltsB() const { return adc->JDR1 * ADC_TO_V; }
float ShuntSense::voltsC() const { return adc->JDR2 * ADC_TO_V; }

PhaseCurrent_s ShuntSense::getPhaseCurrents()
{
  PhaseCurrent_s i;
  i.b = (voltsB() - offset_ib) * gain_b;
  i.c = (voltsC() - offset_ic) * gain_c;
  i.a = -(i.b + i.c);
  return i;
}

// ---------------------------------------------------------------- setup

PowerStage::PowerStage()
  : m0(ADC1, PIN_M0_SO1, PIN_M0_SO2, ADC_CHANNEL_10, ADC_CHANNEL_11, PIN_M0_NCS),
    m1(ADC2, PIN_M1_SO1, PIN_M1_SO2, ADC_CHANNEL_13, ADC_CHANNEL_12, PIN_M1_NCS),
    spi_(PIN_DRV_MOSI, PIN_DRV_MISO, PIN_DRV_SCK) {}

static TIM_TypeDef* timerOf(BLDCDriver6PWM& d)
{
  return ((STM32DriverParams*)d.params)->timers_handle[0]->Instance;
}

// Start both timers together, with the update event (the ADC trigger) on every
// counter peak, where the low-side FETs conduct.
void PowerStage::syncTimers()
{
  __disable_irq();
  TIM1->CR1 &= ~TIM_CR1_CEN;
  TIM8->CR1 &= ~TIM_CR1_CEN;
  TIM1->SMCR = 0;
  TIM8->SMCR = 0;
  TIM1->RCR = 0;
  TIM8->RCR = 0;
  TIM1->EGR = TIM_EGR_UG;          // counter 0, counting up
  TIM8->EGR = TIM_EGR_UG;
  TIM1->CR1 |= TIM_CR1_CEN;
  TIM8->CR1 |= TIM_CR1_CEN;
  // Early in the up count, ask for one update per period. It takes effect at
  // the next event, the peak, and stays there.
  while ((TIM1->CR1 & TIM_CR1_DIR) || TIM1->CNT > TIM1->ARR / 2) {}
  TIM1->RCR = 1;
  TIM8->RCR = 1;
  __enable_irq();
}

bool PowerStage::begin(BLDCDriver6PWM& d0, BLDCDriver6PWM& d1, Print& out)
{
  self = this;
  drv0_ = &d0;
  drv1_ = &d1;
  pinMode(m0.nCS, OUTPUT);
  pinMode(m1.nCS, OUTPUT);
  digitalWrite(m0.nCS, HIGH);
  digitalWrite(m1.nCS, HIGH);
  spi_.begin();
  if (timerOf(d0) != TIM1 || timerOf(d1) != TIM8) {
    out.println(F("Motor PWM did not land on TIM1 and TIM8."));
    return false;
  }
  if (!m0.begin(&hadc[0]) || !m1.begin(&hadc[1])) {
    out.println(F("ADC setup failed."));
    return false;
  }
  LL_TIM_SetTriggerOutput(TIM1, LL_TIM_TRGO_UPDATE);
  syncTimers();
  HAL_NVIC_SetPriority(ADC_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(ADC_IRQn);
  ready_ = true;
  return true;
}

// A current sample taken at the wrong moment reads zero, and then neither the
// current loop nor the shutoff can see anything. So measure when it happens.
bool PowerStage::checkTiming(Print& out)
{
  const uint32_t arr = TIM1->ARR;
  if (TIM8->ARR != arr) { out.println(F("Timer periods differ.")); return false; }
  ShuntSense* senses[2] = { &m0, &m1 };
  for (ShuntSense* s : senses) {
    uint32_t previous = 0;
    for (int i = 0; i < 100; i++) {
      __disable_irq();
      __HAL_ADC_CLEAR_FLAG(s->handle, ADC_FLAG_JEOC);
      const uint32_t t0 = DWT->CYCCNT;
      while (!__HAL_ADC_GET_FLAG(s->handle, ADC_FLAG_JEOC) && DWT->CYCCNT - t0 < 20000) {}
      const uint32_t now = DWT->CYCCNT;
      const uint32_t c1 = TIM1->CNT, c8 = TIM8->CNT;
      const bool got = __HAL_ADC_GET_FLAG(s->handle, ADC_FLAG_JEOC);
      __HAL_ADC_CLEAR_FLAG(s->handle, ADC_FLAG_JEOC);
      uint32_t period = 0;
      if (got) {
        while (!__HAL_ADC_GET_FLAG(s->handle, ADC_FLAG_JEOC) && DWT->CYCCNT - now < 20000) {}
        period = DWT->CYCCNT - now;
      }
      __enable_irq();
      previous = period;
      const int32_t skew = (int32_t)c8 - (int32_t)c1;
      const bool atPeak = c1 > arr * 7 / 10 && c8 > arr * 7 / 10;
      const bool oncePerPeriod = period > arr * 2 * 9 / 10 && period < arr * 2 * 11 / 10;
      if (!got || !atPeak || !oncePerPeriod || skew > 100 || skew < -100) {
        out.print(F("Current sampling is mistimed: TIM1 ")); out.print(c1);
        out.print(F(" TIM8 ")); out.print(c8); out.print(F(" of ")); out.print(arr);
        out.print(F(", period ")); out.println(previous);
        return false;
      }
    }
  }
  return true;
}

// ---------------------------------------------------------------- DRV8301

uint16_t PowerStage::spi(uint32_t nCS, uint16_t word)
{
  spi_.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(nCS, LOW);
  delayMicroseconds(1);
  const uint16_t r = spi_.transfer16(word);
  delayMicroseconds(1);
  digitalWrite(nCS, HIGH);
  spi_.endTransaction();
  delayMicroseconds(2);
  return r;
}

bool PowerStage::writeReg(uint32_t nCS, uint8_t addr, uint16_t value)
{
  spi(nCS, ((uint16_t)addr << 11) | (value & 0x7FF));
  const uint16_t read = 0x8000u | ((uint16_t)addr << 11);
  spi(nCS, read);
  const uint16_t r = spi(nCS, read);   // the answer comes in the following frame
  return !(r & 0x8000u) && ((r >> 11) & 0x0F) == addr && (r & 0x7FF) == value;
}

// ---------------------------------------------------------------- shutoff

void PowerStage::trip()
{
  EN_GATE_PORT->BSRR = (uint32_t)EN_GATE_MASK << 16;
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  TIM8->BDTR &= ~TIM_BDTR_MOE;
  __HAL_ADC_DISABLE_IT(m0.handle, ADC_IT_AWD);
  __HAL_ADC_DISABLE_IT(m1.handle, ADC_IT_AWD);
  armed_ = false;
  tripped_ = true;
}

extern "C" void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef*)
{
  if (self) self->trip();
}

bool PowerStage::setWindow(ShuntSense& s, int lo, int hi)
{
  __HAL_ADC_DISABLE_IT(s.handle, ADC_IT_AWD);
  ADC_AnalogWDGConfTypeDef w = {};
  w.WatchdogMode = ADC_ANALOGWATCHDOG_ALL_INJEC;
  w.LowThreshold = constrain(lo, 0, 4095);
  w.HighThreshold = constrain(hi, 0, 4095);
  w.ITMode = DISABLE;
  if (HAL_ADC_AnalogWDGConfig(s.handle, &w) != HAL_OK) return false;
  delayMicroseconds(100);    // let a sample taken with the old window pass
  __HAL_ADC_CLEAR_FLAG(s.handle, ADC_FLAG_AWD);
  __HAL_ADC_ENABLE_IT(s.handle, ADC_IT_AWD);
  return true;
}

void PowerStage::gatesOn()
{
  tripped_ = false;
  drv0_->enable();                 // all low sides on, no voltage
  drv1_->enable();
  TIM1->BDTR |= TIM_BDTR_MOE;
  TIM8->BDTR |= TIM_BDTR_MOE;
  digitalWrite(PIN_EN_GATE, HIGH);
  delay(20);                       // DRV8301 supplies and amplifiers
}

// A window no reading can be inside: the next sample must trip.
bool PowerStage::selfTest(ShuntSense& s, Print& out)
{
  gatesOn();
  if (!setWindow(s, 0, 0)) return false;
  delay(2);
  const bool ok = tripped_ && digitalRead(PIN_EN_GATE) == LOW
               && !(TIM1->BDTR & TIM_BDTR_MOE) && !(TIM8->BDTR & TIM_BDTR_MOE);
  out.print(s.adc == ADC1 ? F("M0") : F("M1"));
  out.println(ok ? F(" over-current shutoff self-test: PASS") : F(" over-current shutoff self-test: FAIL"));
  __HAL_ADC_DISABLE_IT(s.handle, ADC_IT_AWD);
  return ok;
}

float PowerStage::average(const ShuntSense& s, bool phaseB, float& peakToPeak)
{
  float sum = 0, lo = 9, hi = -9;
  const int n = 500;
  for (int i = 0; i < n; i++) {
    delayMicroseconds(60);         // longer than one PWM period: a new sample
    const float v = phaseB ? s.voltsB() : s.voltsC();
    sum += v;
    lo = min(lo, v);
    hi = max(hi, v);
  }
  peakToPeak = hi - lo;
  return sum / n;
}

bool PowerStage::zero(ShuntSense& s, const char* name, Print& out)
{
  float nb, nc;
  spi(s.nCS, 0x8000u | ((uint16_t)DRV_STATUS1 << 11));
  if (!writeReg(s.nCS, DRV_CTRL1, CTRL1) || !writeReg(s.nCS, DRV_CTRL2, CTRL2_ZERO)) {
    out.print(name); out.println(F(": DRV8301 did not accept its settings over SPI."));
    return false;
  }
  delay(2);
  const float shortedB = average(s, true, nb), shortedC = average(s, false, nc);
  if (!writeReg(s.nCS, DRV_CTRL2, CTRL2)) { out.print(name); out.println(F(": DRV8301 lost its settings.")); return false; }
  delay(2);
  // Take the real zero through the shunts: all low sides on, nothing driven.
  // The shorted reading catches a turning shaft braking itself.
  s.offset_ib = average(s, true, nb);
  s.offset_ic = average(s, false, nc);
  const float biasB = (s.offset_ib - shortedB) / VOLTS_PER_AMP;
  const float biasC = (s.offset_ic - shortedC) / VOLTS_PER_AMP;
  const float lo = min(s.offset_ib, s.offset_ic), hi = max(s.offset_ib, s.offset_ic);
  const float span = s.tripAmps * VOLTS_PER_AMP;
  if (fabsf(biasB) > 2.0f || fabsf(biasC) > 2.0f || fabsf(biasB - biasC) > 0.5f
      || lo < 1.15f || hi > 2.15f || nb > 0.1f || nc > 0.1f || hi - lo > 0.5f * span) {
    out.print(name); out.print(F(": current sensor zero looks wrong: "));
    out.print(s.offset_ib, 3); out.print(F(" V / ")); out.print(s.offset_ic, 3);
    out.print(F(" V, bias ")); out.print(biasB, 2); out.print(F(" / ")); out.print(biasC, 2);
    out.println(F(" A. Is a shaft turning?"));
    return false;
  }
  return setWindow(s, (int)((hi - span) / ADC_TO_V), (int)((lo + span) / ADC_TO_V));
}

bool PowerStage::arm(Print& out)
{
  shutDown();
  if (!ready_) { out.println(F("Power stage is not set up.")); return false; }
  if (!checkTiming(out)) return false;
  bool ok = selfTest(m0, out);
  shutDown();
  ok = ok && selfTest(m1, out);
  shutDown();
  if (!ok) return false;

  gatesOn();
  ok = zero(m0, "M0", out) && zero(m1, "M1", out);
  if (ok && digitalRead(PIN_NFAULT) == LOW) { out.println(F("A DRV8301 reports a fault.")); ok = false; }
  if (!ok || tripped_) { shutDown(); return false; }
  drv0_->disable();                // outputs off; EN_GATE stays high
  drv1_->disable();
  armed_ = true;
  return true;
}

void PowerStage::shutDown()
{
  if (m0.handle) __HAL_ADC_DISABLE_IT(m0.handle, ADC_IT_AWD);
  if (m1.handle) __HAL_ADC_DISABLE_IT(m1.handle, ADC_IT_AWD);
  if (drv0_) drv0_->disable();
  if (drv1_) drv1_->disable();
  digitalWrite(PIN_EN_GATE, LOW);
  armed_ = false;
  tripped_ = false;
}
