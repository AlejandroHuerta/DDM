#include "PowerStage.h"

extern ADC_HandleTypeDef hadc[];   // SimpleFOC's ADC handles

static PowerStage* self = nullptr;

// DRV8301 registers
static constexpr uint8_t DRV_STATUS1 = 0, DRV_STATUS2 = 1, DRV_CTRL1 = 2, DRV_CTRL2 = 3;
// Control 1: 1.7 A gate drive, 6 PWM inputs, latched shutdown when a FET drops
// more than 0.060 V (about 25 A), the lowest setting. Second line of defence.
static constexpr uint16_t CTRL1 = (1u << 4);
// Control 2: amplifier gain 80; bits 4 and 5 short the amp inputs for zeroing.
static constexpr uint16_t CTRL2 = (3u << 2);
static constexpr uint16_t CTRL2_ZERO = CTRL2 | (1u << 4) | (1u << 5);

static constexpr float ADC_TO_V = 3.3f / 4096.0f;
static constexpr float VOLTS_PER_AMP = SHUNT_OHMS * SHUNT_GAIN;

PowerStage::PowerStage()
  : sense(SHUNT_OHMS, SHUNT_GAIN, _NC, PIN_M0_SO1, PIN_M0_SO2),
    spi_(PIN_DRV_MOSI, PIN_DRV_MISO, PIN_DRV_SCK) {}

bool PowerStage::begin(BLDCDriver6PWM& driver, Print& out)
{
  self = this;
  out_ = &out;
  digitalWrite(PIN_DRV_NCS, HIGH);
  spi_.begin();
  sense.linkDriver(&driver);
  sense.skip_align = true;   // phases and polarity are known from the schematic
  if (!sense.init()) return false;
  for (int i = 0; i < 3; i++) if (hadc[i].Instance) { adc_ = &hadc[i]; break; }
  if (!adc_) return false;
  HAL_NVIC_SetPriority(ADC_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(ADC_IRQn);
  return true;
}

uint16_t PowerStage::spi(uint16_t word)
{
  spi_.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(PIN_DRV_NCS, LOW);
  delayMicroseconds(1);
  const uint16_t r = spi_.transfer16(word);
  delayMicroseconds(1);
  digitalWrite(PIN_DRV_NCS, HIGH);
  spi_.endTransaction();
  delayMicroseconds(2);
  return r;
}

uint16_t PowerStage::readReg(uint8_t addr)
{
  const uint16_t cmd = 0x8000u | ((uint16_t)addr << 11);
  spi(cmd);
  return spi(cmd);   // the answer comes in the following frame
}

bool PowerStage::writeReg(uint8_t addr, uint16_t value)
{
  spi(((uint16_t)addr << 11) | (value & 0x7FF));
  const uint16_t r = readReg(addr);
  return !(r & 0x8000u) && ((r >> 11) & 0x0F) == addr && (r & 0x7FF) == value;
}

float PowerStage::averageVolts(int pin, float& peakToPeak)
{
  float sum = 0, lo = 9, hi = -9;
  const int n = 500;
  for (int i = 0; i < n; i++) {
    delayMicroseconds(60);   // longer than one PWM period: always a new sample
    const float v = _readADCVoltageLowSide(pin, sense.params);
    sum += v;
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  peakToPeak = hi - lo;
  return sum / n;
}

bool PowerStage::setWindow(int lo, int hi)
{
  __HAL_ADC_DISABLE_IT(adc_, ADC_IT_AWD);
  ADC_AnalogWDGConfTypeDef w = {};
  w.WatchdogMode = ADC_ANALOGWATCHDOG_ALL_INJEC;
  w.LowThreshold = constrain(lo, 0, 4095);
  w.HighThreshold = constrain(hi, 0, 4095);
  w.ITMode = DISABLE;
  if (HAL_ADC_AnalogWDGConfig(adc_, &w) != HAL_OK) return false;
  delayMicroseconds(100);    // let a sample taken with the old window pass
  __HAL_ADC_CLEAR_FLAG(adc_, ADC_FLAG_AWD);
  watchCycles_ = DWT->CYCCNT;
  __HAL_ADC_ENABLE_IT(adc_, ADC_IT_AWD);
  return true;
}

void PowerStage::clearTrip()
{
  tripped_ = false;
  TIM1->BDTR |= TIM_BDTR_MOE;
}

bool PowerStage::arm()
{
  if (!adc_) { out_->println(F("Current sensing is not running. Motor stays off.")); return false; }
  __HAL_ADC_DISABLE_IT(adc_, ADC_IT_AWD);
  delay(20);   // DRV8301 supplies and amplifiers after EN_GATE goes high
  readReg(DRV_STATUS1);

  if (!writeReg(DRV_CTRL1, CTRL1) || !writeReg(DRV_CTRL2, CTRL2_ZERO)) {
    out_->println(F("DRV8301 did not accept its settings over SPI. Motor stays off."));
    return false;
  }
  delay(2);
  const float shortedB = averageVolts(PIN_M0_SO1, noiseB_);
  const float shortedC = averageVolts(PIN_M0_SO2, noiseC_);
  if (!writeReg(DRV_CTRL2, CTRL2)) { out_->println(F("DRV8301 lost its settings. Motor stays off.")); return false; }
  delay(2);

  // Zeroing with shorted amplifier inputs misses the error from the 120 ohm
  // input resistors (about -1 A measured on this board with no motor), so take
  // the real zero through the shunts. All low sides are on and nothing drives,
  // so the current is zero unless the rotor is turning and braking itself; the
  // shorted reading is there to catch that.
  sense.offset_ib = averageVolts(PIN_M0_SO1, noiseB_);
  sense.offset_ic = averageVolts(PIN_M0_SO2, noiseC_);
  biasB_ = (sense.offset_ib - shortedB) / VOLTS_PER_AMP;
  biasC_ = (sense.offset_ic - shortedC) / VOLTS_PER_AMP;
  if (fabsf(biasB_) > 2.0f || fabsf(biasC_) > 2.0f || fabsf(biasB_ - biasC_) > 0.5f) {
    out_->print(F("Current at rest reads ")); out_->print(biasB_, 2); out_->print(F(" / ")); out_->print(biasC_, 2);
    out_->println(F(" A before zeroing. Is the shaft turning? Motor stays off."));
    return false;
  }

  const float lo = min(sense.offset_ib, sense.offset_ic), hi = max(sense.offset_ib, sense.offset_ic);
  if (lo < 1.15f || hi > 2.15f || noiseB_ > 0.1f || noiseC_ > 0.1f) {
    out_->print(F("Current sensor zero looks wrong: "));
    out_->print(sense.offset_ib, 3); out_->print(F(" V / ")); out_->print(sense.offset_ic, 3);
    out_->println(F(" V, expected about 1.65. Motor stays off."));
    return false;
  }
  // One window serves both channels, so take the stricter side of each. A
  // channel with the larger zero error trips a little early, never late.
  const float span = tripAmps * VOLTS_PER_AMP;
  if (hi - lo > 0.5f * span) {
    out_->println(F("The two current sensor zeros differ too much for one trip window. Motor stays off."));
    return false;
  }
  if (digitalRead(PIN_NFAULT) == LOW) { out_->println(F("DRV8301 reports a fault. Motor stays off.")); return false; }
  return setWindow((int)((hi - span) / ADC_TO_V), (int)((lo + span) / ADC_TO_V)) && !tripped_;
}

void PowerStage::disarm()
{
  if (adc_) __HAL_ADC_DISABLE_IT(adc_, ADC_IT_AWD);
}

void PowerStage::onWatchdog()
{
  PIN_EN_GATE_PORT->BSRR = (uint32_t)PIN_EN_GATE_MASK << 16;   // EN_GATE low
  TIM1->BDTR &= ~TIM_BDTR_MOE;                                 // PWM outputs off
  __HAL_ADC_DISABLE_IT(adc_, ADC_IT_AWD);
  tripCycles_ = DWT->CYCCNT;
  tripped_ = true;
}

extern "C" void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef*)
{
  if (self) self->onWatchdog();
}

bool PowerStage::selfTest()
{
  // A window no reading can be inside: the next sample must trip.
  if (!setWindow(0, 0)) return false;
  delay(2);
  const bool ok = tripped_ && digitalRead(PIN_EN_GATE) == LOW && !(TIM1->BDTR & TIM_BDTR_MOE);
  out_->print(F("over-current shutoff self-test: "));
  out_->print(ok ? F("PASS") : F("FAIL"));
  if (ok) { out_->print(F(", gates off within ")); out_->print((tripCycles_ - watchCycles_) / (SystemCoreClock / 1000000)); out_->print(F(" us")); }
  out_->println();
  return ok;
}

float PowerStage::noiseAmps() const { return max(noiseB_, noiseC_) / VOLTS_PER_AMP; }

bool PowerStage::nextSample(PhaseCurrent_s& i)
{
  __HAL_ADC_CLEAR_FLAG(adc_, ADC_FLAG_JEOC);
  const uint32_t t0 = micros();
  while (!__HAL_ADC_GET_FLAG(adc_, ADC_FLAG_JEOC)) if (micros() - t0 > 200) return false;
  i = sense.getPhaseCurrents();
  return true;
}

// Supply voltage on PA6 (ADC2 channel 6). Registers directly: analogRead()
// would take ADC1 away from the current sensing.
float PowerStage::busVolts()
{
  __HAL_RCC_ADC2_CLK_ENABLE();
  LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_6, LL_GPIO_MODE_ANALOG);
  ADC2->CR1 = 0;
  ADC2->SQR1 = 0;
  ADC2->SQR3 = 6;
  ADC2->SMPR2 = 7u << 18;          // 480 cycles
  ADC2->CR2 = ADC_CR2_ADON;
  delayMicroseconds(10);
  float sum = 0;
  for (int i = 0; i < 32; i++) {
    ADC2->SR = 0;
    ADC2->CR2 |= ADC_CR2_SWSTART;
    const uint32_t t0 = micros();
    while (!(ADC2->SR & ADC_SR_EOC)) if (micros() - t0 > 200) return NAN;
    sum += ADC2->DR;
  }
  return sum / 32 * ADC_TO_V * 19.0f;
}

void PowerStage::printStatus()
{
  const uint16_t s1 = readReg(DRV_STATUS1), s2 = readReg(DRV_STATUS2);
  out_->print(F("DRV8301 status 0x")); out_->print(s1 & 0x7FF, HEX);
  out_->print(F(" / 0x")); out_->print(s2 & 0x7FF, HEX);
  out_->print(F(", control 0x")); out_->print(readReg(DRV_CTRL1) & 0x7FF, HEX);
  out_->print(F(" / 0x")); out_->println(readReg(DRV_CTRL2) & 0x7FF, HEX);
  out_->print(F("sensor zero  B ")); out_->print(sense.offset_ib, 4);
  out_->print(F(" V  C ")); out_->print(sense.offset_ic, 4);
  out_->print(F(" V, noise peak to peak  B ")); out_->print(noiseB_ / VOLTS_PER_AMP, 2);
  out_->print(F(" A  C ")); out_->print(noiseC_ / VOLTS_PER_AMP, 2); out_->println(F(" A"));
  float b = 0, c = 0;
  for (int i = 0; i < 200; i++) { delayMicroseconds(60); PhaseCurrent_s p = sense.getPhaseCurrents(); b += p.b; c += p.c; }
  out_->print(F("zero error removed  B ")); out_->print(biasB_, 2);
  out_->print(F(" A  C ")); out_->print(biasC_, 2); out_->println(F(" A"));
  out_->print(F("current now  A ")); out_->print(-(b + c) / 200, 3);
  out_->print(F("  B ")); out_->print(b / 200, 3);
  out_->print(F("  C ")); out_->print(c / 200, 3); out_->println(F(" A"));
}

void GuardedMotor::enable()
{
  if (enabled) disable();
  stage_.clearTrip();
  BLDCMotor::enable();          // all low sides on, no voltage yet
  if (!stage_.arm()) { disable(); return; }

  // SimpleFOC keeps the last run's target current, and its controllers count a
  // pause of up to 0.5 s as one long time step. Together they put full voltage
  // on the motor at a quick restart. One call with zero error, right before
  // driving, brings the clocks up to date.
  current_sp = 0;
  PID_current_q(0);
  PID_current_d(0);
  PID_velocity(0);
}

void GuardedMotor::disable()
{
  stage_.disarm();
  BLDCMotor::disable();
}
