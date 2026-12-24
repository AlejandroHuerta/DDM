// DDM dual-axis motor firmware for an ODrive v3.6 style board (STM32F405).
//
// Two BLDC motors with SimpleFOC current control, two AR49 encoders read in the
// background, and the serial commands of the OnStepX SimpleFOC driver. See
// README.md for wiring, commands, first tests and what has not been tried yet.

#include <SimpleFOC.h>
#include "pins.h"
#include "config.h"
#include "Ar49.h"
#include "Power.h"
#include "Axis.h"
#include "mount_axes.h"

// For an axis that mount_axes.h leaves out: the same Turnigy 9017, uncalibrated.
static const MountAxis PLAIN_9017 = {
  "", 14, 0.053f, 0.0f, 105.0f, Direction::UNKNOWN, 0.0f, 4.0f, 25,
  0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
};
#ifdef MOUNT_HAS_RA
static const MountAxis* const RA_DATA = &AXIS_RA;
#else
static const MountAxis* const RA_DATA = &PLAIN_9017;
#endif
#ifdef MOUNT_HAS_DEC
static const MountAxis* const DEC_DATA = &AXIS_DEC;
#else
static const MountAxis* const DEC_DATA = &PLAIN_9017;
#endif

Ar49 raEncoder({ PIN_RA_RX, PIN_RA_TX, PIN_RA_RE, PIN_RA_DE, USART2, USART2_IRQn,
                    DMA1_Stream5, 4, &DMA1->HIFCR, 0x3Du << 6 });
Ar49 decEncoder({ PIN_DEC_RX, PIN_DEC_TX, PIN_DEC_RE, PIN_DEC_DE, USART1, USART1_IRQn,
                     DMA2_Stream2, 4, &DMA2->LIFCR, 0x3Du << 16 });

PowerStage stage;
BLDCMotor raMotor(14), decMotor(14);
BLDCDriver6PWM raDriver(PINS_M0_PWM), decDriver(PINS_M1_PWM);   // EN_GATE is handled by PowerStage

Axis ra("RA ", 0, raMotor, raDriver, raEncoder, stage.m0, stage, RA_DATA, Serial);
Axis dec("Dec", 1, decMotor, decDriver, decEncoder, stage.m1, stage, DEC_DATA, Serial);

HardwareSerial onstep(PIN_OSX_RX, PIN_OSX_TX);
HardwareTimer encoderTimer(TIM7);

void readEncoders()
{
  raEncoder.collect();
  decEncoder.collect();
  raEncoder.send();
  decEncoder.send();
  raEncoder.listen();
  decEncoder.listen();
}

void stopAll(const char* why)
{
  ra.disengage(why);
  dec.disengage(why);
}

void printStatus()
{
  Serial.print(F("power stage: ")); Serial.println(stage.armed() ? F("armed") : F("off"));
  ra.printStatus(Serial);
  dec.printStatus(Serial);
}

void printHelp()
{
  Serial.println(F(
    "\nDDM dual axis (M = RA, N = Dec)\n"
    "  I          prove the shutoff, set up the gate drivers, zero the sensors\n"
    "  MC / MC<A> calibrate and save: the shaft turns fully both ways (after I)\n"
    "  S          status\n"
    "  X          everything off\n"
    "  MS<rad>    go to / follow this angle (the first one must be where the axis is)\n"
    "  MG         current angle\n"
    "  ME0 / ME1  axis off / allow again\n"));
}

// One line from either port. Only OnStepX's own commands work on its link, and
// only MG is answered there: it expects exactly the 12 bytes of one reply.
void handle(const char* line, Print& reply, bool fromUsb)
{
  Axis* axis = line[0] == 'M' ? &ra : line[0] == 'N' ? &dec : nullptr;
  if (axis) {
    if (line[1] == 'S') axis->command(atof(line + 2));
    else if (line[1] == 'G') reply.println(axis->angle(), 8);
    else if (line[1] == 'E') axis->allow(line[2] != '0');
    else if (line[1] == 'C' && fromUsb) {
      if (ra.engaged() || dec.engaged()) { Serial.println(F("Send X first.")); return; }
      axis->calibrate(atof(line + 2), Serial);
      while (onstep.available()) onstep.read();   // went stale meanwhile
    }
    return;
  }
  if (!fromUsb) return;
  switch (line[0]) {
    case 'I':
      if (ra.engaged() || dec.engaged()) { Serial.println(F("Send X first.")); break; }
      Serial.println(stage.arm(Serial) ? F("Power stage armed, both motors off.")
                                       : F("Arming FAILED, gates off."));
      break;
    case 'S': printStatus(); break;
    case 'X': stopAll("X"); stage.shutDown(); Serial.println(F("off")); break;
    case 'H':
    case '?': printHelp(); break;
    default:  break;
  }
}

struct LineReader {
  char line[32];
  uint8_t n = 0;
  void poll(Stream& in, bool fromUsb)
  {
    while (in.available()) {
      const char c = in.read();
      if (c == '\n' || c == '\r') {
        if (n) { line[n] = 0; n = 0; handle(line, in, fromUsb); }
      } else if (n < sizeof(line) - 1) {
        line[n++] = c;
      } else {
        n = 0;
      }
    }
  }
} usbLines, onstepLines;

void setup()
{
  pinMode(PIN_EN_GATE, OUTPUT);
  digitalWrite(PIN_EN_GATE, LOW);
  pinMode(PIN_NFAULT, INPUT_PULLUP);

  Serial.begin(115200);
  onstep.begin(OSX_BAUD);
  const uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) {}
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  Serial.println(F("\nDDM dual axis"));

  if (!raEncoder.begin()) Serial.println(F("RA encoder did not answer."));
  if (!decEncoder.begin()) Serial.println(F("Dec encoder did not answer."));
  encoderTimer.setOverflow(ENCODER_HZ, HERTZ_FORMAT);
  encoderTimer.attachInterrupt(readEncoders);
  encoderTimer.setInterruptPriority(1, 0);
  encoderTimer.resume();
  delay(10);

  BLDCDriver6PWM* drivers[2] = { &raDriver, &decDriver };
  for (BLDCDriver6PWM* d : drivers) {
    d->voltage_power_supply = SUPPLY_VOLTAGE;
    d->voltage_limit = DRIVER_VOLTAGE_MAX;
    if (!d->init()) { Serial.println(F("Motor driver init failed. Motors stay off.")); return; }
  }
  if (!stage.begin(raDriver, decDriver, Serial)) return;
  if (!ra.setup()) Serial.println(ra.calibrated() ? F("RA will not be driven.") : F("RA is not calibrated: send I, then MC."));
  if (!dec.setup()) Serial.println(dec.calibrated() ? F("Dec will not be driven.") : F("Dec is not calibrated: send I, then NC."));
  raDriver.disable();
  decDriver.disable();
  printStatus();
  printHelp();
}

void loop()
{
  ra.update();
  dec.update();
  usbLines.poll(Serial, true);
  onstepLines.poll(onstep, false);

  if (stage.tripped()) {
    stopAll("over-current shutoff");
    stage.shutDown();
    Serial.println(F("Over-current shutoff. Both axes off."));
  }
  // nFAULT low for more than 50 ms: a DRV8301 has shut itself down.
  static uint32_t faultSince = 0;
  if (stage.armed() && digitalRead(PIN_NFAULT) == LOW) {
    if (!faultSince) faultSince = millis();
    else if (millis() - faultSince > 50) {
      stopAll("gate driver fault");
      stage.shutDown();
      Serial.println(F("DRV8301 fault. Both axes off."));
      faultSince = 0;
    }
  } else {
    faultSince = 0;
  }
}
