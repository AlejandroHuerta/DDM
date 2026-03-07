#include <SimpleFOC.h>

// #define RS485_RO PA3
#define RS485_RE PB4
#define RS485_DE PB5
// #define RS485_DI PA2

#define RE_PINNAME digitalPinToPinName(RS485_RE)
#define DE_PINNAME digitalPinToPinName(RS485_DE)

#define AR49_CF_READ                0xA2
#define AR49_CF_ZERO_RST            0xC2
#define AR49_CF_MEMORY_READ         0xEA
#define AR49_CF_MEMORY_WRITE        0x32

#define AR49_SF_COUNTING_ERROR      0x10
#define AR49_SF_PARITY_ERROR        0x40
#define AR49_SF_END_BIT_ERROR       0x80
#define AR49_SF_CALIBRATION_SUCCESS 0x02
#define AR49_SF_CALIBRATION_FAILURE 0x01

#define AR49_ADF_ACTIVE_PAGE        0x7F
#define AR49_ADF_UNLOCK_REG_WRITE   0x00
#define AR49_ADF_CALIBRATION        0x04
#define AR49_ADF_CALIBRATION_STATUS 0x28
#define AR49_ADF_CONFIG             0x1D
#define AR49_ADF_MEMORY_PROGRAM     0x01

#define AR49_EDF_PAGE_9             0x09
#define AR49_EDF_PAGE_7             0x07
#define AR49_EDF_UNLOCK_REG_WRITE   0xAB
#define AR49_EDF_START_CALIBRATION  0x01
#define AR49_EDF_CLEAR_CALIBRATION  0x00
#define AR49_EDF_CONFIG             0b01100010
#define AR49_EDF_MEMORY_PROGRAM     0xC0

#define MOTOR_SETTLE_MILLI 2000

#define PWM_AH PA8
#define PWM_AL PB13

#define PWM_BH PA9
#define PWM_BL PB14

#define PWM_CH PA10
#define PWM_CL PB15

#define MO_EN  PB12

enum State {
  SET_PAGE_NINE = 0,
  UNLOCK_CALIBRATION = 1,
  ENABLE_MOTOR = 2,
  START_CALIBRATION = 3,
  CHECK_CALIBRATION = 4,
  STOP_CALIBRATION = 5,
  DISABLE_MOTOR = 6,
  PRINT_SUMMARY = 7,
  IDLE = 8,
};

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }

    /**Configure the Systick interrupt time 
  */
  HAL_SYSTICK_Config(HAL_RCC_GetHCLKFreq()/1000);

    /**Configure the Systick 
    */
  HAL_SYSTICK_CLKSourceConfig(SYSTICK_CLKSOURCE_HCLK);

  /* SysTick_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(SysTick_IRQn, 15, 0);
}

void PrintBits(char c)
{
  for(int i = 7; i >= 0; i--)
  {
    Serial.print(bitRead(c,i));
  }
}

uint8_t crc8(const uint8_t *data, size_t length) {
  uint8_t crc = 0x00;       // Initial value
  uint16_t poly = 0x101;    // Polynomial x^8 + 1

  for (size_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (int j = 0; j < 8; j++) {
      if (crc & 0x80) {
          crc = ((crc << 1) ^ poly) & 0xFF;
      } else {
          crc = (crc << 1) & 0xFF;
      }
    }
  }
  return crc;
}

HardwareSerial Serial2(USART2);

uint8_t encoderResponseBuffer[10];

uint32_t encoderPosition;

uint delayBeforeWrite = 2;
uint delayBeforeLow = 4;

int encoderBytesReceived = 0;

int state = 8; // Do nothing state
int attemptsLeft = 10;

long motorSettleStartMilli = 0;

long pendingStateChangeStartMilli = 0;
int pendingState = -1;
long pendingStateChangeDelayMilli = 0;

int SendAndReceive(uint8_t* messageToSend, int size, int expectedBytes, int delayBeforeRead)
{
  digitalWriteFast(RE_PINNAME, HIGH);
  digitalWriteFast(DE_PINNAME, HIGH);
  delayMicroseconds(delayBeforeWrite);

  Serial2.write(messageToSend, size);
  Serial2.flush();

  digitalWriteFast(RE_PINNAME, LOW);
  digitalWriteFast(DE_PINNAME, LOW);

  delayMicroseconds(delayBeforeRead);

  encoderBytesReceived = Serial2.available();

  if (encoderBytesReceived == expectedBytes)
  {
    Serial2.readBytes(encoderResponseBuffer, encoderBytesReceived);

    uint8_t checksum = crc8(encoderResponseBuffer, expectedBytes - 1);
    if (checksum != encoderResponseBuffer[expectedBytes - 1])
    {
      Serial.print("Checksum failed: ");
      Serial.println(checksum, HEX);
      for (int i = 0; i < encoderBytesReceived; i++)
      {
        Serial.print(encoderResponseBuffer[i], HEX);
        Serial.print(' ');
      }
      Serial.println("");
      return 0;
    }

    return 1;
  }

  while (Serial2.available())
  {
    Serial.print("Clearing out dangling byte: ");
    Serial.println(Serial2.read(), HEX);
  }

  Serial.print("Did not recieve expected number of bytes. Received: ");
  Serial.println(encoderBytesReceived);
  return 0;
}

BLDCMotor motor = BLDCMotor(14, 20, 105);
BLDCDriver6PWM driver = BLDCDriver6PWM(PWM_AH, PWM_AL, PWM_BH, PWM_BL, PWM_CH, PWM_CL, MO_EN);

// instantiate the commander
Commander commander = Commander(Serial, '\n', true);
void onMotion(char* cmd){ commander.motion(&motor,cmd); }
void onCalibration(char* cmd)
{
  if (cmd[0] == 'R') // Reattempt calibration
  {
    attemptsLeft = 10;
    state = 0;

    Serial.println("Reattempting calibration");
  }
  else if (cmd[0] == 'A') // abort
  {
    attemptsLeft = 0;
    state = 5;

    Serial.println("Aborting calibration");
  }
  else if (cmd[0] == 'T') // set target
  {
    float velocity = strtof(cmd + 1, NULL);
    Serial.print("Setting target speed to ");
    Serial.println(velocity, 2);
    motor.target = velocity;
  }
  else if (cmd[0] == 'S') // set state
  {
    int newState = strtol(cmd + 1, NULL, 10);
    Serial.print("Setting state to ");
    Serial.println(newState);

    state = newState;
  }
}

void PrintResponse()
{
  Serial.print("Response from encoder:");
  for (int i = 0; i < encoderBytesReceived; i++)
  {
    Serial.print(' ');
    PrintBits(encoderResponseBuffer[i]);
  }
  Serial.println("");
}

void DelayStateChange(int nextState, long milli)
{
  Serial.print("Delaying switch to state ");
  Serial.print(nextState);
  Serial.print(" for ");
  Serial.print(milli);
  Serial.println(" milliseconds");

  pendingState = nextState;
  pendingStateChangeDelayMilli = milli;
  pendingStateChangeStartMilli = millis();

  state = 99;
}

void setup()
{
  pinMode(RS485_RE, OUTPUT);
  pinMode(RS485_DE, OUTPUT);

  Serial2.begin(2500000, SERIAL_8N1);

  Serial.begin(115200);

  delay(3000);

  SimpleFOCDebug::enable();

  driver.voltage_power_supply = 20;
  driver.voltage_limit = 1;
  // driver.pwm_frequency = 20000;

  if (!driver.init())
  {
    Serial.println("Driver init failed!");
    return;
  }

  motor.linkDriver(&driver);

  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::velocity_openloop;

  motor.PID_velocity.P = 0.05;
  motor.PID_velocity.I = 20;
  motor.PID_velocity.D = 0.0001;

  motor.current_limit = 1;

  motor.useMonitoring(Serial);

  // initialize motor
  if (!motor.init())
  {
    Serial.println("Motor init failed!");
    return;
  }

  // align sensor and start FOC
  if (!motor.initFOC())
  {
    Serial.println("FOC init failed!");
    return;
  }

  motor.target = 13;
  motor.disable();

  // add target command M
  commander.add('M',onMotion,"motion control");
  commander.add('C',onCalibration,"calibration control");

  Serial.println(F("Motor ready."));
  Serial.println(F("Set the target using serial terminal and command M:"));

  delay(1000);
}

void loop()
{
  // main FOC algorithm function
  motor.loopFOC();

  // Motion control function
  motor.move();

  // user communication
  commander.run();

  if (state == SET_PAGE_NINE) // Set memory to page 9
  {
    uint8_t setPage9[] = { AR49_CF_MEMORY_WRITE, AR49_ADF_ACTIVE_PAGE, AR49_EDF_PAGE_9, 0x44 };
    // setPage9[3] = crc8(setPage9, 3); // result is 0x44

    if (SendAndReceive(setPage9, 4, 4, 50))
    {
      DelayStateChange(1, 18);
    }
  }
  else if (state == UNLOCK_CALIBRATION) // Unlock the calibration bit
  {
    uint8_t unlockBit[] = { AR49_CF_MEMORY_WRITE, AR49_ADF_UNLOCK_REG_WRITE, AR49_EDF_UNLOCK_REG_WRITE, 0x00 };
    unlockBit[3] = crc8(unlockBit, 3); // result is 0x

    if (SendAndReceive(unlockBit, 4, 4, 50))
    {
      DelayStateChange(2, 16);
    }
  }
  else if (state == ENABLE_MOTOR)  // Spin up motor
  {
    motor.enable();

    DelayStateChange(3, MOTOR_SETTLE_MILLI);
  }
  else if (state == START_CALIBRATION) // Start calibration
  {
    if (attemptsLeft <= 0)
    {
      Serial.println("Out of attempts. Abandoning.");
      state = 5;
      Serial.println("Switching to state 5");
    }

    Serial.print(attemptsLeft);
    Serial.println(" attempts remaining.");

    uint8_t startCal[] = { AR49_CF_MEMORY_WRITE, AR49_ADF_CALIBRATION, AR49_EDF_START_CALIBRATION, 0x00 };
    startCal[3] = crc8(startCal, 3); // result is 0x

    if (SendAndReceive(startCal, 4, 4, 50))
    {
      attemptsLeft--;
      DelayStateChange(CHECK_CALIBRATION, 16);
    }
  }
  else if (state == CHECK_CALIBRATION) // Check calibration status
  {
    uint8_t checkStatus[] = { AR49_CF_MEMORY_READ, AR49_ADF_CALIBRATION_STATUS, 0x00 };
    checkStatus[2] = crc8(checkStatus, 2); // result is 0x

    if (SendAndReceive(checkStatus, 3, 4, 50))
    {
      if (encoderResponseBuffer[2] == 0x00) // Not done yet
      {
      }
      else if (encoderResponseBuffer[2] == AR49_SF_CALIBRATION_SUCCESS)
      {
        state = STOP_CALIBRATION;
        Serial.println("Switching to state STOP_CALIBRATION");
      }
      else if (encoderResponseBuffer[2] == AR49_SF_CALIBRATION_FAILURE)
      {
        Serial.println("Calibration has failed, attempting again.");

        state = 9;
        Serial.println("Switching to state 9");
      }
      else
      {
        Serial.println("Calibration in undefined state. Failing.");
        PrintResponse();
        state = 9;
        Serial.println("Switching to state 9");
      }
    }
  }
  else if (state == STOP_CALIBRATION) // Stop calibration
  {
    uint8_t stopCal[] = { AR49_CF_MEMORY_WRITE, AR49_ADF_CALIBRATION, AR49_EDF_CLEAR_CALIBRATION, 0x00 };
    stopCal[3] = crc8(stopCal, 3); // result is 0x

    if (SendAndReceive(stopCal, 4, 4, 50))
    {
        state = DISABLE_MOTOR;
        Serial.println("Switching to state DISABLE_MOTOR");
    }
  }
  else if (state == DISABLE_MOTOR) // Spin down motor
  {
    motor.disable();

    state = PRINT_SUMMARY;
    Serial.println("Switching to state PRINT_SUMMARY");
  }
  else if (state == PRINT_SUMMARY) // Summary
  {
    if (attemptsLeft > 0)
    {
      Serial.println("Calibration success");
    }
    else
    {
      Serial.println("Calibration failed");
    }

    state = IDLE;
  }
  else if (state == IDLE) // Do nothing
  {
    delay(1000);
  }
  else if (state == 9) // Stop calibration and try again
  {
    uint8_t stopCal[] = { AR49_CF_MEMORY_WRITE, AR49_ADF_CALIBRATION, AR49_EDF_CLEAR_CALIBRATION, 0x00 };
    stopCal[3] = crc8(stopCal, 3); // result is 0x

    if (SendAndReceive(stopCal, 4, 4, 50))
    {
      DelayStateChange(3, 16);
    }
  }
  else if (state == 20) // loop reading position
  {
    uint8_t read[] = { AR49_CF_READ };
    if (SendAndReceive(read, 1, 7, 100))
    {
      uint32_t position = ParsePosition();
      Serial.println(position);
      Serial.println(position, BIN);
      Serial.println(position, HEX);
    }

    DelayStateChange(20, 1000);
  }
  else if (state == 21) // Switch to page 7 to read configuration
  {
    uint8_t setPage7[] = { AR49_CF_MEMORY_WRITE, AR49_ADF_ACTIVE_PAGE, AR49_EDF_PAGE_7, 0x00 };
    setPage7[3] = crc8(setPage7, 3); // result is 0x

    if (SendAndReceive(setPage7, 4, 4, 50))
    {
      DelayStateChange(22, 18);
    }
  }
  else if (state == 22) // Read configuration
  {
    uint8_t readConfig[] = { AR49_CF_MEMORY_READ, AR49_ADF_CONFIG, 0x00 };
    readConfig[2] = crc8(readConfig, 2); // result is 0x

    if (SendAndReceive(readConfig, 3, 4, 50))
    {
      ParseConfig();

      state = IDLE;
      Serial.println("Switching to state IDLE");
    }
  }
  else if (state == 30) // Set memory to page 9
  {
    uint8_t setPage9[] = { AR49_CF_MEMORY_WRITE, AR49_ADF_ACTIVE_PAGE, AR49_EDF_PAGE_9, 0x44 };
    // setPage9[3] = crc8(setPage9, 3); // result is 0x44

    if (SendAndReceive(setPage9, 4, 4, 50))
    {
      DelayStateChange(31, 18);
    }
  }
  else if (state == 31) // Unlock the calibration bit
  {
    uint8_t unlockMemory[] = { AR49_CF_MEMORY_WRITE, AR49_ADF_UNLOCK_REG_WRITE, AR49_EDF_UNLOCK_REG_WRITE, 0x00 };
    unlockMemory[3] = crc8(unlockMemory, 3); // result is 0x

    if (SendAndReceive(unlockMemory, 4, 4, 50))
    {
      DelayStateChange(32, 16);
    }
  }
  else if (state == 32) // Set memory to page 7
  {
    uint8_t setPage7[] = { AR49_CF_MEMORY_WRITE, AR49_ADF_ACTIVE_PAGE, AR49_EDF_PAGE_7, 0x00 };
    setPage7[3] = crc8(setPage7, 3); // result is 0x

    if (SendAndReceive(setPage7, 4, 4, 50))
    {
      DelayStateChange(33, 18);
    }
  }
  else if (state == 33) // Write configuration
  {
    uint8_t writeConfig[] = { AR49_CF_MEMORY_WRITE, AR49_ADF_CONFIG, AR49_EDF_CONFIG, 0x00 };
    writeConfig[3] = crc8(writeConfig, 3);

    if (SendAndReceive(writeConfig, 4, 4, 50))
    {
      DelayStateChange(34, 300);
    }
  }
  else if (state == 34) // Verify configuration was written
  {
    uint8_t readConfig[] = { AR49_CF_MEMORY_READ, AR49_ADF_CONFIG, 0x00 };
    readConfig[2] = crc8(readConfig, 2); // result is 0x

    if (SendAndReceive(readConfig, 3, 4, 50))
    {
      if (encoderResponseBuffer[2] == AR49_EDF_CONFIG)
      {
        Serial.println("Writing config successful");
        state = 35;
        Serial.println("Switching to state 35");
      }
      else
      {
        Serial.println("Writing config failed");
        PrintResponse();
        ParseConfig();

        state = IDLE;
        Serial.println("Switching to state IDLE");
      }
    }
  }
  else if (state == 35) // Set memory to page 9
  {
    uint8_t setPage9[] = { AR49_CF_MEMORY_WRITE, AR49_ADF_ACTIVE_PAGE, AR49_EDF_PAGE_9, 0x44 };
    // setPage9[3] = crc8(setPage9, 3); // result is 0x44

    if (SendAndReceive(setPage9, 4, 4, 50))
    {
      DelayStateChange(36, 18);
    }
  }
  else if (state == 36) // Tell encoder to save memory changes
  {
    uint8_t programMemory[] = { AR49_CF_MEMORY_WRITE, AR49_ADF_MEMORY_PROGRAM, AR49_EDF_MEMORY_PROGRAM, 0x00 };
    programMemory[3] = crc8(programMemory, 3); // result is 0x

    if (SendAndReceive(programMemory, 4, 4, 50))
    {
      state = IDLE;
      Serial.println("Switching to state IDLE");
    }
  }
  else if (state == 99) // delayed state change
  {
    long timeElapsedMilli = millis() - pendingStateChangeStartMilli;
    if (timeElapsedMilli > pendingStateChangeDelayMilli)
    {
      state = pendingState;
      Serial.print("Switching to delayed state ");
      Serial.println(state);
    }
  }

  // PrintResponse();
}

uint32_t ParsePosition()
{
  uint32_t encoderPosition;

  if (encoderResponseBuffer[1] & AR49_SF_COUNTING_ERROR > 0)
  {
    Serial.println("Counting errror");
    return 0;
  }
  else
  {
    encoderPosition = encoderResponseBuffer[2];
    encoderPosition |= encoderResponseBuffer[3] << 8;
    encoderPosition |= encoderResponseBuffer[4] << 16;
    encoderPosition |= encoderResponseBuffer[5] << 24;
  }

  return encoderPosition;
}

void ParseConfig()
{
  if (encoderResponseBuffer[2] & 0x80) Serial.println("Parity is ON");
  else Serial.println("Parity is OFF");

  if (encoderResponseBuffer[2] & 0x40) Serial.println("25 bit resolution");
  else Serial.println("24 bit resolution");

  if (encoderResponseBuffer[2] & 0x20) Serial.println("Broadcast Mode is ON");
  else Serial.println("Boardcast Mode is OFF");

  if (encoderResponseBuffer[2] & 0x18) Serial.println("Baud Rate is 10 Mb/s");
  else if (encoderResponseBuffer[2] & 0x10) Serial.println("Baud Rate is 5 Mb/s");
  else Serial.println("Baud Rate is 2.5 Mb/s");

  Serial.print("Address is ");
  Serial.print(encoderResponseBuffer[2] & 0x07, BIN);
  Serial.println("");
}
