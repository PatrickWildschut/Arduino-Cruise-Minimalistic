#define DEBUG            // comment this line out to disable debugging

// ESP32 pins, grouped by side of a 30-pin DevKit (GPIO 6-11 are used by the flash)
// Left side:  33, 25, 26, 27 are next to each other
#define THROTTLE_IN 33   // ADC1
#define THROTTLE_OUT 25  // DAC1 (classic ESP32 only)
#define BRAKE_PIN 26
#define CLUTCH_PIN 27

// OBD2 over CAN (SN65HVD230 transceiver, 3.3V)
// Right side: 19, 18, 5 (display, see debug.h) then 17, 16 (CAN) are next to each other
#define CAN_TX_PIN 17    // to CTX/D on the SN65HVD230
#define CAN_RX_PIN 16    // to CRX/R on the SN65HVD230
#define OBD_TIMEOUT_MS 25

#include "driver/twai.h"

#ifdef DEBUG
  #include "debug.h"
#else
  #define DEBUG_START()
  #define DEBUG_LOOP()
#endif

// Cruise control definitions
#define MINIMALVOLTAGE 0.5
#define SPEED_HISTORY_SIZE 10
#define VOLTAGEINTERVENE 0.008
#define MINSPEED 30

// Variables
bool CruiseEnabled;

int DesiredSpeed;
float CurrentSpeed;
float CurrentVoltage;

float oldSpeed[SPEED_HISTORY_SIZE] = {0};

void setup() {

  pinMode(THROTTLE_OUT, OUTPUT);
  pinMode(THROTTLE_IN, INPUT);

  // Finer reads (the ESP32 DAC is fixed at 8 bit)
  analogReadResolution(12);

  pinMode(BRAKE_PIN, INPUT_PULLUP);
  pinMode(CLUTCH_PIN, INPUT_PULLUP);

  CruiseEnabled = false;
  DesiredSpeed = 0;
  CurrentSpeed = 0;
  CurrentVoltage = 0;

  OBDStart();

  DEBUG_START();
}

void loop() {

  pushSpeed(GetSpeed());
  
  if (CruiseEnabled)
    CruiseControl();
  else
    Reset();

  DEBUG_LOOP();

  delay(32);
}

void CruiseControl() {

  if (CheckPedalsPressed()) {
    CruiseEnabled = false;
    Reset();
    return;
  }

  CalculateNewVoltage();
  SetThrottle(CurrentVoltage);
}

void Reset() {
  CurrentVoltage = MINIMALVOLTAGE;
  SetThrottle(MINIMALVOLTAGE);
}

/////////////////////// Values from car
bool CheckPedalsPressed() {
  return GetClutch() || GetBrake();
}

bool GetClutch() {
  return digitalRead(CLUTCH_PIN);
}

bool GetBrake() {
  return !digitalRead(BRAKE_PIN);
}

void OBDStart() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();  // most cars use 500 kbit/s
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) != ESP_OK) return;
  twai_start();
}

// Sends a mode 01 request for one PID and waits for the answer.
// On success the reply is put in rx and true is returned.
bool OBDRequest(uint8_t pid, twai_message_t &rx) {
  // Request: mode 01, to the functional broadcast address 0x7DF
  twai_message_t req = {};
  req.identifier = 0x7DF;
  req.data_length_code = 8;
  req.data[0] = 0x02;  // number of data bytes
  req.data[1] = 0x01;  // mode: show current data
  req.data[2] = pid;

  if (twai_transmit(&req, pdMS_TO_TICKS(5)) != ESP_OK) return false;

  // Wait for the ECU reply (0x7E8 - 0x7EF), ignoring other traffic
  unsigned long start = millis();
  while (millis() - start < OBD_TIMEOUT_MS) {
    if (twai_receive(&rx, pdMS_TO_TICKS(5)) != ESP_OK) continue;

    if (rx.identifier >= 0x7E8 && rx.identifier <= 0x7EF &&
        rx.data_length_code >= 4 && rx.data[1] == 0x41 && rx.data[2] == pid) {
      return true;
    }
  }
  return false;
}

// Reads vehicle speed (PID 0x0D) in km/h, returns 0 if there is no answer
float GetSpeed() {
  twai_message_t rx;
  if (!OBDRequest(0x0D, rx)) return 0;
  return rx.data[3];
}

// Reads engine RPM (PID 0x0C), returns 0 if there is no answer
float GetRPM() {
  twai_message_t rx;
  if (!OBDRequest(0x0C, rx)) return 0;
  return (rx.data[3] * 256 + rx.data[4]) / 4.0;
}
/////////////////////// End values from car

void pushSpeed(float newSpeed) {
  for (int i = 0; i < SPEED_HISTORY_SIZE - 1; i++) {
    oldSpeed[i] = oldSpeed[i + 1];
  }
  oldSpeed[SPEED_HISTORY_SIZE - 1] = newSpeed;
  CurrentSpeed = newSpeed;
}

void SetThrottle(float volts) {
  volts = constrain(volts, 0.0, 5.0);
  dacWrite(THROTTLE_OUT, (int)(volts / 5.0 * 255 + 0.5)); 
}

void SetDesiredSpeed(int value) {
    DesiredSpeed = max(CurrentSpeed, (float)MINSPEED);
}

void CalculateNewVoltage() {
  float desiredDifference = DesiredSpeed - CurrentSpeed;
  float deltaSpeed = oldSpeed[0] - CurrentSpeed;

  bool tooSlow = desiredDifference < 0;
  bool tooFast = desiredDifference > 0;

  if (tooSlow) {
    if (deltaSpeed <= -desiredDifference * 0.2) {
      CurrentVoltage += desiredDifference * VOLTAGEINTERVENE;
    } else {
      CurrentVoltage -= desiredDifference * VOLTAGEINTERVENE;
    }
  } else if (tooFast) {
    if (deltaSpeed >= -desiredDifference * 0.2) {
      CurrentVoltage += desiredDifference * VOLTAGEINTERVENE;
    } else {
      CurrentVoltage -= desiredDifference * VOLTAGEINTERVENE;
    }
  }

  CurrentVoltage = max(min(3.29f, CurrentVoltage), (float)MINIMALVOLTAGE);
}



