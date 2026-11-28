#define DEBUG            // comment this line out to disable debugging

// ESP32 pins, grouped by side of a 30-pin DevKit (GPIO 6-11 are used by the flash)
// Left side:  33, 25, 26, 27 are next to each other
#define THROTTLE_IN 33   // ADC1
#define THROTTLE_OUT 25  // DAC1 (classic ESP32 only)
#define BRAKE_PIN 27
#define CLUTCH_PIN 26
#define CRUISE_PIN 14    // cruise on/off button (pull up, pressed = LOW), next to 27
#define CRUISE_LED_PIN 13   // not a strapping pin, next to 14; 3.3 V = LED on

// OBD2 over CAN (SN65HVD230 transceiver, 3.3V)
// Right side: 19, 18, 5 (display, see debug.h) then 17, 16 (CAN) are next to each other
#define CAN_TX_PIN 17    // to CTX/D on the SN65HVD230
#define CAN_RX_PIN 16    // to CRX/R on the SN65HVD230
#define OBD_TIMEOUT_MS 40

// Lowest throttle output voltage (also the lower limit in the debug display), defined before debug.h
#define MINIMALVOLTAGE 0.8f

#include "driver/twai.h"

#ifdef DEBUG
  #include "debug.h"
#else
  #define DEBUG_START()
  #define DEBUG_LOOP()
#endif

// Cruise control definitions
#define SPEED_HISTORY_SIZE 10
#define VOLTAGEINTERVENE 0.008
#define MINSPEED 30
#define BUTTON_DEBOUNCE_MS 50
#define HOLD_MS 1000          // button held this long = hold
#define CLICK_GAP_MS 400      // clicks are reported after this pause
#define HOLD_ACCEL_KMH 2      // while holding, target = current speed + this
#define MAXSPEED 150
#define MAXVOLTAGE 3.29f  // upper limit of CurrentVoltage in cruise


// Gear detection (used while the clutch is NOT pressed)
// Ratio per gear = rpm at 1 km/h (e.g. 3400 rpm = 80 km/h -> 42.5)
const float GEAR_RATIOS[] = {130.0, 75.0, 51, 40.0, 32.0};  // gear 1..5
const int GEAR_COUNT = sizeof(GEAR_RATIOS) / sizeof(GEAR_RATIOS[0]);
#define GEAR_MIN_SPEED 10        // km/h, below this the integer OBD speed is too coarse to detect a gear
#define GEAR_MATCH_TOLERANCE 0.08  // max relative difference between measured and gear ratio
#define GEAR_MAX_DEVIATION 2.0   // km/h, calculated speed further from OBD than this is rejected
#define NEUTRAL_LOOPS 5          // cruise is cancelled after this many loops without a matching gear

// Variables
bool CruiseEnabled;
bool ManualThrottle = false;  // set by the debug buttons: hold CurrentVoltage instead of resetting it

float DesiredSpeed;
float CurrentSpeed;
float ObdSpeed;  // raw integer OBD speed
float CurrentRPM;
float CurrentVoltage;
int CurrentGear = 0;  // 0 = unknown / clutch pressed
int NoGearLoops = 0;

float oldSpeed[SPEED_HISTORY_SIZE] = {0};

// Boot check: the LED stays on until RPM, speed, brake and clutch have all been seen.
// RPM and speed: an OBD reply with a value above 0. Brake and clutch: the input changed from its state at
// boot (a disconnected input can't be told from a released pedal, so press both once).
volatile bool seenRPM = false, seenSpeed = false;
bool seenBrake = false, seenClutch = false;
volatile bool bootCheckDone = false;

// Forward declarations (the Arduino auto-prototypes don't always cover everything)
bool GetCruiseButton();
float ReadThrottleInVolts();
void SetCruiseLed(bool on);
void CruiseLedTask(void *);
void CheckCruiseButton();
bool CheckPedalsPressed();
void Reset();

void setup() {

  pinMode(THROTTLE_OUT, OUTPUT);
  pinMode(THROTTLE_IN, INPUT);

  // Finer reads (the ESP32 DAC is fixed at 8 bit)
  analogReadResolution(12);

  pinMode(BRAKE_PIN, INPUT_PULLUP);
  pinMode(CLUTCH_PIN, INPUT_PULLUP);
  pinMode(CRUISE_PIN, INPUT_PULLUP);
  SetCruiseLed(true);  // on until the boot check is done
  xTaskCreatePinnedToCore(CruiseLedTask, "cruiseLed", 2048, NULL, 1, NULL, 0);

  CruiseEnabled = false;
  DesiredSpeed = 0;
  CurrentSpeed = 0;
  ObdSpeed = 0;
  CurrentRPM = 0;
  CurrentVoltage = 0;

  OBDStart();

  DEBUG_START();
}

void loop() {

  // Poll the car once per loop; on a missed reply keep the last good value
  // (a timeout must not be treated as "0 km/h" / "0 rpm")

  float rpm, speed;
  bool gotSpeed = GetSpeed(speed);
  bool gotRPM = GetRPM(rpm);
  if (gotRPM) CurrentRPM = rpm;
  if (gotRPM && rpm > 0) seenRPM = true;      // seen = a value above 0
  if (gotSpeed && speed > 0) seenSpeed = true;

  if (gotSpeed) {
    ObdSpeed = speed;
    // OBD speed is an integer. With the clutch released the engine is connected
    // to the wheels, so derive a float speed from the rpm and the detected gear.
    float calculated;
    if (gotRPM && !GetClutch() && CalculateSpeedFromRPM(CurrentRPM, speed, calculated))
      speed = calculated;
    else
      CurrentGear = 0;
    pushSpeed(speed);
  }

  CheckCruiseButton();

  if (CruiseEnabled)
    CruiseControl();
  else if (ManualThrottle)
    SetThrottle(CurrentVoltage);
  else
    Reset();

  DEBUG_LOOP();

  delay(32);
}

void CruiseControl() {

  if (CheckPedalsPressed()) {
    CruiseEnabled = false;
    ManualThrottle = false;
    Reset();
    return;
  }

  // Cruising while rpm and speed match no gear (e.g. 800 rpm at 50 km/h) means the
  // car is in neutral and coasting: cruise control is not allowed then.
  // Needs a few loops in a row so one bad reading doesn't cancel it.
  NoGearLoops = (CurrentGear == 0) ? NoGearLoops + 1 : 0;
  if (NoGearLoops >= NEUTRAL_LOOPS) {
    CruiseEnabled = false;
    ManualThrottle = false;
    NoGearLoops = 0;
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

// LED wired so that 3.3 V = on and 0 V = off
void SetCruiseLed(bool on) {
  pinMode(CRUISE_LED_PIN, OUTPUT);
  digitalWrite(CRUISE_LED_PIN, on ? HIGH : LOW);
}

// Voltage on THROTTLE_IN (calibrated, averaged over 16 samples), 0..3.3 V
float ReadThrottleInVolts() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(THROTTLE_IN);
  return sum / 16.0f / 1000.0f;
}

// The cruise LED runs in its own task, so the blinks have the right timing even though
// loop() is slow (OBD requests). Steady on while cruise is enabled, with:
//   BlinkCruiseLed(n)  -> n short blinks (LED goes off briefly), then steady on again
//   ledHoldBlink       -> keeps blinking for as long as it is true
#define LED_BLINK_MS 150
volatile int ledBlinkRequest = 0;
volatile bool ledHoldBlink = false;

void BlinkCruiseLed(int times) {
  ledBlinkRequest = times;
}

void CruiseLedTask(void *) {
  bool startBrake = GetBrake();
  bool startClutch = GetClutch();

  for (;;) {
    if (!bootCheckDone) {
      if (GetBrake() != startBrake) seenBrake = true;
      if (GetClutch() != startClutch) seenClutch = true;
      if (seenRPM && seenSpeed && seenBrake && seenClutch) bootCheckDone = true;
    }

    int blinks = ledBlinkRequest;
    if (blinks > 0 && CruiseEnabled) {
      ledBlinkRequest = 0;
      for (int i = 0; i < blinks; i++) {
        SetCruiseLed(false);
        vTaskDelay(pdMS_TO_TICKS(LED_BLINK_MS));
        SetCruiseLed(CruiseEnabled);
        vTaskDelay(pdMS_TO_TICKS(LED_BLINK_MS));
      }
    } else if (ledHoldBlink && CruiseEnabled) {
      SetCruiseLed(false);
      vTaskDelay(pdMS_TO_TICKS(LED_BLINK_MS));
      SetCruiseLed(CruiseEnabled);
      vTaskDelay(pdMS_TO_TICKS(LED_BLINK_MS));
    } else {
      ledBlinkRequest = 0;
      SetCruiseLed(CruiseEnabled || !bootCheckDone);  // lit during the boot check
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  }
}

bool GetCruiseButton() {
  return !digitalRead(CRUISE_PIN);
}

// ---- Cruise button -------------------------------------------------------------------
// Cruise off:  hold 1 s = on at current speed, double click = on at previous desired speed
// Cruise on:   click = off, double = -1, triple = +1, hold = accelerate gently, release = keep speed

bool CruiseUsed = false;  // cruise has been enabled at least once this session

float ClampDesired(float speed) {
  return constrain(speed, (float)MINSPEED, (float)MAXSPEED);
}

bool CanEnableCruise() {
  // Not before the boot check has seen RPM, speed, brake and clutch
  return bootCheckDone && !CheckPedalsPressed() && CurrentGear > 0 && CurrentSpeed >= MINSPEED;
}

bool EnableCruise(float desired) {
  if (!CanEnableCruise()) return false;
  DesiredSpeed = ClampDesired(desired);
  // Start at a throttle voltage based on the pedal input:
  //   start = throttle_in_voltage * 2 + 0.6   (kept between MINIMALVOLTAGE and MAXVOLTAGE)
  float throttleIn = ReadThrottleInVolts();
  float startVoltage = throttleIn * 2.0f;
  startVoltage = startVoltage + 0.6f;
  if (startVoltage < MINIMALVOLTAGE) startVoltage = MINIMALVOLTAGE;
  if (startVoltage > MAXVOLTAGE) startVoltage = MAXVOLTAGE;
  CurrentVoltage = startVoltage;
  ManualThrottle = false;
  NoGearLoops = 0;
  CruiseEnabled = true;
  CruiseUsed = true;
  return true;
}

void DisableCruise() {
  CruiseEnabled = false;
  Reset();
}

// Called when the clicks are done (CLICK_GAP_MS after the last one)
void HandleClicks(int clicks) {
  if (CruiseEnabled) {
    if (clicks == 1) DisableCruise();
    else if (clicks == 2) {
      DesiredSpeed = ClampDesired(DesiredSpeed - 1);
      BlinkCruiseLed(1);  // -1: one blink
    } else if (clicks == 3) {
      DesiredSpeed = ClampDesired(DesiredSpeed + 1);
      BlinkCruiseLed(2);  // +1: two blinks
    }
  } else {
    // double click: back to the previous desired speed (not possible before the first use)
    if (clicks == 2 && CruiseUsed) EnableCruise(DesiredSpeed);
  }
}

void CheckCruiseButton() {
  static bool wasPressed = false;
  static unsigned long lastChange = 0, pressStart = 0, lastRelease = 0;
  static int clicks = 0;
  static bool holdFired = false;   // this press has become a hold
  static bool holdAccel = false;   // the hold is accelerating the cruise control

  unsigned long now = millis();
  bool pressed = GetCruiseButton();

  if (pressed != wasPressed && now - lastChange > BUTTON_DEBOUNCE_MS) {
    lastChange = now;
    wasPressed = pressed;

    if (pressed) {
      pressStart = now;
      holdFired = false;
      holdAccel = false;
    } else if (holdFired) {
      // Release after a hold: keep the current speed
      if (holdAccel && CruiseEnabled) DesiredSpeed = ClampDesired(CurrentSpeed);
      holdFired = false;
      holdAccel = false;
    } else {
      clicks++;  // short press
      lastRelease = now;
    }
  }

  // Holding: after HOLD_MS it is a hold, not a click (also not when clicks came before it)
  if (wasPressed && !holdFired && now - pressStart >= HOLD_MS) {
    holdFired = true;
    clicks = 0;
    if (CruiseEnabled) holdAccel = true;
    else EnableCruise(CurrentSpeed);  // the rest of this hold does nothing
  }

  // Keep the target a bit above the current speed for as long as the button is held
  if (holdAccel && CruiseEnabled) DesiredSpeed = ClampDesired(CurrentSpeed + HOLD_ACCEL_KMH);

  // Blink the LED for as long as the accelerating hold lasts
  ledHoldBlink = holdAccel && CruiseEnabled && wasPressed;

  // Report the clicks after a pause
  if (!wasPressed && clicks > 0 && now - lastRelease >= CLICK_GAP_MS) {
    HandleClicks(clicks);
    clicks = 0;
  }
}

void OBDStart() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();  // most cars use 500 kbit/s
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) != ESP_OK) return;
  twai_start();
}

// Restarts the CAN controller if it went bus-off / stopped (e.g. after errors)
void OBDRecover() {
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) return;
  if (st.state == TWAI_STATE_BUS_OFF) twai_initiate_recovery();
  else if (st.state == TWAI_STATE_STOPPED) twai_start();
}

// Latest replies from the car. Every reply is stored when it arrives, also when it
// arrives late (during the next request), so no answer is ever thrown away.
float obdSpeedValue = 0, obdRpmValue = 0;
bool obdSpeedFresh = false, obdRpmFresh = false;

// Stores a mode 01 reply for speed (0x0D) or rpm (0x0C). Returns false for anything else.
bool OBDStoreReply(const twai_message_t &rx) {
  if (rx.identifier < 0x7E8 || rx.identifier > 0x7EF) return false;  // other bus traffic
  if (rx.data_length_code < 4 || rx.data[1] != 0x41) return false;

  if (rx.data[2] == 0x0D) {
    obdSpeedValue = rx.data[3];
    obdSpeedFresh = true;
    return true;
  }
  if (rx.data[2] == 0x0C && rx.data_length_code >= 5) {
    obdRpmValue = (rx.data[3] * 256 + rx.data[4]) / 4.0;
    obdRpmFresh = true;
    return true;
  }
  return false;
}

// Sends a mode 01 request for one PID and waits until its reply is in (fresh flag set).
// Replies of the other PID that arrive meanwhile are stored too.
bool OBDRequest(uint8_t pid, bool &fresh) {
  twai_message_t req = {};
  req.identifier = 0x7DF;  // functional broadcast address
  req.data_length_code = 8;
  req.data[0] = 0x02;  // number of data bytes
  req.data[1] = 0x01;  // mode: show current data
  req.data[2] = pid;

  if (twai_transmit(&req, pdMS_TO_TICKS(5)) != ESP_OK) {
    OBDRecover();
    return false;
  }

  unsigned long start = millis();
  twai_message_t rx;
  while (!fresh && millis() - start < OBD_TIMEOUT_MS) {
    if (twai_receive(&rx, pdMS_TO_TICKS(2)) != ESP_OK) continue;
    OBDStoreReply(rx);
  }

  bool got = fresh;
  fresh = false;  // consumed
  return got;
}

// Reads vehicle speed (PID 0x0D) in km/h. Returns false if there is no answer.
bool GetSpeed(float &speed) {
  bool ok = OBDRequest(0x0D, obdSpeedFresh);
  if (ok) speed = obdSpeedValue;
  return ok;
}

// Reads engine RPM (PID 0x0C). Returns false if there is no answer.
bool GetRPM(float &rpm) {
  bool ok = OBDRequest(0x0C, obdRpmFresh);
  if (ok) rpm = obdRpmValue;
  return ok;
}

/////////////////////// End values from car

// Detects the gear from rpm / integer OBD speed and returns the float speed
// calculated from the rpm. Returns false if no gear fits (then keep the OBD speed).
bool CalculateSpeedFromRPM(float rpm, float obdSpeed, float &speed) {
  if (obdSpeed < GEAR_MIN_SPEED || rpm <= 0) return false;

  float measured = rpm / obdSpeed;
  int best = -1;
  float bestError = GEAR_MATCH_TOLERANCE;
  for (int i = 0; i < GEAR_COUNT; i++) {
    float error = fabsf(measured - GEAR_RATIOS[i]) / GEAR_RATIOS[i];
    if (error < bestError) {
      bestError = error;
      best = i;
    }
  }
  if (best < 0) return false;

  float calculated = rpm / GEAR_RATIOS[best];
  // The OBD integer is truncated/rounded, so the real speed is always close to it
  if (fabsf(calculated - obdSpeed) > GEAR_MAX_DEVIATION) return false;

  CurrentGear = best + 1;
  speed = calculated;
  return true;
}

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

  CurrentVoltage = max(min((float)MAXVOLTAGE, CurrentVoltage), (float)MINIMALVOLTAGE);
}



