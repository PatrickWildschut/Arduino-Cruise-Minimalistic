 //#define DEBUG            // comment this line out to disable debugging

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
#define MINIMALVOLTAGE 0.5f
#define DAC_MAX_VOLTS 3.3f  // ESP32 DAC full scale (the throttle voltages are real pin volts)

#include "driver/twai.h"
#include <Preferences.h>  // flash storage (NVS) for the learned values

#ifdef DEBUG
  #include "debug.h"
#else
  #define DEBUG_START()
  #define DEBUG_LOOP()
#endif

// Cruise control definitions
#define SPEED_HISTORY_SIZE 4   // oldSpeed[0] = the speed 3 measurements ago (was 9)
#define TREND_THRESHOLD 0.07f  // trend over 3 measurements vs the error (was 0.2 over 9: 0.2 * 3/9)
#define VOLTAGEINTERVENE 0.008
#define MINSPEED 30
#define BUTTON_DEBOUNCE_MS 50
#define HOLD_MS 1000          // button held this long = hold
#define CLICK_GAP_MS 400      // clicks are reported after this pause
#define HOLD_BOOST_VOLTS 0.5f  // while holding, throttle = voltage from before the hold + this
#define MAXSPEED 150
#define OVERRIDE_HYSTERESIS 0.05f  // driver override: pause above CurrentVoltage + this, resume below CurrentVoltage
#define OVERRIDE_MIN_PEDAL_VOLTS 1.6f  // below this pedal equivalent (throttleIn * 2 + 0.7) cruise is never paused
#define OVERRIDE_SLOW_KMH 1.0f  // an override ends when the car is this far below the target (the driver isn't speeding it up)
#define COAST_END_KMH 0.5f   // after an override the voltage stays frozen until the speed is this close above the target
#define COAST_DROP_BASE 0.2f      // ... at this much below the voltage from before the override, so it slows down faster,
#define COAST_DROP_PER_KMH 0.1f   // ... plus this much per km/h the car is above the target (100 -> 110 km/h: 0.2 + 10 * 0.1 = 1.2 V)
#define COAST_MAX_MS 10000   // ... or at most this long (e.g. uphill, where it never slows down)
#define TARGET_REACHED_KMH 0.5f  // the desired speed counts as reached when the speed is this close to it
#define MAXVOLTAGE 3.29f  // upper limit of CurrentVoltage in cruise

// Self-tuning of the cruise strength (two multipliers on VOLTAGEINTERVENE, kept in RAM only)
// >>> Learned values: read them from the S5 screen (U = too slow, d = too fast) and fill
// >>> them in here. Every start begins with these; the car keeps adjusting during the drive.
#define K_SLOW_START 1.00f  // strength when too slow (uphill)
#define K_FAST_START 1.00f  // strength when too fast (downhill)
#define TRAIN_START_KMH 1.0f       // an episode starts when the speed is this far from the target
#define TRAIN_END_KMH 0.5f         // ... and ends when it stays within this
#define TRAIN_CALM_MS 1000         // ... for this long
#define TRAIN_SLOW_MS 5000         // still off target after this long, without overshoot: react stronger
#define TRAIN_OVERSHOOT_KMH 1.0f   // went this far past the target on the other side: react weaker
#define TRAIN_UP 1.05f
#define TRAIN_DOWN 0.95f
#define K_MIN 0.5f
#define K_MAX 10.0f
#define TRAIN_BLOCK_MS 4000        // no learning for this long after enabling / a target change / shifting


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
bool DriverOverride = false;  // the driver presses the pedal harder than the cruise voltage: regulator paused
bool TargetReached = false;   // the desired speed has been reached: only then the learned values (kSlow/kFast) are applied
bool Coast = false;           // after an override: voltage frozen while the car slows down to the target
unsigned long coastEnd = 0;
float coastVoltage = 0;       // the voltage from before the override (what the target needs)
bool HoldBoost = false;       // the button hold is accelerating: the regulator is paused
bool ManualThrottle = false;  // set by the debug buttons: hold CurrentVoltage instead of resetting it

float DesiredSpeed;
float CurrentSpeed;
float ObdSpeed;  // raw integer OBD speed
float CurrentRPM;
float CurrentVoltage;
int CurrentGear = 0;  // 0 = unknown / clutch pressed
int NoGearLoops = 0;

float kSlow = K_SLOW_START;  // strength when the car is too slow (uphill)
float kFast = K_FAST_START;  // strength when the car is too fast (downhill)
bool clutchWasPressed = false;  // clutch was pressed during cruise (shifting)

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
void ResetTraining(unsigned long blockMs);
void TrainCruise();
void LoadLearnedValues();
void SaveLearnedValues();
bool GetClutch();
bool GetBrake();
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

  LoadLearnedValues();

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

  // Cruise just got switched off (button, brake, neutral...): save the learned values
  static bool wasCruiseEnabled = false;
  if (wasCruiseEnabled && !CruiseEnabled) SaveLearnedValues();
  wasCruiseEnabled = CruiseEnabled;

  DEBUG_LOOP();

  delay(32);
}

void CruiseControl() {

  // Brake cancels cruise immediately
  if (GetBrake()) {
    CruiseEnabled = false;
    ManualThrottle = false;
    Reset();
    return;
  }

  // Clutch: cruise stays on so you can shift. While the clutch is pressed the
  // regulator is paused and the throttle goes to the minimum; CurrentVoltage is kept,
  // so after releasing the clutch the throttle returns to it.
  if (GetClutch()) {
    clutchWasPressed = true;
    NoGearLoops = 0;
    ResetTraining(TRAIN_BLOCK_MS);  // a shift is not a hill
    SetThrottle(MINIMALVOLTAGE);
    return;
  }
  if (clutchWasPressed) {
    clutchWasPressed = false;
    NoGearLoops = 0;  // the neutral check starts counting from the moment of release
    TargetReached = false;  // learned values only apply again once the desired speed is reached
    ResetTraining(TRAIN_BLOCK_MS);
  }

  // No gear detected (e.g. after shifting, or 800 rpm at 50 km/h = neutral): no throttle.
  // The regulator and the throttle only resume once a gear is recognized. If that doesn't
  // happen within a few loops in a row, the car is in neutral and cruise control is switched off.
  if (CurrentGear == 0) {
    SetThrottle(MINIMALVOLTAGE);  // CurrentVoltage is kept for when the gear is back
    NoGearLoops++;
    if (NoGearLoops >= NEUTRAL_LOOPS) {
      CruiseEnabled = false;
      ManualThrottle = false;
      NoGearLoops = 0;
      Reset();
    }
    return;
  }
  NoGearLoops = 0;

  // The driver pushes harder than the cruise voltage: pause the regulator (CurrentVoltage is
  // frozen, the LED stays on) so it doesn't wind the voltage down while the car is sped up.
  // Pedal equivalent voltage = throttleIn * 2 + 0.7 (as at enabling).
  float pedalVolts = ReadThrottleInVolts() * 2.0f + 0.7f;
  bool wasOverride = DriverOverride;
  if (!DriverOverride && pedalVolts >= OVERRIDE_MIN_PEDAL_VOLTS && pedalVolts > CurrentVoltage + OVERRIDE_HYSTERESIS &&
           CurrentSpeed >= DesiredSpeed - OVERRIDE_SLOW_KMH) DriverOverride = true;
  else if (DriverOverride && (pedalVolts < OVERRIDE_MIN_PEDAL_VOLTS || pedalVolts <= CurrentVoltage ||
                              CurrentSpeed < DesiredSpeed - OVERRIDE_SLOW_KMH)) DriverOverride = false;

  // Override just ended while faster than the target: keep the voltage (what the target needs) so the car
  // slows down by itself. The regulator would keep lowering the voltage on the way down and undershoot.
  if (wasOverride && !DriverOverride && CurrentSpeed > DesiredSpeed + COAST_END_KMH) {
    Coast = true;
    coastEnd = millis() + COAST_MAX_MS;
    coastVoltage = CurrentVoltage;
    float drop = COAST_DROP_BASE + COAST_DROP_PER_KMH * (CurrentSpeed - DesiredSpeed);
    CurrentVoltage = max(coastVoltage - drop, (float)MINIMALVOLTAGE);  // lower, held while coasting
  }
  if (Coast) {
    if (millis() > coastEnd) Coast = false;  // the regulator takes over from the current voltage
    else if (DriverOverride || CurrentSpeed <= DesiredSpeed + COAST_END_KMH) {
      Coast = false;
      CurrentVoltage = coastVoltage;  // back to the voltage from before the override
    }
  }

  // The learned values only count once the desired speed has been reached (again after every new target)
  static float lastTarget = -1;
  if (DesiredSpeed != lastTarget) {
    lastTarget = DesiredSpeed;
    TargetReached = false;
  }
  if (!TargetReached && fabsf(DesiredSpeed - CurrentSpeed) <= TARGET_REACHED_KMH) TargetReached = true;

  if (HoldBoost || DriverOverride || Coast) {
    ResetTraining(TRAIN_BLOCK_MS);  // accelerating by hand is not a hill
  } else {
    CalculateNewVoltage();
    if (TargetReached) TrainCruise();
    else ResetTraining(TRAIN_BLOCK_MS);  // still on the way to the target: nothing to learn yet
  }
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
  startVoltage = startVoltage + 0.7f;
  if (startVoltage < MINIMALVOLTAGE) startVoltage = MINIMALVOLTAGE;
  if (startVoltage > MAXVOLTAGE) startVoltage = MAXVOLTAGE;
  CurrentVoltage = startVoltage;
  ManualThrottle = false;
  NoGearLoops = 0;
  clutchWasPressed = false;
  DriverOverride = false;
  Coast = false;
  TargetReached = false;
  ResetTraining(TRAIN_BLOCK_MS);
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
  static float holdSavedVoltage = 0;  // CurrentVoltage when the hold began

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
      // Release after a hold: keep the current speed, and set the throttle back to the
      // voltage from before the hold (e.g. 2.0 V -> 2.5 V while held -> 2.0 V)
      if (holdAccel && CruiseEnabled) {
        DesiredSpeed = ClampDesired(CurrentSpeed);
        CurrentVoltage = holdSavedVoltage;
      }
      HoldBoost = false;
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
    if (CruiseEnabled) {
      holdAccel = true;
      // saved when the hold begins; during a coast that is the voltage from before the override, not the lowered one
      holdSavedVoltage = Coast ? coastVoltage : CurrentVoltage;
      Coast = false;
    }
    else EnableCruise(CurrentSpeed);  // the rest of this hold does nothing
  }

  // For as long as the button is held: saved voltage + 0.5 V, constant
  HoldBoost = holdAccel && CruiseEnabled && wasPressed;
  if (HoldBoost) CurrentVoltage = min(holdSavedVoltage + HOLD_BOOST_VOLTS, (float)MAXVOLTAGE);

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

// volts = the real voltage on the DAC pin: 0..3.3 V -> 0..255 (the ESP32 DAC full scale is 3.3 V)
void SetThrottle(float volts) {
  volts = constrain(volts, 0.0f, DAC_MAX_VOLTS);
  dacWrite(THROTTLE_OUT, (int)(volts / DAC_MAX_VOLTS * 255.0f + 0.5f));
}

// ---- Self-tuning ------------------------------------------------------------------------
// An "episode" starts when the speed is more than 1 km/h from the target (a hill) and ends
// when it is back within 0.5 km/h for 1 s.
//  - off target for 5 s without having overshot: the reaction was too weak -> k x 1.05
//  - past the target on the other side by more than 1 km/h: too strong     -> k x 0.95
// The multiplier of the direction that was needed is changed (kSlow uphill, kFast downhill).
// Episodes where the voltage hit its minimum/maximum are never learned from (the car
// can't do more), nor episodes right after enabling, a new target or shifting.
bool trEpisode = false, trNoLearn = false;
int trDir = 0;  // +1: too slow, -1: too fast
float trPeakOpp = 0, trLastDesired = -1;
unsigned long trLastLearn = 0, trCalmStart = 0, trBlockedUntil = 0;

void ResetTraining(unsigned long blockMs) {
  trEpisode = false;
  trCalmStart = 0;
  trBlockedUntil = millis() + blockMs;
  trLastDesired = DesiredSpeed;
}

void AdjustGain(int dir, float factor) {
  float *k = (dir > 0) ? &kSlow : &kFast;
  float v = *k * factor;
  if (v < K_MIN) v = K_MIN;
  if (v > K_MAX) v = K_MAX;
  *k = v;
}

// Values as they are in flash, to skip writes when nothing changed
float savedKSlow = K_SLOW_START, savedKFast = K_FAST_START;

void LoadLearnedValues() {
  Preferences prefs;
  prefs.begin("cruise", false);
#ifdef CLEAR_SAVED_K
  prefs.clear();
#endif
  float slow = prefs.getFloat("kSlow", K_SLOW_START);
  float fast = prefs.getFloat("kFast", K_FAST_START);
  prefs.end();

  kSlow = constrain(slow, K_MIN, K_MAX);
  kFast = constrain(fast, K_MIN, K_MAX);
  savedKSlow = kSlow;
  savedKFast = kFast;
}

// Called when cruise is switched off. Only writes when a value really changed.
void SaveLearnedValues() {
  if (fabsf(kSlow - savedKSlow) < 0.005f && fabsf(kFast - savedKFast) < 0.005f) return;

  Preferences prefs;
  prefs.begin("cruise", false);
  prefs.putFloat("kSlow", kSlow);
  prefs.putFloat("kFast", kFast);
  prefs.end();

  savedKSlow = kSlow;
  savedKFast = kFast;
}

void TrainCruise() {
  unsigned long now = millis();

  // New target (button, hold): not a hill
  if (DesiredSpeed != trLastDesired) {
    ResetTraining(TRAIN_BLOCK_MS);
    return;
  }

  float err = DesiredSpeed - CurrentSpeed;  // > 0: too slow

  if (!trEpisode) {
    if (fabsf(err) > TRAIN_START_KMH) {
      trEpisode = true;
      trDir = (err > 0) ? 1 : -1;
      trPeakOpp = 0;
      trCalmStart = 0;
      trLastLearn = now;
      trNoLearn = now < trBlockedUntil;
    }
    return;
  }

  // The voltage is at its limit: the car can't do more, so learning from this is pointless
  if (CurrentVoltage <= MINIMALVOLTAGE + 0.001f || CurrentVoltage >= MAXVOLTAGE - 0.001f) trNoLearn = true;

  float same = err * trDir;
  if (same < 0 && -same > trPeakOpp) trPeakOpp = -same;

  // Went past the target: the reaction was too strong
  if (trPeakOpp > TRAIN_OVERSHOOT_KMH) {
    if (!trNoLearn) AdjustGain(trDir, TRAIN_DOWN);
    trEpisode = false;
    return;
  }

  // Back on target for long enough: episode over
  if (fabsf(err) < TRAIN_END_KMH) {
    if (trCalmStart == 0) trCalmStart = now;
    else if (now - trCalmStart >= TRAIN_CALM_MS) trEpisode = false;
    return;
  }
  trCalmStart = 0;

  // Still off target: the reaction is too weak
  if (!trNoLearn && now - trLastLearn >= TRAIN_SLOW_MS) {
    AdjustGain(trDir, TRAIN_UP);
    trLastLearn = now;
  }
}

void CalculateNewVoltage() {
  float desiredDifference = DesiredSpeed - CurrentSpeed;
  float deltaSpeed = oldSpeed[0] - CurrentSpeed;

  // desiredDifference < 0: the car is too fast (kFast), > 0: too slow (kSlow)
  // (the learned values only count once the desired speed has been reached, until then 1.0)
  float k = TargetReached ? ((desiredDifference < 0) ? kFast : kSlow) : 1.0f;
  float step = VOLTAGEINTERVENE * k;

  bool tooSlow = desiredDifference < 0;
  bool tooFast = desiredDifference > 0;

  if (tooSlow) {
    if (deltaSpeed <= -desiredDifference * TREND_THRESHOLD) {
      CurrentVoltage += desiredDifference * step;
    } else {
      CurrentVoltage -= desiredDifference * step;
    }
  } else if (tooFast) {
    if (deltaSpeed >= -desiredDifference * TREND_THRESHOLD) {
      CurrentVoltage += desiredDifference * step;
    } else {
      CurrentVoltage -= desiredDifference * step;
    }
  }

  CurrentVoltage = max(min((float)MAXVOLTAGE, CurrentVoltage), (float)MINIMALVOLTAGE);
}



