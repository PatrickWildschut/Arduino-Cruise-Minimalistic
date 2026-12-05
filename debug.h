#include <TM1638plus.h>

// Values owned by the main sketch
extern float DesiredSpeed;
extern float CurrentSpeed;   // speed used by the cruise control (float, from rpm when in gear)
extern float ObdSpeed;       // raw integer speed as reported by OBD
extern float CurrentVoltage;
extern float CurrentRPM;
extern float kSlow;          // learned cruise strength, too slow
extern float kFast;          // learned cruise strength, too fast
extern int CurrentGear;      // 0 = unknown / neutral / clutch pressed
extern bool CruiseEnabled;
extern bool ManualThrottle;

bool GetClutch();  // defined in the sketch
bool GetBrake();

#define STB_PIN 19
#define CLK_PIN 18
#define DIO_PIN 5
TM1638plus debug(STB_PIN, CLK_PIN, DIO_PIN, false);  // false = slow (safe) bit-bang speed

// Buttons (S1..S8 = bit 0..7):
//   S1  page: speed      (float speed used by the cruise control)
//   S2  page: rpm
//   S3  page: gear + measured ratio (rpm per km/h)
//   S4  page: raw OBD speed (integer)
//   S5  page: learned cruise strength: U = too slow (uphill), d = too fast (downhill), 1.00 = start value
//   S6  page: throttle voltage (expected DAC pin volts left, ADC volts right), and hand the throttle back to the car logic (manual off)
//   S7  throttle voltage down (hold), enables manual throttle
//   S8  throttle voltage up (hold), enables manual throttle
// The selected page stays until another page is chosen.
//
// Leds:
//   all 8 on while cruise is enabled, otherwise:
//   0-2  clutch pressed        3  in gear (gear detected)
//   4    manual throttle       5-7 brake pressed

#define VOLTAGE_STEP 0.005f
#define DEBUG_MIN_VOLTAGE ((float)MINIMALVOLTAGE)  // same lowest voltage as the sketch

enum DebugPage { PAGE_SPEED, PAGE_RPM, PAGE_GEAR, PAGE_OBD, PAGE_LEARN, PAGE_VOLTAGE };
DebugPage debugPage = PAGE_SPEED;

float ReadThrottleInVolts();  // defined in the sketch

// Voltage the DAC pin should output for the current command (SetThrottle maps 0..3.3 V to 0..255)
float ExpectedDACPinVolts() {
  int dac = (int)(constrain(CurrentVoltage, 0.0f, DAC_MAX_VOLTS) / DAC_MAX_VOLTS * 255.0f + 0.5f);
  return dac / 255.0f * DAC_MAX_VOLTS;
}

// Prints the learned values to the serial monitor (115200 baud)
void PrintLearnedValues(const char *why) {
  Serial.printf("[%s] learned: kSlow (too slow / uphill) = %.2f, kFast (too fast / downhill) = %.2f\n", why, kSlow, kFast);
}

void DEBUG_START() {
  Serial.begin(115200);
  PrintLearnedValues("start");  // the values loaded from flash

  debug.displayBegin();
  debug.brightness(5);

  debug.displayText("CRUISE  ");
  delay(1000);
  debug.displayText("DEBUG   ");
  delay(1000);
}

void DEBUG_LOOP() {
  // Print the learned values every second
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    PrintLearnedValues("learned");
  }

  uint8_t buttons = debug.readButtons();

  // Page selection
  if (buttons & (1 << 0)) debugPage = PAGE_SPEED;
  if (buttons & (1 << 1)) debugPage = PAGE_RPM;
  if (buttons & (1 << 2)) debugPage = PAGE_GEAR;
  if (buttons & (1 << 3)) debugPage = PAGE_OBD;
  if (buttons & (1 << 4)) debugPage = PAGE_LEARN;

  // S6: back to automatic throttle
  if (buttons & (1 << 5)) {
    ManualThrottle = false;
    debugPage = PAGE_VOLTAGE;
  }

  // S7 / S8: manual throttle voltage
  if (buttons & (1 << 6)) {
    CurrentVoltage = max(CurrentVoltage - VOLTAGE_STEP, DEBUG_MIN_VOLTAGE);
    ManualThrottle = true;
    debugPage = PAGE_VOLTAGE;
  }
  if (buttons & (1 << 7)) {
    CurrentVoltage = min(CurrentVoltage + VOLTAGE_STEP, DAC_MAX_VOLTS);
    ManualThrottle = true;
    debugPage = PAGE_VOLTAGE;
  }

  // When cruise gets enabled, switch to the voltage page (like S6)
  static bool wasCruiseEnabled = false;
  if (CruiseEnabled && !wasCruiseEnabled) debugPage = PAGE_VOLTAGE;
  wasCruiseEnabled = CruiseEnabled;

  // Leds: all 8 on while cruise is enabled
  bool clutch = GetClutch();
  bool brake = GetBrake();
  for (int i = 0; i < 3; i++) debug.setLED(i, CruiseEnabled || clutch);
  debug.setLED(3, CruiseEnabled || CurrentGear > 0);
  debug.setLED(4, CruiseEnabled || ManualThrottle);
  for (int i = 5; i < 8; i++) debug.setLED(i, CruiseEnabled || brake);

  // Display (a '.' shares the position of the digit before it)
  char buf[24];
  char num[16];

  switch (debugPage) {
    case PAGE_SPEED:
      dtostrf(CurrentSpeed, 6, 2, num);
      snprintf(buf, sizeof(buf), "SP%s", num);
      break;

    case PAGE_RPM:
      dtostrf(CurrentRPM, 6, 1, num);
      snprintf(buf, sizeof(buf), "rp%s", num);
      break;

    case PAGE_GEAR: {
      // measured ratio = rpm / obd speed, compare it with the ratios in the sketch
      float ratio = (ObdSpeed > 0) ? CurrentRPM / ObdSpeed : 0;
      dtostrf(ratio, 5, 1, num);
      if (CurrentGear > 0) snprintf(buf, sizeof(buf), "g%d %s", CurrentGear, num);
      else                 snprintf(buf, sizeof(buf), "g- %s", num);
      break;
    }

    case PAGE_OBD:
      snprintf(buf, sizeof(buf), "obd %4d", (int)ObdSpeed);
      break;

    case PAGE_LEARN: {
      char up[16], down[16];
      dtostrf(kSlow, 4, 2, up);
      dtostrf(kFast, 4, 2, down);
      snprintf(buf, sizeof(buf), "U%sd%s", up, down);
      break;
    }

    case PAGE_VOLTAGE: {
      // Left: voltage the DAC pin should output, right: what the ADC reads (DAC -> ADC loopback).
      // Both are real pin voltages (0..3.3 V) and should match a multimeter.
      char adc[16];
      dtostrf(ExpectedDACPinVolts(), 4, 2, num);
      dtostrf(ReadThrottleInVolts(), 4, 2, adc);
      snprintf(buf, sizeof(buf), "%s %s", num, adc);
      break;
    }
  }

  debug.displayText(buf);
}
