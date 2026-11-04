#include <TM1638plus.h>

extern int DesiredSpeed;
extern float CurrentSpeed;
extern float CurrentVoltage;

#define STB_PIN 3
#define CLK_PIN 4
#define DIO_PIN 5
TM1638plus debug(STB_PIN, CLK_PIN, DIO_PIN, false);  // false = Uno/Nano speed

float ShowVoltageTimeout = 0;

void DEBUG_START() {
    debug.displayBegin();
    debug.brightness(5);

    debug.displayText("CRUISE  ");
    delay(1000);
    debug.displayText("DEBUG   ");
    delay(1000);
}

void DEBUG_LOOP() {
  // Button press
  uint8_t buttons = debug.readButtons();

  // S1
  if (((buttons >> 0) & 1) == 1) {
    CurrentVoltage -= 0.005;
    CurrentVoltage = max(CurrentVoltage, 0);

    ShowVoltageTimeout = 2000;
  }

  // S8
  if (((buttons >> 7) & 1) == 1) {
    CurrentVoltage += 0.005;
    CurrentVoltage = min(CurrentVoltage, 5);

    ShowVoltageTimeout = 2000;
  }

  // Update screen and leds

  // Leds CLUTCH
  for (int i = 0; i < 3; i++) {
    debug.setLED(i, digitalRead(CLUTCH_PIN));
  }

  // Leds BRAKE
  for (int i = 5; i < 8; i++) {
    debug.setLED(i, !digitalRead(BRAKE_PIN));
  }

  // Screen Desired speed left Current speed right

  char buf[9];

  if (ShowVoltageTimeout > 0) {
    ShowVoltageTimeout -= 32;
    char num[8];

    dtostrf(CurrentVoltage, 5, 2, num);
    debug.displayText(num);
  } else {
    sprintf(buf, "%-3d  %3d", DesiredSpeed, (int)CurrentSpeed);
  }

  debug.displayText(buf);
  
}