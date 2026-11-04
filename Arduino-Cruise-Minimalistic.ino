#define DEBUG            // comment this line out to disable debugging

#define BRAKE_PIN 9
#define CLUTCH_PIN 10
#define SPEED_PIN 11

#define THROTTLE_IN A5
#define THROTTLE_OUT A0

#ifdef DEBUG
  #include "debug.h"
#else
  #define DEBUG_START()
  #define DEBUG_LOOP()
#endif

// Variables
bool CruiseEnabled;
int DesiredSpeed;
float CurrentSpeed;
float CurrentVoltage;

void setup() {

  pinMode(THROTTLE_OUT, OUTPUT);
  pinMode(THROTTLE_IN, INPUT);

  // Finer reads and writes
  analogWriteResolution(12);
  analogReadResolution(12),

  pinMode(BRAKE_PIN, INPUT_PULLUP);
  pinMode(CLUTCH_PIN, INPUT_PULLUP);
  pinMode(SPEED_PIN, INPUT_PULLUP);

  CruiseEnabled = false;
  DesiredSpeed = 0;
  CurrentSpeed = 0;
  CurrentVoltage = 0;

  DEBUG_START();
}

void loop() {

  SetThrottle(CurrentVoltage);

  DEBUG_LOOP();

  delay(32);
}

void SetThrottle(float volts) {
  volts = constrain(volts, 0.0, 5.0);
  analogWrite(THROTTLE_OUT, (int)(volts / 5.0 * 4095 + 0.5)); 
}



