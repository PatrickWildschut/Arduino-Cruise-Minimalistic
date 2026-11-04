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

float GetSpeed() {
    // wait for max      ->                  0.125 sec -> otherwise it will return 0
    float duration = pulseIn(SPEED_PIN, LOW, 125000) / 10000.0;

    if (duration == 0) return 0;

    return (1 / duration) * 38;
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
  analogWrite(THROTTLE_OUT, (int)(volts / 5.0 * 4095 + 0.5)); 
}

void SetDesiredSpeed(int value) {
    DesiredSpeed = max(CurrentSpeed, MINSPEED);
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

  CurrentVoltage = max(min(3.29, CurrentVoltage), MINIMALVOLTAGE);
}



