// ViraBot V14 Mega 2560. Rear HC-SR04 TRIG D41, ECHO D45. Tank D35/D36.
// D42-D44 reserved for separate pump hardware. Pump disabled unless explicitly configured.
#include <AccelStepper.h>
#include <Servo.h>
#include <string.h>
// Supervised station mode. NC switches to ground, open circuit stops motion.
const bool STATION_ARM = false;
const uint8_t LIMIT_TOP = 46, LIMIT_BOTTOM = 47;
unsigned long vcSeq=0, vcPrevious=0, vcStart=0;
long vcTarget=0;
int vcAmount=0;
bool vcDose=false;
const bool PUMP_ENABLED = false; // HIGH enables D44, IN1 LOW and IN2 HIGH
bool pumping = false;
unsigned long pumpStart;
void pumpOff() {
  if (PUMP_ENABLED) digitalWrite(44, LOW);
  pumping = false;
}
void initPump() {
  if (!PUMP_ENABLED) return;
  pumpOff();
  pinMode(44, OUTPUT);
  digitalWrite(42, LOW); digitalWrite(43, HIGH);
  pinMode(42, OUTPUT); pinMode(43, OUTPUT);
}

// Soil moisture sensor (analog output)
const uint8_t SOIL_PIN = A0;

// Battery voltage sensor module (typical 0-25V, 5:1 divider)
const uint8_t BATTERY_PIN = A1;
const float ADC_REFERENCE_V = 5.0f; // Measure Mega 5V for better accuracy
const float VOLTAGE_DIVIDER_RATIO = 5.0f; // Calibrate against multimeter

// Water tank: dedicated D35/D36 sensor (distances[1])
const float TANK_EMPTY_CM = 7.6f;
const float TANK_FULL_CM = 2.0f;
const unsigned long TELEMETRY_INTERVAL_MS = 1000UL;
unsigned long lastTelemetryTime = 0;

// ==================================================
// DC MOTOR CONFIGURATION
// ==================================================

// Motor order: FL, FR, RL, RR

const uint8_t IN1[] = {22, 24, 26, 28};
const uint8_t IN2[] = {23, 25, 27, 29};
const uint8_t EN[]  = {5, 6, 7, 8};

const uint8_t MOTOR_SPEED[] = {110, 110, 110, 110};

// ==================================================
// STEPPER MOTOR CONFIGURATION
// ==================================================

const uint8_t STEP_PIN = 30;
const uint8_t DIR_PIN = 31;
const uint8_t ENABLE_PIN = 32;

const float ARM_SPEED = 700.0;
const float ARM_ACCELERATION = 50.0;

const bool ENABLE_ACTIVE_LOW = true;
const bool HOLD_ARM_ON_STOP = true;

const unsigned long LINK_TIMEOUT_MS = 550;

// Local front obstacle safety (forward motion only)
const float FRONT_STOP_CM = 20.0f;
const unsigned long FRONT_MAX_AGE_MS = 1000UL;
unsigned long lastFrontReading = 0;
bool frontReadingValid = false;

AccelStepper armStepper(
  AccelStepper::DRIVER,
  STEP_PIN,
  DIR_PIN
);

// ==================================================
// ULTRASONIC CONFIGURATION
// ==================================================

// Order: Front, Tank, Left, Right, Rear (outward)

const uint8_t TRIG[] = {33, 35, 37, 39, 41};
const uint8_t ECHO[] = {34, 36, 38, 40, 45};

const uint8_t SONAR_COUNT = sizeof(TRIG) / sizeof(TRIG[0]);
static_assert(SONAR_COUNT == 5 && sizeof(ECHO)/sizeof(ECHO[0]) == SONAR_COUNT, "Sonar count");
float distances[SONAR_COUNT] = {-1, -1, -1, -1, -1};
const unsigned long PING_SPACING_MS = 65UL;
unsigned long sweepStartedMs = 0;

float readBatteryVoltage() {
  // Average samples to reduce ADC noise
  analogRead(BATTERY_PIN); // discard first reading after channel switch
  unsigned long sum = 0;
  for (uint8_t i = 0; i < 16; ++i) sum += analogRead(BATTERY_PIN);
  float adc = sum / 16.0f;
  return adc * ADC_REFERENCE_V / 1023.0f * VOLTAGE_DIVIDER_RATIO;
}

float getWaterPercent() {
  const float cm = distances[1];
  if (cm < 0) return -1.0f; // no echo / not measured yet
  float pct = (TANK_EMPTY_CM - cm) * 100.0f /
              (TANK_EMPTY_CM - TANK_FULL_CM);
  return constrain(pct, 0.0f, 100.0f);
}

unsigned long lastSweep = 0;
void sendTelemetry() {
  float water = millis()-lastSweep < 800 ? getWaterPercent() : -1;
  analogRead(SOIL_PIN);
  Serial.print(F("ADC ")); Serial.println(analogRead(SOIL_PIN));
  Serial.print(F("CAP2 ")); Serial.print(STATION_ARM); Serial.print(' '); Serial.println(PUMP_ENABLED);
  Serial.print(F("ID VIRABOT_PI_1 ")); Serial.println(PUMP_ENABLED);
  float battery = readBatteryVoltage();

  Serial.print(F("TELEM WATER "));
  if (water < 0) Serial.print(F("NA"));
  else Serial.print(water, 1);

  Serial.print(F(" BATTERY_V "));
  Serial.println(battery, 2);

}

// Send only complete sweeps. SENS front left right rear (cm), -1 = no echo.
void sendObstacleSweep() {
  lastSweep = millis();
  Serial.print(F("SENS "));

  Serial.print(distances[0], 1);
  Serial.print(' ');

  Serial.print(distances[2], 1);
  Serial.print(' ');

  Serial.print(distances[3], 1);
  Serial.print(' ');
  Serial.println(distances[4], 1);
}



const unsigned long SENSOR_INTERVAL = 200;
const unsigned long SENSOR_TIMEOUT = 30000UL;

unsigned long lastSensorTime = 0;
unsigned long lastSensorPrint = 0;

uint8_t currentSensor = 0;

// ==================================================
// SERVO CONFIGURATION
// ==================================================

const uint8_t LEFT_SERVO_PIN = 9;
const uint8_t RIGHT_SERVO_PIN = 10;

Servo leftServo;
Servo rightServo;

// Independent stop signals

const int LEFT_STOP = 1500;
const int RIGHT_STOP = 1500;

// Rotation signals

const int LEFT_CW = 1300;
const int LEFT_CCW = 1700;

const int RIGHT_CW = 1300;
const int RIGHT_CCW = 1700;

// ==================================================
// LEFT SERVO - CALIBRATED SETTINGS
// ==================================================

// Each row is center-to-front, continuous front-to-rear sweep,
// rear-to-center, and endpoint pause (all milliseconds).
const unsigned long CENTER_TO_FRONT[] = {510, 500};
const unsigned long FRONT_TO_REAR[] = {750, 1000};
const unsigned long REAR_TO_CENTER[] = {350, 500};
const unsigned long END_PAUSE[] = {600, 500};
const unsigned long CENTER_PAUSE_MS = 2000;
const unsigned long SMALL_MOVE = 50;
const int LAST_SAMPLE = 5;
float leftRadar[LAST_SAMPLE + 1];
float rightRadar[LAST_SAMPLE + 1];

// ==================================================
// SERVO MOVEMENT VARIABLES
// ==================================================

bool leftMoving = false;
bool rightMoving = false;

unsigned long leftMoveStart = 0;
unsigned long rightMoveStart = 0;

unsigned long leftMoveDuration = 0;
unsigned long rightMoveDuration = 0;

// ==================================================
// RADAR STATE MACHINE
// ==================================================

enum RadarState { RADAR_IDLE, TO_FRONT, FRONT_PAUSE, SWEEP, REAR_PAUSE,
                  TO_CENTER, CENTER_PAUSE };
RadarState phase[2] = {RADAR_IDLE, RADAR_IDLE};
unsigned long phaseStart[2];
unsigned long lastRadarPing;
int nextSample[2];
uint8_t preferredSide;
const unsigned long PING_GAP_MS = 65;
const uint8_t ENDPOINT_TRIES = 3;
uint8_t attempts[2][2];  // left/right, then front/rear
const unsigned long BENCH_ARM_MS = 15000;
const unsigned long BENCH_PULSE_MS = 500;
const uint8_t BENCH_PWM = 200;
bool benchMode = false;
bool benchArmed = false;
bool benchRunning = false;
unsigned long benchStart = 0;

bool scanning = false;

// Physical center must be confirmed manually.

bool centerConfirmed = false;





// ==================================================
// MOTOR VARIABLES
// ==================================================

const char* wheelCommand = "stop";
const char* armCommand = "stop";

bool armMoving = false;
bool armEnabled = false;

float currentArmSpeed = 0.0;
float targetArmSpeed = 0.0;

unsigned long lastRampTime = 0;
unsigned long lastLink = 0;
unsigned long lastDebug = 0;

// ==================================================
// UART VARIABLES
// ==================================================

char rx[48];

uint8_t rxLen = 0;

bool discardLine = false;

// USB Serial Monitor

char usbRx[48];

uint8_t usbLen = 0;

bool usbDiscard = false;

// ==================================================
// DC MOTOR CONTROL
// ==================================================

void setMotor(
  uint8_t i,
  int8_t dir,
  uint8_t speed
) {

  analogWrite(EN[i], 0);

  digitalWrite(
    IN1[i],
    dir > 0 ? HIGH : LOW
  );

  digitalWrite(
    IN2[i],
    dir < 0 ? HIGH : LOW
  );

  analogWrite(
    EN[i],
    dir == 0 ? 0 : speed
  );
}

void setWheels(
  const char* name,
  int8_t fl,
  int8_t fr,
  int8_t rl,
  int8_t rr
) {

  const int8_t dirs[] = {
    fl, fr, rl, rr
  };

  for (uint8_t i = 0; i < 4; i++) {

    setMotor(i, dirs[i], benchRunning ? BENCH_PWM : MOTOR_SPEED[i]);
  }

  wheelCommand = name;
}

void stopMotors() {

  setWheels("stop", 0, 0, 0, 0);
}

// ==================================================
// WHEEL COMMANDS
// ==================================================

bool moveWheels(const char* cmd) {

  if (!strcmp(cmd, "stop")) {

    stopMotors();

    return true;
  }

  // Fail closed if front sensor is missing, stale, or too close.
  if (!strcmp(cmd, "forward")) {
    if (!frontReadingValid ||
        millis() - lastFrontReading > FRONT_MAX_AGE_MS ||
        distances[0] <= 0 ||
        distances[0] <= FRONT_STOP_CM) {
      stopMotors();
      Serial.println(F("FORWARD BLOCKED: FRONT OBSTACLE / NO DATA"));
      return false;
    }
  }

  // Keep chassis stationary during scanning
  // and manual servo calibration.

  if (scanning || leftMoving || rightMoving) {

    stopMotors();

    return false;
  }

  if (!strcmp(cmd, "forward")) {

    setWheels("forward", 1, 1, 1, -1);

  } else if (!strcmp(cmd, "backward")) {

    setWheels("backward", -1, -1, -1, 1);

  } else if (!strcmp(cmd, "left")) {

    setWheels("left", 1, -1, 1, 1);

  } else if (!strcmp(cmd, "right")) {

    setWheels("right", -1, 1, -1, -1);

  } else if (!strcmp(cmd, "strafe_left")) {

    setWheels("strafe_left", 1, -1, -1, -1);

  } else if (!strcmp(cmd, "strafe_right")) {

    setWheels("strafe_right", -1, 1, 1, 1);

  } else {

    stopMotors();

    return false;
  }

  Serial.print(F("Wheel command: "));
  Serial.println(wheelCommand);

  return true;
}

// ==================================================
// STOP STEPPER MOTOR
// ==================================================

void stopArm() {

  targetArmSpeed = 0.0;
  currentArmSpeed = 0.0;

  armStepper.setSpeed(0);

  armMoving = false;
  armCommand = "stop";

  if (!HOLD_ARM_ON_STOP && armEnabled) {

    armStepper.disableOutputs();

    armEnabled = false;
  }
}

// ==================================================
// ARM MOVEMENT
// ==================================================

bool moveArm(const char* cmd) {

  if (!strcmp(cmd, "stop")) {

    stopArm();

    return true;
  }

  if (scanning || leftMoving || rightMoving) {

    return false;
  }

  if (strcmp(cmd, "up") && strcmp(cmd, "down")) {

    stopArm();

    return false;
  }

  if (!armEnabled) {

    armStepper.enableOutputs();

    armEnabled = true;
  }

  bool up = !strcmp(cmd, "up");

  // UP   = Negative speed
  // DOWN = Positive speed

  targetArmSpeed = up ? -ARM_SPEED : ARM_SPEED;

  if (!armMoving) {

    currentArmSpeed = 0.0;

    armStepper.setSpeed(0);

    lastRampTime = micros();
  }

  armMoving = true;

  armCommand = up ? "up" : "down";

  // Invalidate old distances while measurements pause.

  for (uint8_t i = 0; i < SONAR_COUNT; i++) {

    distances[i] = -1;
  }

  Serial.print(F("Arm command: "));
  Serial.println(armCommand);

  return true;
}

// ==================================================
// GRADUAL ARM ACCELERATION
// ==================================================

void updateArmSpeed() {

  if (!armMoving) return;

  unsigned long now = micros();

  unsigned long elapsed = now - lastRampTime;

  if (elapsed < 10000UL) return;

  lastRampTime = now;

  float dt = elapsed / 1000000.0f;

  if (dt > 0.05f) {

    dt = 0.05f;
  }

  float change = ARM_ACCELERATION * dt;

  if (currentArmSpeed < targetArmSpeed) {

    currentArmSpeed += change;

    if (currentArmSpeed > targetArmSpeed) {

      currentArmSpeed = targetArmSpeed;
    }

  } else if (currentArmSpeed > targetArmSpeed) {

    currentArmSpeed -= change;

    if (currentArmSpeed < targetArmSpeed) {

      currentArmSpeed = targetArmSpeed;
    }
  }

  armStepper.setSpeed(currentArmSpeed);
}

// ==================================================
// ULTRASONIC MEASUREMENT
// ==================================================

float readDistance(uint8_t trig, uint8_t echo) {

  digitalWrite(trig, LOW);

  delayMicroseconds(2);

  digitalWrite(trig, HIGH);

  delayMicroseconds(10);

  digitalWrite(trig, LOW);

  unsigned long duration = pulseIn(
    echo,
    HIGH,
    SENSOR_TIMEOUT
  );

  if (duration == 0) {

    return -1;
  }

  return duration * 0.0343f / 2.0f;
}

// ==================================================
// PRINT DISTANCE
// ==================================================

void printDistance(float distance) {

  if (distance < 0) {

    Serial.print(F("NO ECHO / UNAVAILABLE"));

  } else {

    Serial.print(distance, 1);

    Serial.print(F(" cm"));
  }
}

// ==================================================
// PRINT NORMAL SENSOR READINGS
// ==================================================

void printSensors() {

  Serial.print(F("Front: "));

  printDistance(distances[0]);

  Serial.print(F(" | Rear: "));

  printDistance(distances[4]);
  Serial.print(F(" | Tank: "));
  printDistance(distances[1]);

  Serial.print(F(" | Left: "));

  printDistance(distances[2]);

  Serial.print(F(" | Right: "));

  printDistance(distances[3]);

  Serial.print(F(" | Soil Moisture: "));
  Serial.print(analogRead(SOIL_PIN));

  Serial.print(F(" | Water Tank: "));
  float waterPct = getWaterPercent();
  if (waterPct < 0) Serial.print(F("UNAVAILABLE"));
  else {
    Serial.print(waterPct, 1);
    Serial.print(F("%"));
  }

  Serial.print(F(" | Battery: "));
  Serial.print(readBatteryVoltage(), 2);
  Serial.print(F(" V"));

  if (!centerConfirmed) {

    Serial.print(F(" | CENTER NOT CONFIRMED"));
  }

  Serial.println();
}

// ==================================================
// NORMAL SENSOR MEASUREMENTS
// ==================================================

void updateSensors() {

  // Avoid blocking the stepper or servo timing.

  if (
    armMoving ||
    scanning ||
    leftMoving ||
    rightMoving
  ) {

    currentSensor = 0;
    return;
  }

  if (
    millis() - lastSensorTime < PING_SPACING_MS
  ) {

    return;
  }

  lastSensorTime = millis();  // start-to-start spacing, independent of echo duration
  if (currentSensor == 0) sweepStartedMs = lastSensorTime;
  distances[currentSensor] = readDistance(
    TRIG[currentSensor],
    ECHO[currentSensor]
  );

  // Enforce a local stop without depending on ROS or WiFi.
  if (currentSensor == 0) {
    lastFrontReading = millis();
    frontReadingValid = distances[0] > 0;
    if (!strcmp(wheelCommand, "forward") &&
        (!frontReadingValid || distances[0] <= FRONT_STOP_CM)) {
      stopMotors();
      Serial.println(F("EMERGENCY STOP: FRONT OBSTACLE / NO ECHO"));
    }
  }

  if (++currentSensor >= SONAR_COUNT) {
    currentSensor = 0;
    // Discard a sweep interrupted by a long pause.
    if (millis() - sweepStartedMs < 400UL) sendObstacleSweep();
  }
}

// ==================================================
// STOP LEFT SERVO
// ==================================================

void stopLeftServo() {

  leftServo.writeMicroseconds(LEFT_STOP);

  leftMoving = false;
}

// ==================================================
// STOP RIGHT SERVO
// ==================================================

void stopRightServo() {

  rightServo.writeMicroseconds(RIGHT_STOP);

  rightMoving = false;
}

// ==================================================
// STOP BOTH SERVOS
// ==================================================

void stopBothServos() {

  stopLeftServo();

  stopRightServo();
}

// ==================================================
// START LEFT SERVO MOVEMENT
// ==================================================

void moveLeftServo(
  int signal,
  unsigned long duration
) {

  leftServo.writeMicroseconds(signal);

  leftMoveStart = millis();

  leftMoveDuration = duration;

  leftMoving = true;
}

// ==================================================
// START RIGHT SERVO MOVEMENT
// ==================================================

void moveRightServo(
  int signal,
  unsigned long duration
) {

  rightServo.writeMicroseconds(signal);

  rightMoveStart = millis();

  rightMoveDuration = duration;

  rightMoving = true;
}

// ==================================================
// INDEPENDENT SERVO TIMERS
// ==================================================

void updateServoMovement() {

  unsigned long now = millis();

  if (
    leftMoving &&
    now - leftMoveStart >= leftMoveDuration
  ) {

    stopLeftServo();
  }

  if (
    rightMoving &&
    now - rightMoveStart >= rightMoveDuration
  ) {

    stopRightServo();
  }
}

// ==================================================
// ABORT RADAR SCAN
// ==================================================

void abortRadar() {

  bool positionChanged =
    scanning || leftMoving || rightMoving;

  stopBothServos();

  scanning = false;

  phase[0] = phase[1] = RADAR_IDLE;

  if (positionChanged) {

    centerConfirmed = false;

    distances[2] = -1;
    distances[3] = -1;
  }

  Serial.println(F("RADAR STOPPED"));
}

// ==================================================
// RESET RADAR ARRAYS
// ==================================================

void clearRadarData() {

  for (int i = 0; i <= LAST_SAMPLE; i++) {

    leftRadar[i] = -1;
  }

  for (int i = 0; i <= LAST_SAMPLE; i++) {

    rightRadar[i] = -1;
  }
}

// ==================================================
// START COMPLETE RADAR SCAN
// ==================================================

bool startScan() {

  if (
    scanning ||
    leftMoving ||
    rightMoving
  ) {

    return false;
  }

  if (!centerConfirmed) {

    Serial.println(
      F("Center sensors first and send HOME")
    );

    return false;
  }

  stopMotors();

  stopArm();

  clearRadarData();

  distances[2] = -1;
  distances[3] = -1;

  scanning = true;

  centerConfirmed = false;



  Serial.println(F("=========================="));
  Serial.println(F("VIRABOT RADAR SCAN STARTED"));
  Serial.println(F("=========================="));

  memset(attempts, 0, sizeof(attempts));
  preferredSide = 0;
  nextSample[0] = nextSample[1] = 0;
  lastRadarPing = millis();
  moveLeftServo(LEFT_CW, CENTER_TO_FRONT[0]);
  moveRightServo(RIGHT_CCW, CENTER_TO_FRONT[1]);
  phase[0] = phase[1] = TO_FRONT;

  return true;
}

// ==================================================
// PRINT LEFT RADAR READING
// ==================================================

void printLeftRadar(int index) {

  Serial.print(F("LEFT | Sweep sample: "));

  Serial.print(index);

  Serial.print(F("/5 | "));

  printDistance(leftRadar[index]);

  Serial.println();
}

// ==================================================
// PRINT RIGHT RADAR READING
// ==================================================

void printRightRadar(int index) {

  Serial.print(F("RIGHT | Sweep sample: "));

  Serial.print(index);

  Serial.print(F("/5 | "));

  printDistance(rightRadar[index]);

  Serial.println();
}

// ==================================================
// PRINT COMPLETE RADAR DATA
// ==================================================

void printRadarData() {

  Serial.println(F("=========================="));
  Serial.println(F("LEFT RADAR DATA"));
  Serial.println(F("=========================="));

  for (int i = 0; i <= LAST_SAMPLE; i++) {

    printLeftRadar(i);
  }

  Serial.println(F("=========================="));
  Serial.println(F("RIGHT RADAR DATA"));
  Serial.println(F("=========================="));

  for (int i = 0; i <= LAST_SAMPLE; i++) {

    printRightRadar(i);
  }

  Serial.println(F("=========================="));
}

// ==================================================
// RADAR STATE MACHINE
// ==================================================

// Independent motion clocks allow both servos to run at once.
void advanceSide(uint8_t side, unsigned long now) {
  bool moving = side == 0 ? leftMoving : rightMoving;
  unsigned long elapsed = now - phaseStart[side];
  switch (phase[side]) {
    case TO_FRONT:
      if (moving) return;
      phase[side] = FRONT_PAUSE;
      break;
    case FRONT_PAUSE:
      if (elapsed < END_PAUSE[side]) return;
      if (side == 0) moveLeftServo(LEFT_CCW, FRONT_TO_REAR[0]);
      else moveRightServo(RIGHT_CW, FRONT_TO_REAR[1]);
      nextSample[side] = 1;
      phase[side] = SWEEP;
      break;
    case SWEEP:
      if (moving) return;
      nextSample[side] = LAST_SAMPLE;
      phase[side] = REAR_PAUSE;
      break;
    case REAR_PAUSE:
      if (elapsed < END_PAUSE[side]) return;
      if (side == 0) moveLeftServo(LEFT_CW, REAR_TO_CENTER[0]);
      else moveRightServo(RIGHT_CCW, REAR_TO_CENTER[1]);
      phase[side] = TO_CENTER;
      break;
    case TO_CENTER:
      if (moving) return;
      phase[side] = CENTER_PAUSE;
      break;
    case CENTER_PAUSE:
      if (elapsed < CENTER_PAUSE_MS) return;
      phase[side] = RADAR_IDLE;
      break;
    case RADAR_IDLE:
      return;
  }
  phaseStart[side] = now;
}

// Avoid blocking on an echo close to either servo's stop deadline.
bool nearServoStop(bool moving, unsigned long elapsed, unsigned long duration) {
  return moving && elapsed + SENSOR_TIMEOUT / 1000 + 6 >= duration;
}

void sampleRadar(unsigned long now) {
  if (now - lastRadarPing < PING_GAP_MS ||
      nearServoStop(leftMoving, now - leftMoveStart, leftMoveDuration) ||
      nearServoStop(rightMoving, now - rightMoveStart, rightMoveDuration)) return;
  for (uint8_t i = 0; i < 2; ++i) {
    uint8_t side = (preferredSide + i) % 2;
    int index = nextSample[side];
    unsigned long elapsed = now - phaseStart[side];
    bool endpoint = ((phase[side] == FRONT_PAUSE && index == 0) ||
                     (phase[side] == REAR_PAUSE && index == LAST_SAMPLE)) &&
                    elapsed >= 50;
    bool interior = phase[side] == SWEEP && index < LAST_SAMPLE &&
                    elapsed >= FRONT_TO_REAR[side] * index / LAST_SAMPLE;
    if (!endpoint && !interior) continue;
    lastRadarPing = now;
    float cm = readDistance(TRIG[2 + side], ECHO[2 + side]);
    preferredSide = 1 - side;
    if (endpoint) {
      uint8_t endIndex = index == 0 ? 0 : 1;
      uint8_t count = ++attempts[side][endIndex];
      // Reserve an alternating ping for the other sonar and its stop guard.
      const unsigned long reserve = 2 * PING_GAP_MS + SENSOR_TIMEOUT / 1000 + 12;
      if (cm <= 0 && count < ENDPOINT_TRIES && elapsed + reserve < END_PAUSE[side]) {
        return;  // Same index, no additional motor rotation or delay.
      }
      if (cm <= 0) cm = -1;
    }
    if (side == 0) {
      leftRadar[index] = cm;
      printLeftRadar(index);
    } else {
      rightRadar[index] = cm;
      printRightRadar(index);
    }
    nextSample[side]++;
    return;
  }
}

void updateRadar() {
  if (!scanning) return;
  unsigned long now = millis();
  advanceSide(0, now);
  advanceSide(1, now);
  sampleRadar(millis());
  if (phase[0] == RADAR_IDLE && phase[1] == RADAR_IDLE) {
    scanning = false;
    distances[2] = distances[3] = -1;
    Serial.print(F("V14 attempts L0 L5 R0 R5:"));
    for (uint8_t side = 0; side < 2; ++side) {
      for (uint8_t endIndex = 0; endIndex < 2; ++endIndex) {
        Serial.print(' ');
        Serial.print(attempts[side][endIndex]);
      }
    }
    Serial.println();
    Serial.println(F("RADAR SCAN COMPLETE"));
    Serial.println(F("Check physical center and send HOME"));
  }
}

// ==================================================
// MANUAL SERVO CORRECTIONS
// ==================================================

bool adjustServo(const char* command) {

  if (
    scanning ||
    leftMoving ||
    rightMoving
  ) {

    return false;
  }

  int selectedServo = -1;
  int signal = 1500;

  if (!strcmp(command, "LCW")) {

    selectedServo = 0;
    signal = LEFT_CW;

  } else if (!strcmp(command, "LCCW")) {

    selectedServo = 0;
    signal = LEFT_CCW;

  } else if (!strcmp(command, "RCW")) {

    selectedServo = 1;
    signal = RIGHT_CW;

  } else if (!strcmp(command, "RCCW")) {

    selectedServo = 1;
    signal = RIGHT_CCW;

  } else {

    return false;
  }

  stopMotors();

  stopArm();

  centerConfirmed = false;

  distances[2] = -1;
  distances[3] = -1;

  if (selectedServo == 0) {

    moveLeftServo(signal, SMALL_MOVE);

  } else {

    moveRightServo(signal, SMALL_MOVE);
  }

  return true;
}

// ==================================================
// UART STATUS
// ==================================================

void sendStatus() {

  Serial.print(F("OK "));

  Serial.print(wheelCommand);

  Serial.print(' ');

  Serial.println(armCommand);
}

// ==================================================
// EXECUTE COMMAND
// ==================================================

void vcDone(int n) {
  Serial.print(F("DONE ")); Serial.print(vcSeq); Serial.print(' '); Serial.println(n);
  vcSeq=0;
}
void vcStop() {
  vcSeq=0;
  pumpOff(); stopArm(); stopMotors();
}
void vcUpdate() {
  if (STATION_ARM && (armMoving || (vcSeq && vcDose)) &&
      (digitalRead(LIMIT_TOP)==HIGH || digitalRead(LIMIT_BOTTOM)==HIGH)) {
    vcStop(); Serial.println(F("FAULT LIMIT")); return;
  }
  if (!vcSeq) return;
  if (millis()-lastLink>=LINK_TIMEOUT_MS || millis()-vcStart>14500UL) {
    vcStop(); Serial.println(F("FAULT TIMEOUT")); return;
  }
  if (vcDose) {
    if (millis()-vcStart >= (unsigned long)vcAmount) {
      pumpOff(); vcDone(vcAmount);
    }
  } else if (armStepper.currentPosition()==vcTarget) {
    stopArm(); vcDone(vcAmount);
  } else if (!armMoving) {
    vcStop(); Serial.println(F("FAULT INTERRUPTED"));
  }
}
bool stationCommand(const char* line) {
  if (vcSeq || pumping || armMoving || scanning || leftMoving || rightMoving ||
      strcmp(wheelCommand,"stop")) return false;
  unsigned long seq; char op[7],extra; long n;
  if (sscanf(line,"VC %lu %6s %ld %c",&seq,op,&n,&extra)!=3 ||
      !seq || seq==vcPrevious || n<0 || n>3500) return false;
  vcPrevious=seq;
  if (!strcmp(op,"READ") && n==0) {
    vcSeq=seq; analogRead(SOIL_PIN); vcDone(analogRead(SOIL_PIN)); return true;
  }
  vcDose=!strcmp(op,"PULSE");
  if (vcDose) {
    if (STATION_ARM && (digitalRead(LIMIT_TOP) || digitalRead(LIMIT_BOTTOM))) return false;
    if (!PUMP_ENABLED || n<1 || n>500 || millis()-lastSweep>800 ||
        getWaterPercent()<=10) return false;
    pumping=true; pumpStart=millis(); digitalWrite(44,HIGH);
  } else {
    bool up=!strcmp(op,"UP");
    if ((!up && strcmp(op,"DOWN")) || !STATION_ARM || n<1 ||
        digitalRead(LIMIT_TOP) || digitalRead(LIMIT_BOTTOM)) return false;
    vcTarget=armStepper.currentPosition()+(up?-n:n);
    if (!moveArm(up?"up":"down")) return false;
  }
  vcSeq=seq; vcAmount=(int)n; vcStart=lastLink=millis();
  return true;
}

bool executeCommand(const char* line) {
  if (!strcmp(line,"X")) vcStop();
  if (vcSeq && strcmp(line,"S")) { vcStop(); return false; }
  if (!strncmp(line,"VC ",3)) return stationCommand(line);

  if (!strcmp(line,"X") || !strcmp(line,"P OFF")) pumpOff();
  if (!strcmp(line,"P OFF")) return true;
  if (!strcmp(line,"P ON")) {
    if (!PUMP_ENABLED || armMoving || scanning || strcmp(wheelCommand,"stop")) return false;
    if (!pumping) { pumpStart=millis(); pumping=true; digitalWrite(44,HIGH); }
    return true;
  }
  if (pumping && strcmp(line,"S")) return false;
  if (armMoving && !strncmp(line,"W ",2) && strcmp(line,"W stop")) return false;
  if (strcmp(wheelCommand,"stop") && !strncmp(line,"A ",2) && strcmp(line,"A stop")) return false;
  // DC motor commands

  if (!strncmp(line, "W ", 2)) {

    return moveWheels(line + 2);

  // Stepper motor commands

  } else if (!strncmp(line, "A ", 2)) {

    return moveArm(line + 2);

  // Communication heartbeat

  } else if (!strcmp(line, "S")) {

    return true;

  // Stop all movement

  } else if (!strcmp(line, "X")) {

    stopMotors();

    stopArm();

    abortRadar();

    return true;

  // Complete radar scan

  } else if (!strcmp(line, "SCAN")) {

    return startScan();

  // Confirm physical center

  } else if (!strcmp(line, "HOME")) {

    if (
      scanning ||
      leftMoving ||
      rightMoving ||
      armMoving ||
      strcmp(wheelCommand, "stop")
    ) {

      return false;
    }

    centerConfirmed = true;

    Serial.println(F("Physical center confirmed"));

    return true;

  // Stop scanners for manual centering

  } else if (!strcmp(line, "CENTER")) {

    stopMotors();

    stopArm();

    abortRadar();

    centerConfirmed = false;

    Serial.println(
      F("Use LCW LCCW RCW RCCW to align")
    );

    Serial.println(
      F("Send HOME when both sensors are centered")
    );

    return true;

  // Current ultrasonic distances

  } else if (!strcmp(line, "DIST")) {

    printSensors();

    return true;

  // Soil moisture sensor test (USB Serial Monitor)

  } else if (!strcmp(line, "SOIL")) {

    if (armMoving || scanning || leftMoving || rightMoving ||
        strcmp(wheelCommand, "stop")) {
      return false;
    }

    Serial.print(F("Soil Moisture: "));
    Serial.println(analogRead(SOIL_PIN));
    return true;

  // Last radar scan data

  } else if (!strcmp(line, "RADAR")) {

    if (scanning || armMoving || leftMoving || rightMoving) {

      return false;
    }

    printRadarData();

    return true;

  // Manual servo movements

  } else if (
    !strcmp(line, "LCW") ||
    !strcmp(line, "LCCW") ||
    !strcmp(line, "RCW") ||
    !strcmp(line, "RCCW")
  ) {

    return adjustServo(line);
  }

  return false;
}

// ==================================================
// PROCESS SERIAL COMMAND
// ==================================================

// USB-only bench interlock. While active, normal driving is locked out.
void benchStop() {
  stopMotors();
  benchArmed = false;
  benchRunning = false;
}

void updateBench() {
  if (!benchMode) return;
  unsigned long elapsed = millis() - benchStart;
  if ((benchRunning && elapsed >= BENCH_PULSE_MS) ||
      (benchArmed && elapsed >= BENCH_ARM_MS)) {
    benchStop();
    Serial.println(F("BENCH STOPPED"));
  }
}

void handleBench(const char* line, bool fromESP) {
  updateBench();
  if (!strcmp(line, "X") || !strcmp(line, "W stop")) {
    benchStop();
    if (fromESP) sendStatus();
    return;
  }
  if (fromESP || benchRunning) return;
  if (!strcmp(line, "BENCH ARM")) {
    if (scanning || armMoving || leftMoving || rightMoving || strcmp(wheelCommand, "stop")) {
      Serial.println(F("BENCH BUSY"));
      return;
    }
    benchMode = true;
    benchArmed = true;
    benchStart = millis();
    Serial.println(F("BENCH ARMED 15s"));
    return;
  }
  if (!strcmp(line, "BENCH EXIT")) {
    benchStop();
    benchMode = false;
    Serial.println(F("BENCH EXITED"));
    return;
  }
  if (benchArmed && (!strcmp(line, "BENCH LEFT") || !strcmp(line, "BENCH RIGHT"))) {
    benchArmed = false;
    benchRunning = true;
    benchStart = millis();
    lastLink = benchStart;
    if (!moveWheels(!strcmp(line, "BENCH LEFT") ? "strafe_left" : "strafe_right")) {
      benchStop();
    }
    return;
  }
  benchArmed = false;
  Serial.println(F("BENCH DISARMED"));
}

void processLine(
  const char* line,
  bool fromESP
) {

  if (!strncmp(line,"BENCH",5)) return;
  if (strcmp(line, "S")) {

    Serial.print(F("Received: "));

    Serial.println(line);
  }

  bool ok = executeCommand(line);

  if (ok) {

    // Preserve existing control watchdog.

    if (
      !strncmp(line, "W ", 2) ||
      !strncmp(line, "A ", 2) ||
      !strcmp(line, "S") ||
      !strcmp(line, "X")
    ) {

      lastLink = millis();
    }

    if (!fromESP) {

      sendStatus();
    }

  } else {

    Serial.println(
      F("Invalid command or robot busy")
    );

    if (!fromESP) {

      Serial.println(F("ERR"));
    }
  }
}

// ==================================================
// SERIAL PARSER
// ==================================================

void readCommands(
  HardwareSerial &port,
  char* buffer,
  uint8_t &length,
  bool &discard,
  bool fromESP
) {

  for (
    uint8_t n = 0;
    n < 16 && port.available();
    n++
  ) {

    char c = port.read();

    if (c == '\n') {

      if (!discard && length) {

        buffer[length] = '\0';

        processLine(buffer, fromESP);
      }

      length = 0;

      discard = false;

    } else if (
      c != '\r' && !discard
    ) {

      if (length < 47) {

        buffer[length++] = c;

      } else {

        discard = true;
      }
    }
  }
}

// ==================================================
// COMMUNICATION WATCHDOG
// ==================================================

void checkWatchdog() {

  if (!strcmp(wheelCommand, "forward") &&
      (!frontReadingValid ||
       millis() - lastFrontReading > FRONT_MAX_AGE_MS ||
       distances[0] <= 0 ||
       distances[0] <= FRONT_STOP_CM)) {
    stopMotors();
    Serial.println(F("FORWARD STOP: FRONT DATA STALE / OBSTACLE"));
  }

  if (millis() - lastLink >= LINK_TIMEOUT_MS) {

    if (strcmp(wheelCommand, "stop")) {

      stopMotors();

      Serial.println(
        F("Wheel communication timeout")
      );
    }

    if (armMoving) {

      stopArm();

      Serial.println(
        F("Arm communication timeout")
      );
    }
  }
}

// ==================================================
// SETUP
// ==================================================

void setup() {

  if (STATION_ARM) {
    pinMode(LIMIT_TOP,INPUT_PULLUP); pinMode(LIMIT_BOTTOM,INPUT_PULLUP);
  }
  Serial.begin(115200);

  initPump();

  pinMode(SOIL_PIN, INPUT);
  pinMode(BATTERY_PIN, INPUT);

  // ---------------- DC Motors ----------------

  for (uint8_t i = 0; i < 4; i++) {

    pinMode(EN[i], OUTPUT);

    digitalWrite(EN[i], LOW);

    pinMode(IN1[i], OUTPUT);

    pinMode(IN2[i], OUTPUT);
  }

  stopMotors();

  // ---------------- Stepper Motor ----------------

  armStepper.setPinsInverted(
    false,
    false,
    ENABLE_ACTIVE_LOW
  );

  armStepper.setEnablePin(ENABLE_PIN);

  armStepper.setMaxSpeed(ARM_SPEED);

  armStepper.setMinPulseWidth(5);

  armStepper.disableOutputs();

  // ---------------- Ultrasonic Sensors ----------------

  for (uint8_t i = 0; i < SONAR_COUNT; i++) {

    pinMode(TRIG[i], OUTPUT);

    digitalWrite(TRIG[i], LOW);

    pinMode(ECHO[i], INPUT);
  }

  // ---------------- Continuous Servos ----------------

  leftServo.attach(LEFT_SERVO_PIN);

  rightServo.attach(RIGHT_SERVO_PIN);

  stopBothServos();

  // Do not automatically rotate servos.
  // Their actual angles are unknown at startup.

  centerConfirmed = false;

  clearRadarData();

  lastLink = millis();

  lastRampTime = micros();

  lastSensorTime = millis();

  // ---------------- Startup Information ----------------

  Serial.println(F("=========================="));
  Serial.println(F("VIRABOT MEGA READY V14"));
  Serial.println(F("=========================="));

  Serial.println(F("4 DC Motors"));
  Serial.println(F("1 Stepper Motor"));
  Serial.println(F("4 Ultrasonic Sensors"));
  Serial.println(F("Water tank: dedicated D35/D36 sensor"));
  Serial.println(F("Battery voltage sensor: A1"));
  Serial.println(F("2 Calibrated Radar Servos"));

  Serial.println(F("=========================="));
  Serial.println(F("Left D9 and right D10: simultaneous continuous sweeps"));
  Serial.println(F("Commands:"));

  Serial.println(F("HOME - Confirm center"));
  Serial.println(F("SCAN - Start radar"));
  Serial.println(F("CENTER - Manual centering"));

  Serial.println(F("LCW - Left small CW"));
  Serial.println(F("LCCW - Left small CCW"));

  Serial.println(F("RCW - Right small CW"));
  Serial.println(F("RCCW - Right small CCW"));

  Serial.println(F("DIST - Sensor readings"));
  Serial.println(F("SOIL - Soil moisture raw reading"));
  Serial.println(F("RADAR - Stored scan data"));
  Serial.println(F("X - Stop everything"));

  Serial.println(F("=========================="));
}

// ==================================================
// MAIN LOOP
// ==================================================

void loop() {
  vcUpdate();
  if (!vcSeq && pumping && millis()-pumpStart >= 500) pumpOff();
  updateBench();

  // Keep servo timing responsive.

  updateServoMovement();

  checkWatchdog();

  // Run vertical arm.

  if (armMoving) {

    updateArmSpeed();

    vcUpdate();
    if (armMoving) armStepper.runSpeed();
    vcUpdate();
  }

  updateServoMovement();

  // Receive Serial Monitor commands.

  readCommands(
    Serial,
    usbRx,
    usbLen,
    usbDiscard,
    false
  );

  updateServoMovement();

  checkWatchdog();

  updateBench();
  if (benchMode) return;  // No blocking sensor reads during a wheel pulse.

  // Run stepper again.

  if (armMoving) {

    updateArmSpeed();

    vcUpdate();
    if (armMoving) armStepper.runSpeed();
    vcUpdate();
  }

  // Update scanning state machine.

  updateRadar();

  // Normal ultrasonic measurements.

  if (!pumping) updateSensors();

  // Send latest water and battery telemetry to ESP8266 every second.
  if (millis() - lastTelemetryTime >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryTime = millis();
    sendTelemetry();
  }

  // Display normal readings every second.

  if (
    !scanning &&
    !armMoving &&
    !leftMoving &&
    !rightMoving
  ) {

    if (millis() - lastSensorPrint >= 1000) {

      lastSensorPrint = millis();

      printSensors();
    }
  }

  updateServoMovement();

  checkWatchdog();
}
