
#include <AccelStepper.h>
#include <Servo.h>
#include <string.h>

// Soil moisture sensor (analog output)
const uint8_t SOIL_PIN = A0;

// ==================================================
// DC MOTOR CONFIGURATION
// ==================================================

// Motor order: FL, FR, RL, RR

const uint8_t IN1[] = {22, 24, 26, 28};
const uint8_t IN2[] = {23, 25, 27, 29};
const uint8_t EN[]  = {5, 6, 7, 8};

const uint8_t SPEED[] = {255, 255, 255, 255};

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

const unsigned long LINK_TIMEOUT_MS = 1500;

AccelStepper armStepper(
  AccelStepper::DRIVER,
  STEP_PIN,
  DIR_PIN
);

// ==================================================
// ULTRASONIC CONFIGURATION
// ==================================================

// Order: Front, Rear, Left, Right

const uint8_t TRIG[] = {33, 35, 37, 39};
const uint8_t ECHO[] = {34, 36, 38, 40};

float distances[4] = {-1, -1, -1, -1};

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

const unsigned long LEFT_CENTER_TO_FRONT = 600;

const unsigned long LEFT_SCAN_STEP_TIME = 110;

const unsigned long LEFT_REAR_TO_CENTER = 500;

const int LEFT_SCAN_STEPS = 10;

// ==================================================
// RIGHT SERVO - CALIBRATED SETTINGS
// ==================================================

const unsigned long RIGHT_CENTER_TO_FRONT = 600;

const unsigned long RIGHT_SCAN_STEP_TIME = 100;

const unsigned long RIGHT_REAR_TO_CENTER = 430;

const int RIGHT_SCAN_STEPS = 10;

// ==================================================
// SHARED RADAR SETTINGS
// ==================================================

const int ANGLE_STEP = 15;

const unsigned long SETTLE_TIME = 200;

const unsigned long SMALL_MOVE = 50;

const int MAX_SCAN_STEPS = 12;

// ==================================================
// RADAR DATA STORAGE
// ==================================================

float leftRadar[LEFT_SCAN_STEPS + 1];

float rightRadar[RIGHT_SCAN_STEPS + 1];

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

enum RadarState {

  RADAR_IDLE,

  RADAR_WAIT_MOVEMENT,

  RADAR_SETTLING,

  RADAR_READ_LEFT,

  RADAR_READ_RIGHT,

  RADAR_NEXT_STEP,

  RADAR_RETURNING,

  RADAR_FINAL_SETTLE
};

RadarState radarState = RADAR_IDLE;

bool scanning = false;

// Physical center must be confirmed manually.

bool centerConfirmed = false;

int scanIndex = 0;

unsigned long radarTime = 0;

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

    setMotor(i, dirs[i], SPEED[i]);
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

  for (uint8_t i = 0; i < 4; i++) {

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

  printDistance(distances[1]);

  Serial.print(F(" | Left: "));

  printDistance(distances[2]);

  Serial.print(F(" | Right: "));

  printDistance(distances[3]);

  Serial.print(F(" | Soil Moisture: "));
  Serial.print(analogRead(SOIL_PIN));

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

    return;
  }

  if (
    millis() - lastSensorTime < SENSOR_INTERVAL
  ) {

    return;
  }

  distances[currentSensor] = readDistance(
    TRIG[currentSensor],
    ECHO[currentSensor]
  );

  lastSensorTime = millis();

  currentSensor++;

  if (currentSensor >= 4) {

    currentSensor = 0;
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

  radarState = RADAR_IDLE;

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

  for (int i = 0; i <= LEFT_SCAN_STEPS; i++) {

    leftRadar[i] = -1;
  }

  for (int i = 0; i <= RIGHT_SCAN_STEPS; i++) {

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

  scanIndex = 0;

  Serial.println(F("=========================="));
  Serial.println(F("VIRABOT RADAR SCAN STARTED"));
  Serial.println(F("=========================="));

  // LEFT: Center to front - CW

  moveLeftServo(
    LEFT_CW,
    LEFT_CENTER_TO_FRONT
  );

  // RIGHT: Center to front - CCW

  moveRightServo(
    RIGHT_CCW,
    RIGHT_CENTER_TO_FRONT
  );

  radarState = RADAR_WAIT_MOVEMENT;

  return true;
}

// ==================================================
// PRINT LEFT RADAR READING
// ==================================================

void printLeftRadar(int index) {

  Serial.print(F("LEFT | Estimated angle: "));

  Serial.print(index * ANGLE_STEP);

  Serial.print(F(" deg | "));

  printDistance(leftRadar[index]);

  Serial.println();
}

// ==================================================
// PRINT RIGHT RADAR READING
// ==================================================

void printRightRadar(int index) {

  Serial.print(F("RIGHT | Estimated angle: "));

  Serial.print(index * ANGLE_STEP);

  Serial.print(F(" deg | "));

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

  for (int i = 0; i <= LEFT_SCAN_STEPS; i++) {

    printLeftRadar(i);
  }

  Serial.println(F("=========================="));
  Serial.println(F("RIGHT RADAR DATA"));
  Serial.println(F("=========================="));

  for (int i = 0; i <= RIGHT_SCAN_STEPS; i++) {

    printRightRadar(i);
  }

  Serial.println(F("=========================="));
}

// ==================================================
// RADAR STATE MACHINE
// ==================================================

void updateRadar() {

  if (!scanning) return;

  unsigned long now = millis();

  switch (radarState) {

    // ----------------------------------------------
    // Wait for independent servo timers
    // ----------------------------------------------

    case RADAR_WAIT_MOVEMENT:

      if (!leftMoving && !rightMoving) {

        radarTime = now;

        radarState = RADAR_SETTLING;
      }

      break;

    // ----------------------------------------------
    // Let both sensors stabilize
    // ----------------------------------------------

    case RADAR_SETTLING:

      if (now - radarTime >= SETTLE_TIME) {

        radarState = RADAR_READ_LEFT;
      }

      break;

    // ----------------------------------------------
    // Read left ultrasonic
    // ----------------------------------------------

    case RADAR_READ_LEFT:

      if (scanIndex <= LEFT_SCAN_STEPS) {

        leftRadar[scanIndex] = readDistance(
          TRIG[2],
          ECHO[2]
        );

        printLeftRadar(scanIndex);
      }

      radarTime = millis();

      radarState = RADAR_READ_RIGHT;

      break;

    // ----------------------------------------------
    // Read right ultrasonic separately
    // ----------------------------------------------

    case RADAR_READ_RIGHT:

      // Prevent ultrasonic interference.

      if (now - radarTime < SENSOR_INTERVAL) {

        break;
      }

      if (scanIndex <= RIGHT_SCAN_STEPS) {

        rightRadar[scanIndex] = readDistance(
          TRIG[3],
          ECHO[3]
        );

        printRightRadar(scanIndex);
      }

      radarState = RADAR_NEXT_STEP;

      break;

    // ----------------------------------------------
    // Continue staged scanning
    // ----------------------------------------------

    case RADAR_NEXT_STEP:

      if (scanIndex >= MAX_SCAN_STEPS) {

        Serial.println(
          F("Returning to estimated center")
        );

        // LEFT calibrated return: 590 ms CW

        moveLeftServo(
          LEFT_CW,
          LEFT_REAR_TO_CENTER
        );

        // RIGHT calibrated return: 430 ms CCW

        moveRightServo(
          RIGHT_CCW,
          RIGHT_REAR_TO_CENTER
        );

        radarState = RADAR_RETURNING;

        break;
      }

      scanIndex++;

      // LEFT performs 12 scanning movements.

      if (scanIndex <= LEFT_SCAN_STEPS) {

        moveLeftServo(
          LEFT_CCW,
          LEFT_SCAN_STEP_TIME
        );
      }

      // RIGHT performs 10 scanning movements.

      if (scanIndex <= RIGHT_SCAN_STEPS) {

        moveRightServo(
          RIGHT_CW,
          RIGHT_SCAN_STEP_TIME
        );
      }

      radarState = RADAR_WAIT_MOVEMENT;

      break;

    // ----------------------------------------------
    // Independent return-to-center durations
    // ----------------------------------------------

    case RADAR_RETURNING:

      if (!leftMoving && !rightMoving) {

        radarTime = now;

        radarState = RADAR_FINAL_SETTLE;
      }

      break;

    // ----------------------------------------------
    // Scan completed
    // ----------------------------------------------

    case RADAR_FINAL_SETTLE:

      if (now - radarTime >= SETTLE_TIME) {

        stopBothServos();

        scanning = false;

        radarState = RADAR_IDLE;

        distances[2] = -1;
        distances[3] = -1;

        Serial.println(F("=========================="));
        Serial.println(F("RADAR SCAN COMPLETE"));
        Serial.println(F("LEFT READINGS: 13"));
        Serial.println(F("RIGHT READINGS: 11"));
        Serial.println(F("TOTAL READINGS: 24"));

        Serial.println(
          F("Check physical center and send HOME")
        );

        Serial.println(F("=========================="));
      }

      break;

    case RADAR_IDLE:

      break;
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

  Serial3.print(F("OK "));

  Serial3.print(wheelCommand);

  Serial3.print(' ');

  Serial3.println(armCommand);
}

// ==================================================
// EXECUTE COMMAND
// ==================================================

bool executeCommand(const char* line) {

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

void processLine(
  const char* line,
  bool fromESP
) {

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

    if (fromESP) {

      sendStatus();
    }

  } else {

    Serial.println(
      F("Invalid command or robot busy")
    );

    if (fromESP) {

      Serial3.println(F("ERR"));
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

  Serial.begin(115200);

  Serial3.begin(57600);

  pinMode(SOIL_PIN, INPUT);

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

  for (uint8_t i = 0; i < 4; i++) {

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
  Serial.println(F("VIRABOT MEGA READY"));
  Serial.println(F("=========================="));

  Serial.println(F("4 DC Motors"));
  Serial.println(F("1 Stepper Motor"));
  Serial.println(F("4 Ultrasonic Sensors"));
  Serial.println(F("2 Calibrated Radar Servos"));

  Serial.println(F("=========================="));
  Serial.println(F("LEFT SERVO: D9"));
  Serial.println(F("Center to front: 600 ms"));
  Serial.println(F("Scan step: 100 ms"));
  Serial.println(F("Return to center: 590 ms"));
  Serial.println(F("Scanning steps: 12"));

  Serial.println(F("=========================="));
  Serial.println(F("RIGHT SERVO: D10"));
  Serial.println(F("Center to front: 600 ms"));
  Serial.println(F("Scan step: 100 ms"));
  Serial.println(F("Return to center: 430 ms"));
  Serial.println(F("Scanning steps: 10"));

  Serial.println(F("=========================="));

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

  // Keep servo timing responsive.

  updateServoMovement();

  checkWatchdog();

  // Run vertical arm.

  if (armMoving) {

    updateArmSpeed();

    armStepper.runSpeed();
  }

  // Receive ESP8266 commands.

  readCommands(
    Serial3,
    rx,
    rxLen,
    discardLine,
    true
  );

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

  // Run stepper again.

  if (armMoving) {

    updateArmSpeed();

    armStepper.runSpeed();
  }

  // Update scanning state machine.

  updateRadar();

  // Normal ultrasonic measurements.

  updateSensors();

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
