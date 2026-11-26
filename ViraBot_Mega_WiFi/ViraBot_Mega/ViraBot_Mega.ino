
#include <AccelStepper.h>
#include <string.h>

// ==================== DC Motor Pins ====================

// Motor order: FL, FR, RL, RR

const uint8_t IN1[] = {22, 24, 26, 28};
const uint8_t IN2[] = {23, 25, 27, 29};
const uint8_t EN[]  = {5, 6, 7, 8};

const uint8_t SPEED[] = {255, 255, 250, 240};

// ==================== Stepper Motor ====================

const uint8_t STEP_PIN = 30;
const uint8_t DIR_PIN = 31;
const uint8_t ENABLE_PIN = 32;

const float ARM_SPEED = 700.0;
const float ARM_ACCELERATION = 100.0;

const bool ENABLE_ACTIVE_LOW = true;
const bool HOLD_ARM_ON_STOP = true;

const unsigned long LINK_TIMEOUT_MS = 1500;

AccelStepper armStepper(
  AccelStepper::DRIVER,
  STEP_PIN,
  DIR_PIN
);

// ==================== Variables ====================

const char* wheelCommand = "stop";
const char* armCommand = "stop";

bool armMoving = false;
bool armEnabled = false;

float currentArmSpeed = 0.0;
float targetArmSpeed = 0.0;

unsigned long lastRampTime = 0;
unsigned long lastLink = 0;
unsigned long lastDebug = 0;

char rx[48];
uint8_t rxLen = 0;

bool discardLine = false;

// ==================== DC Motor Control ====================

void setMotor(uint8_t i, int8_t dir, uint8_t speed) {

  analogWrite(EN[i], 0);

  digitalWrite(IN1[i], dir > 0 ? HIGH : LOW);
  digitalWrite(IN2[i], dir < 0 ? HIGH : LOW);

  analogWrite(EN[i], dir == 0 ? 0 : speed);
}

void setWheels(
  const char* name,
  int8_t fl,
  int8_t fr,
  int8_t rl,
  int8_t rr
) {

  const int8_t dirs[] = {fl, fr, rl, rr};

  for (uint8_t i = 0; i < 4; i++) {
    setMotor(i, dirs[i], SPEED[i]);
  }

  wheelCommand = name;
}

// ==================== Stop DC Motors ====================

void stopMotors() {

  setWheels("stop", 0, 0, 0, 0);
}

// ==================== Corrected Wheel Commands ====================

bool moveWheels(const char* cmd) {

  // Motor order: FL, FR, RL, RR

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

  } else if (!strcmp(cmd, "stop")) {

    stopMotors();

  } else {

    stopMotors();
    return false;
  }

  Serial.print(F("Wheel command: "));
  Serial.println(wheelCommand);

  return true;
}

// ==================== Stop Arm ====================

void stopArm() {

  // Immediate stop

  targetArmSpeed = 0.0;
  currentArmSpeed = 0.0;

  armStepper.setSpeed(0);

  armMoving = false;
  armCommand = "stop";

  if (!HOLD_ARM_ON_STOP && armEnabled) {

    armStepper.disableOutputs();
    armEnabled = false;
  }

  Serial.println(F("Arm stopped"));
}

// ==================== Arm Movement ====================

bool moveArm(const char* cmd) {

  if (!strcmp(cmd, "stop")) {

    stopArm();
    return true;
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

  // Corrected physical arm directions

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

  Serial.println(F("-------------------------"));

  Serial.print(F("Received arm command: "));
  Serial.println(cmd);

  Serial.print(F("Target speed: "));
  Serial.println(targetArmSpeed);

  Serial.print(F("Acceleration: "));
  Serial.println(ARM_ACCELERATION);

  Serial.println(F("-------------------------"));

  return true;
}

// ==================== Gradual Acceleration ====================

void updateArmSpeed() {

  if (!armMoving) {
    return;
  }

  unsigned long now = micros();

  unsigned long elapsed = now - lastRampTime;

  // Update acceleration every 10 ms

  if (elapsed < 10000UL) {
    return;
  }

  lastRampTime = now;

  float dt = elapsed / 1000000.0f;

  // Prevent sudden speed jumps

  if (dt > 0.05f) {
    dt = 0.05f;
  }

  float speedChange = ARM_ACCELERATION * dt;

  if (currentArmSpeed < targetArmSpeed) {

    currentArmSpeed += speedChange;

    if (currentArmSpeed > targetArmSpeed) {

      currentArmSpeed = targetArmSpeed;
    }

  } else if (currentArmSpeed > targetArmSpeed) {

    currentArmSpeed -= speedChange;

    if (currentArmSpeed < targetArmSpeed) {

      currentArmSpeed = targetArmSpeed;
    }
  }

  armStepper.setSpeed(currentArmSpeed);
}

// ==================== Send Status ====================

void sendStatus() {

  Serial3.print(F("OK "));

  Serial3.print(wheelCommand);

  Serial3.print(' ');

  Serial3.println(armCommand);
}

// ==================== UART Command Handler ====================

void processLine(const char* line) {

  bool ok = false;

  if (strcmp(line, "S")) {

    Serial.print(F("UART received: "));
    Serial.println(line);
  }

  if (!strncmp(line, "W ", 2)) {

    ok = moveWheels(line + 2);

  } else if (!strncmp(line, "A ", 2)) {

    ok = moveArm(line + 2);

  } else if (!strcmp(line, "S")) {

    ok = true;

  } else if (!strcmp(line, "X")) {

    stopMotors();

    stopArm();

    ok = true;
  }

  if (ok) {

    lastLink = millis();

    sendStatus();

  } else {

    Serial3.println(F("ERR"));

    Serial.print(F("Invalid command: "));
    Serial.println(line);
  }
}

// ==================== Setup ====================

void setup() {

  Serial.begin(115200);

  Serial3.begin(57600);

  // Configure DC motor pins

  for (uint8_t i = 0; i < 4; i++) {

    pinMode(EN[i], OUTPUT);
    digitalWrite(EN[i], LOW);

    pinMode(IN1[i], OUTPUT);
    pinMode(IN2[i], OUTPUT);
  }

  stopMotors();

  // Configure stepper driver

  armStepper.setPinsInverted(
    false,
    false,
    ENABLE_ACTIVE_LOW
  );

  armStepper.setEnablePin(ENABLE_PIN);

  armStepper.setMaxSpeed(ARM_SPEED);

  armStepper.setMinPulseWidth(5);

  armStepper.disableOutputs();

  lastLink = millis();

  lastRampTime = micros();

  Serial.println(F("========================="));
  Serial.println(F("ViraBot Mega ready"));
  Serial.println(F("Wheel directions updated"));
  Serial.println(F("Arm acceleration enabled"));
  Serial.println(F("Maximum arm speed: 700"));
  Serial.println(F("========================="));
}

// ==================== Main Loop ====================

void loop() {

  // Non-blocking UART parser

  for (
    uint8_t n = 0;
    n < 16 && Serial3.available();
    n++
  ) {

    char c = Serial3.read();

    if (c == '\n') {

      if (!discardLine && rxLen) {

        rx[rxLen] = '\0';

        processLine(rx);
      }

      rxLen = 0;
      discardLine = false;

    } else if (c != '\r' && !discardLine) {

      if (rxLen < sizeof(rx) - 1) {

        rx[rxLen++] = c;

      } else {

        discardLine = true;
      }
    }
  }

  // Communication safety watchdog

  if (millis() - lastLink >= LINK_TIMEOUT_MS) {

    if (strcmp(wheelCommand, "stop")) {

      stopMotors();
    }

    if (armMoving) {

      Serial.println(F("Communication timeout"));

      stopArm();
    }
  }

  // Run stepper with gradual acceleration

  if (armMoving) {

    updateArmSpeed();

    armStepper.runSpeed();

    if (millis() - lastDebug >= 250) {

      lastDebug = millis();

      Serial.print(F("Arm: "));
      Serial.print(armCommand);

      Serial.print(F(" | Current speed: "));
      Serial.print(currentArmSpeed);

      Serial.print(F(" | Target: "));
      Serial.print(targetArmSpeed);

      Serial.print(F(" | DIR: "));
      Serial.print(digitalRead(DIR_PIN));

      Serial.print(F(" | EN: "));
      Serial.println(digitalRead(ENABLE_PIN));
    }
  }
}
