
#include <WiFi.h>
#include <WebServer.h>
#include <AccelStepper.h>

// ==================== Wi-Fi ====================

const char* AP_SSID = "ViraBot";
const char* AP_PASSWORD = "ViraBot123";

WebServer server(80);

// ==================== NEMA 17 Stepper Motor ====================

#define STEP_PIN 4
#define DIR_PIN 13
#define ENABLE_PIN 14

AccelStepper armStepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

const float ARM_SPEED = 300; // Steps per second

bool armMoving = false;
String armCommand = "stop";

// ==================== Motor pins ====================

// Front-left motor
const int FL_IN1 = 16;
const int FL_IN2 = 17;
const int FL_EN  = 25;

// Front-right motor
const int FR_IN1 = 18;
const int FR_IN2 = 19;
const int FR_EN  = 26;

// Rear-left motor
const int RL_IN1 = 21;
const int RL_IN2 = 22;
const int RL_EN  = 27;

// Rear-right motor
const int RR_IN1 = 23;
const int RR_IN2 = 32;
const int RR_EN  = 33;

// ==================== Individual motor speeds ====================

int FL_SPEED = 255;
int FR_SPEED = 255;
int RL_SPEED = 250;
int RR_SPEED = 240;

String currentCommand = "stop";

// ==================== Motor structure ====================

struct Motor {
  int in1;
  int in2;
  int enable;
};

Motor frontLeft  = {FL_IN1, FL_IN2, FL_EN};
Motor frontRight = {FR_IN1, FR_IN2, FR_EN};
Motor rearLeft   = {RL_IN1, RL_IN2, RL_EN};
Motor rearRight  = {RR_IN1, RR_IN2, RR_EN};

// ==================== DC Motor control ====================

void setMotor(Motor motor, int direction, int speed) {

  speed = constrain(speed, 0, 255);

  if (direction > 0) {
    digitalWrite(motor.in1, HIGH);
    digitalWrite(motor.in2, LOW);
  }
  else if (direction < 0) {
    digitalWrite(motor.in1, LOW);
    digitalWrite(motor.in2, HIGH);
  }
  else {
    digitalWrite(motor.in1, LOW);
    digitalWrite(motor.in2, LOW);
    speed = 0;
  }

  analogWrite(motor.enable, speed);
}

// ==================== Stop all DC motors ====================

void stopMotors() {

  setMotor(frontLeft, 0, 0);
  setMotor(frontRight, 0, 0);
  setMotor(rearLeft, 0, 0);
  setMotor(rearRight, 0, 0);

  currentCommand = "stop";
}

// ==================== Wheel movement commands ====================

void moveForward() {

  setMotor(frontLeft, 1, FL_SPEED);
  setMotor(frontRight, -1, FR_SPEED);
  setMotor(rearLeft, 1, RL_SPEED);
  setMotor(rearRight, 1, RR_SPEED);

  currentCommand = "forward";
}

void moveBackward() {

  setMotor(frontLeft, -1, FL_SPEED);
  setMotor(frontRight, 1, FR_SPEED);
  setMotor(rearLeft, -1, RL_SPEED);
  setMotor(rearRight, -1, RR_SPEED);

  currentCommand = "backward";
}

void turnLeft() {

  setMotor(frontLeft, 1, FL_SPEED);
  setMotor(frontRight, 1, FR_SPEED);
  setMotor(rearLeft, -1, RL_SPEED);
  setMotor(rearRight, -1, RR_SPEED);

  currentCommand = "left";
}

void turnRight() {

  setMotor(frontLeft, -1, FL_SPEED);
  setMotor(frontRight, -1, FR_SPEED);
  setMotor(rearLeft, -1, RL_SPEED);
  setMotor(rearRight, 1, RR_SPEED);

  currentCommand = "right";
}

void strafeLeft(){

  setMotor(frontLeft, -1, FL_SPEED);
  setMotor(frontRight, -1, FR_SPEED);
  setMotor(rearLeft, 1, RL_SPEED);
  setMotor(rearRight,-1, RR_SPEED);

  currentCommand = "strafe_left";
}

void strafeRight() {

  setMotor(frontLeft, 1, FL_SPEED);
  setMotor(frontRight, 1, FR_SPEED); // Reversed
  setMotor(rearLeft, -1, RL_SPEED);
  setMotor(rearRight, 1, RR_SPEED);

  currentCommand = "strafe_right";
}

// ==================== Stepper motor control ====================

void moveArmUp() {

  armStepper.enableOutputs();
  armStepper.setSpeed(ARM_SPEED);

  armMoving = true;
  armCommand = "up";

  Serial.println("Arm moving UP");
}

void moveArmDown() {

  armStepper.enableOutputs();
  armStepper.setSpeed(-ARM_SPEED);

  armMoving = true;
  armCommand = "down";

  Serial.println("Arm moving DOWN");
}

void stopArm() {

  armStepper.setSpeed(0);
  armStepper.disableOutputs();

  armMoving = false;
  armCommand = "stop";

  Serial.println("Arm stopped");
}

// ==================== HTTP handlers ====================

void handleRoot() {

  server.send(
    200,
    "text/plain",
    "ViraBot ESP32 motor controller is running!"
  );
}

void handleStatus() {

  String json = "{";
  json += "\"status\":\"online\",";
  json += "\"command\":\"" + currentCommand + "\",";
  json += "\"arm\":\"" + armCommand + "\"";
  json += "}";

  server.send(200, "application/json", json);
}

// ==================== Wheel HTTP handler ====================

void handleMove() {

  if (!server.hasArg("cmd")) {
    server.send(400, "text/plain", "Missing cmd parameter");
    return;
  }

  String cmd = server.arg("cmd");
  cmd.toLowerCase();

  if (cmd == "forward") {
    moveForward();
  }
  else if (cmd == "backward") {
    moveBackward();
  }
  else if (cmd == "left") {
    turnLeft();
  }
  else if (cmd == "right") {
    turnRight();
  }
  else if (cmd == "strafe_left") {
    strafeLeft();
  }
  else if (cmd == "strafe_right") {
    strafeRight();
  }
  else if (cmd == "stop") {
    stopMotors();
  }
  else {
    stopMotors();
    server.send(400, "text/plain", "Invalid wheel command");
    return;
  }

  Serial.print("Wheel command: ");
  Serial.println(currentCommand);

  server.send(
    200,
    "text/plain",
    "Wheel command executed: " + currentCommand
  );
}

// ==================== Arm HTTP handler ====================

void handleArm() {

  if (!server.hasArg("cmd")) {
    server.send(400, "text/plain", "Missing cmd parameter");
    return;
  }

  String cmd = server.arg("cmd");
  cmd.toLowerCase();

  if (cmd == "up") {
    moveArmUp();
  }
  else if (cmd == "down") {
    moveArmDown();
  }
  else if (cmd == "stop") {
    stopArm();
  }
  else {
    server.send(400, "text/plain", "Invalid arm command");
    return;
  }

  server.send(
    200,
    "text/plain",
    "Arm command executed: " + armCommand
  );
}

// ==================== Setup ====================

void setup() {

  Serial.begin(115200);

  // Configure DC motor pins
  pinMode(FL_IN1, OUTPUT);
  pinMode(FL_IN2, OUTPUT);
  pinMode(FL_EN, OUTPUT);

  pinMode(FR_IN1, OUTPUT);
  pinMode(FR_IN2, OUTPUT);
  pinMode(FR_EN, OUTPUT);

  pinMode(RL_IN1, OUTPUT);
  pinMode(RL_IN2, OUTPUT);
  pinMode(RL_EN, OUTPUT);

  pinMode(RR_IN1, OUTPUT);
  pinMode(RR_IN2, OUTPUT);
  pinMode(RR_EN, OUTPUT);

  stopMotors();

  // Configure stepper driver
  armStepper.setEnablePin(ENABLE_PIN);
  armStepper.setMaxSpeed(ARM_SPEED);
  armStepper.setMinPulseWidth(2);

  // Keep stepper disabled at startup
  armStepper.disableOutputs();

  // Start Wi-Fi access point
  WiFi.mode(WIFI_AP);

  bool apStarted = WiFi.softAP(AP_SSID, AP_PASSWORD);

  if (apStarted) {
    Serial.println("ViraBot Wi-Fi started");
    Serial.print("IP address: ");
    Serial.println(WiFi.softAPIP());
  }
  else {
    Serial.println("Failed to start Wi-Fi access point");
  }

  // Register HTTP routes
  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/move", HTTP_GET, handleMove);
  server.on("/arm", HTTP_GET, handleArm);

  server.begin();

  Serial.println("ViraBot controller ready");
}

// ==================== Main loop ====================

void loop() {

  server.handleClient();

  // Keep the stepper moving while a command is active
  if (armMoving) {
    armStepper.runSpeed();
  }
}
