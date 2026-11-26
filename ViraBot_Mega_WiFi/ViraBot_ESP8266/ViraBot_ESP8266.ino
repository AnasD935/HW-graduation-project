#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

const char* AP_SSID = "ViraBot";
const char* AP_PASSWORD = "ViraBot123";
ESP8266WebServer server(80);
const unsigned long RESPONSE_TIMEOUT_MS = 200;
const unsigned long HEARTBEAT_MS = 300;
unsigned long lastPoll = 0;
String wheelCommand = "stop";
String armCommand = "stop";

bool validWheel(const String& cmd) {
  return cmd == "forward" || cmd == "backward" || cmd == "left" ||
         cmd == "right" || cmd == "strafe_left" || cmd == "strafe_right" ||
         cmd == "stop";
}
bool validArm(const String& cmd) {
  return cmd == "up" || cmd == "down" || cmd == "stop";
}

// Send one request, receive confirmed Mega state. UART0 is dedicated to Mega.
bool requestMega(const String& cmd) {
  while (Serial.available()) Serial.read();
  // Leading newline clears any incomplete line left by ESP boot messages.
  Serial.print('\n');
  Serial.println(cmd);
  String line;
  line.reserve(48);
  bool overflow = false;
  unsigned long start = millis();
  while (millis() - start < RESPONSE_TIMEOUT_MS) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\n') {
        if (!overflow && line.startsWith("OK ")) {
          int split = line.indexOf(' ', 3);
          if (split > 3) {
            String w = line.substring(3, split);
            String a = line.substring(split + 1);
            if (validWheel(w) && validArm(a)) {
              wheelCommand = w;
              armCommand = a;
              return true;
            }
          }
        }
        if (!overflow && line == "ERR") return false;
        line = "";
        overflow = false;
      } else if (c != '\r' && !overflow) {
        if (line.length() < 47) line += c;
        else overflow = true;
      }
    }
    delay(1); // Allow Wi-Fi stack to run.
  }
  return false;
}

void unavailable() {
  server.send(503, "text/plain", "Mega controller not responding");
}
void handleRoot() {
  server.send(200, "text/plain", "ViraBot Mega WiFi motor controller is running!");
}
void handleStatus() {
  if (!requestMega("S")) {
    server.send(503, "application/json", "{\"status\":\"offline\"}");
    return;
  }
  String json = "{\"status\":\"online\",\"command\":\"";
  json += wheelCommand;
  json += "\",\"arm\":\"";
  json += armCommand;
  json += "\"}";
  server.send(200, "application/json", json);
}
void handleMove() {
  if (!server.hasArg("cmd")) {
    server.send(400, "text/plain", "Missing cmd parameter");
    return;
  }
  String cmd = server.arg("cmd");
  cmd.toLowerCase();
  if (!validWheel(cmd)) {
    requestMega("W stop");
    server.send(400, "text/plain", "Invalid wheel command");
    return;
  }
  if (!requestMega(String("W ") + cmd)) { unavailable(); return; }
  server.send(200, "text/plain", String("Wheel command executed: ") + wheelCommand);
}
void handleArm() {
  if (!server.hasArg("cmd")) {
    server.send(400, "text/plain", "Missing cmd parameter");
    return;
  }
  String cmd = server.arg("cmd");
  cmd.toLowerCase();
  if (!validArm(cmd)) {
    requestMega("A stop");
    server.send(400, "text/plain", "Invalid arm command");
    return;
  }
  if (!requestMega(String("A ") + cmd)) { unavailable(); return; }
  server.send(200, "text/plain", String("Arm command executed: ") + armCommand);
}
void setup() {
  Serial.begin(57600);
  Serial.setDebugOutput(false);
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  IPAddress ip(192, 168, 4, 1);
  WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0));
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  requestMega("X"); // Stop on ESP restart.
  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/move", HTTP_GET, handleMove);
  server.on("/arm", HTTP_GET, handleArm);
  server.begin();
}
void loop() {
  server.handleClient();
  if (millis() - lastPoll >= HEARTBEAT_MS) {
    lastPoll = millis();
    // Retain latched motion while connected, stop if all Wi-Fi clients leave.
    requestMega(WiFi.softAPgetStationNum() == 0 ? "X" : "S");
  }
  delay(1);
}
