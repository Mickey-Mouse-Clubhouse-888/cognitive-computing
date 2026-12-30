/*
 * NavAI — ESP32 Motor Controller (Zero External Libraries Required)
 * -----------------------------------------------------------------
 * Works directly with the NavAI Web Dashboard (HTTP GET or HTTP POST mode).
 *
 * Pinout matches your Cirkit Designer wiring:
 *   Motor A (Left) : ENA = 25, IN1 = 26, IN2 = 27
 *   Motor B (Right): IN3 = 33, IN4 = 14, ENB = 32
 *
 * Setup in Arduino IDE:
 *   1. Board: Tools -> Board -> esp32 -> "ESP32 Dev Module"
 *      (Note: GPIO 25, 26, 27, 32, 33 are classic ESP32 pins, not ESP32-C3)
 *   2. Upload this sketch to your ESP32.
 *   3. Connect your laptop/phone Wi-Fi to "NavAI-Rover" (password: 12345678).
 *   4. Open NavAI website -> click "Simulation Mode" -> select "HTTP GET"
 *      -> URL: http://192.168.4.1/move -> click "Apply & Connect".
 */

#include <WiFi.h>
#include <WebServer.h>

// =========================================================================
// 1. WI-FI SETTINGS
// =========================================================================
// Set USE_AP_MODE = true  -> ESP32 creates its own Wi-Fi ("NavAI-Rover") at 192.168.4.1
// Set USE_AP_MODE = false -> ESP32 joins your existing Wi-Fi router / hotspot
const bool USE_AP_MODE = true;

// Access Point credentials (used when USE_AP_MODE = true)
const char* AP_SSID = "NavAI-Rover";
const char* AP_PASS = "12345678"; // Must be at least 8 characters

// Router / Hotspot credentials (used when USE_AP_MODE = false)
const char* WIFI_SSID = "YOUR_WIFI_NAME";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";

// =========================================================================
// 2. MOTOR PINS (L298N)
// =========================================================================
// Motor A (Left Wheel — OUT1 / OUT2)
const int ENA = 25;
const int IN1 = 26;
const int IN2 = 27;

// Motor B (Right Wheel — OUT3 / OUT4)
const int IN3 = 33;
const int IN4 = 14;
const int ENB = 32;

// Direction & Wiring Calibration
// Set SWAP_LEFT_RIGHT = true only if Left and Right wheels are physically swapped
const bool SWAP_LEFT_RIGHT = false;
// Left motor is mounted mirror-opposite to Right motor, so invert Left motor direction
const bool INVERT_LEFT_MOTOR = true;
const bool INVERT_RIGHT_MOTOR = false;

// Minimum PWM needed to overcome TT gear-motor & L298N friction (140 works reliably in forward & reverse)
const int MIN_EFFECTIVE_PWM = 140;

// Safety auto-stop: stop motors if no command received for this many ms while moving
const unsigned long FAILSAFE_TIMEOUT_MS = 1200;

WebServer server(80);
unsigned long lastCommandMs = 0;
bool motorsActive = false;

// =========================================================================
// 3. MOTOR CONTROL HELPERS
// =========================================================================
int mapPercentToPwm(int pct) {
  pct = constrain(pct, -100, 100);
  if (abs(pct) < 5) return 0; // Deadzone

  int sign = (pct > 0) ? 1 : -1;
  int pwm = map(abs(pct), 5, 100, MIN_EFFECTIVE_PWM, 255);
  return sign * constrain(pwm, 0, 255);
}

void setSingleMotor(int inA, int inB, int enPin, int pwm) {
  pwm = constrain(pwm, -255, 255);

  if (pwm > 0) {
    // Forward (matches your working sketch: IN1/IN3 HIGH, IN2/IN4 LOW)
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
    analogWrite(enPin, pwm);
  } else if (pwm < 0) {
    // Reverse
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
    analogWrite(enPin, -pwm);
  } else {
    // Stop
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
    analogWrite(enPin, 0);
  }
}

void setMotors(int leftPwm, int rightPwm) {
  if (SWAP_LEFT_RIGHT) {
    int tmp = leftPwm;
    leftPwm = rightPwm;
    rightPwm = tmp;
  }
  if (INVERT_LEFT_MOTOR)  leftPwm = -leftPwm;
  if (INVERT_RIGHT_MOTOR) rightPwm = -rightPwm;

  setSingleMotor(IN1, IN2, ENA, leftPwm);
  setSingleMotor(IN3, IN4, ENB, rightPwm);
  motorsActive = (leftPwm != 0 || rightPwm != 0);
}

void stopMotors() {
  setMotors(0, 0);
}

// Lightweight JSON integer extractor (avoids needing external ArduinoJson library)
bool extractJsonInt(const String& body, const char* key, int& outVal) {
  String pattern = String("\"") + key + "\"";
  int keyIdx = body.indexOf(pattern);
  if (keyIdx < 0) return false;

  int colonIdx = body.indexOf(':', keyIdx + pattern.length());
  if (colonIdx < 0) return false;

  int i = colonIdx + 1;
  while (i < (int)body.length() && (body[i] == ' ' || body[i] == '\t')) i++;

  int endIdx = i;
  if (endIdx < (int)body.length() && (body[endIdx] == '-' || body[endIdx] == '+')) endIdx++;
  while (endIdx < (int)body.length() && isDigit(body[endIdx])) endIdx++;

  if (endIdx == i) return false;
  outVal = body.substring(i, endIdx).toInt();
  return true;
}

// =========================================================================
// 4. HTTP HANDLERS (WITH CORS FOR BROWSER ACCESS)
// =========================================================================
void sendCorsHeaders() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

void handleOptions() {
  sendCorsHeaders();
  server.send(204);
}

void handleRoot() {
  sendCorsHeaders();
  server.send(200, "application/json", "{\"status\":\"ok\",\"device\":\"NavAI-ESP32\"}");
}

// Diagnostic endpoint: open http://192.168.4.1/test in browser to test each motor forward & reverse
void handleMotorTest() {
  sendCorsHeaders();
  server.send(200, "text/plain", "Running 4-step motor test (check wheels & Serial Monitor)...");

  Serial.println("=== TEST 1: Motor A Left (ENA=25, IN1=26, IN2=27) FORWARD ===");
  setSingleMotor(IN1, IN2, ENA, 255);
  setSingleMotor(IN3, IN4, ENB, 0);
  delay(1000);

  Serial.println("=== TEST 2: Motor A Left (ENA=25, IN1=26, IN2=27) REVERSE ===");
  setSingleMotor(IN1, IN2, ENA, -255);
  setSingleMotor(IN3, IN4, ENB, 0);
  delay(1000);

  Serial.println("=== TEST 3: Motor B Right (ENB=32, IN3=33, IN4=14) FORWARD ===");
  setSingleMotor(IN1, IN2, ENA, 0);
  setSingleMotor(IN3, IN4, ENB, 255);
  delay(1000);

  Serial.println("=== TEST 4: Motor B Right (ENB=32, IN3=33, IN4=14) REVERSE ===");
  setSingleMotor(IN1, IN2, ENA, 0);
  setSingleMotor(IN3, IN4, ENB, -255);
  delay(1000);

  stopMotors();
  Serial.println("=== MOTOR TEST DONE ===");
}

void handleMoveGet() {
  sendCorsHeaders();
  lastCommandMs = millis();

  if (server.hasArg("estop") && server.arg("estop") == "1") {
    stopMotors();
    Serial.println("[E-STOP] Motors halted.");
    server.send(200, "application/json", "{\"ok\":true,\"cmd\":\"ESTOP\"}");
    return;
  }

  int leftPwm = 0;
  int rightPwm = 0;

  if (server.hasArg("left") && server.hasArg("right")) {
    leftPwm = mapPercentToPwm(server.arg("left").toInt());
    rightPwm = mapPercentToPwm(server.arg("right").toInt());
  } else if (server.hasArg("dir")) {
    // Fallback if only ?dir=forward&speed=75 is sent
    String dir = server.arg("dir");
    int spd = server.hasArg("speed") ? server.arg("speed").toInt() : 75;
    int pwm = mapPercentToPwm(spd);

    if (dir == "forward")       { leftPwm = pwm;  rightPwm = pwm;  }
    else if (dir == "backward") { leftPwm = -pwm; rightPwm = -pwm; }
    else if (dir == "left")     { leftPwm = -pwm; rightPwm = pwm;  }
    else if (dir == "right")    { leftPwm = pwm;  rightPwm = -pwm; }
    else                        { leftPwm = 0;    rightPwm = 0;    }
  }

  setMotors(leftPwm, rightPwm);
  Serial.printf("[GET /move] L_PWM=%d R_PWM=%d\n", leftPwm, rightPwm);
  server.send(200, "application/json",
              "{\"ok\":true,\"leftPwm\":" + String(leftPwm) + ",\"rightPwm\":" + String(rightPwm) + "}");
}

void handleMovePost() {
  sendCorsHeaders();
  lastCommandMs = millis();

  String body = server.arg("plain");
  if (body.indexOf("\"estop\":true") >= 0) {
    stopMotors();
    Serial.println("[E-STOP] Motors halted (POST).");
    server.send(200, "application/json", "{\"ok\":true,\"cmd\":\"ESTOP\"}");
    return;
  }

  int leftPwm = 0;
  int rightPwm = 0;
  int leftPct = 0;
  int rightPct = 0;

  if (extractJsonInt(body, "left", leftPct) && extractJsonInt(body, "right", rightPct)) {
    leftPwm = mapPercentToPwm(leftPct);
    rightPwm = mapPercentToPwm(rightPct);
  } else {
    extractJsonInt(body, "leftPwm", leftPwm);
    extractJsonInt(body, "rightPwm", rightPwm);
  }

  setMotors(leftPwm, rightPwm);
  Serial.printf("[POST /move] L_PWM=%d R_PWM=%d\n", leftPwm, rightPwm);
  server.send(200, "application/json",
              "{\"ok\":true,\"leftPwm\":" + String(leftPwm) + ",\"rightPwm\":" + String(rightPwm) + "}");
}

// =========================================================================
// 5. SETUP & MAIN LOOP
// =========================================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
  stopMotors();

  if (USE_AP_MODE) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.println();
    Serial.println("=== NavAI ESP32 Access Point Ready ===");
    Serial.print("Wi-Fi SSID : "); Serial.println(AP_SSID);
    Serial.print("Password   : "); Serial.println(AP_PASS);
    Serial.print("Endpoint   : http://"); Serial.print(WiFi.softAPIP()); Serial.println("/move");
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.print("Connecting to Wi-Fi");
    while (WiFi.status() != WL_CONNECTED) {
      delay(400);
      Serial.print(".");
    }
    Serial.println();
    Serial.println("=== NavAI ESP32 Connected ===");
    Serial.print("Endpoint   : http://"); Serial.print(WiFi.localIP()); Serial.println("/move");
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/test", HTTP_GET, handleMotorTest);
  server.on("/move", HTTP_OPTIONS, handleOptions);
  server.on("/move", HTTP_GET, handleMoveGet);
  server.on("/move", HTTP_POST, handleMovePost);
  server.begin();
  Serial.println("HTTP motor server started on port 80.");
}

void loop() {
  server.handleClient();

  // Safety failsafe: stop motors if connection drops while driving
  if (motorsActive && (millis() - lastCommandMs > FAILSAFE_TIMEOUT_MS)) {
    stopMotors();
    Serial.println("[FAILSAFE] Command timeout — motors stopped.");
  }
}
