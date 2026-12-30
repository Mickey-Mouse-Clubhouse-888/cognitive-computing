/*
 * NavAI / NaviChair AI — Unified ESP32 Firmware (Web Dashboard HTTP + ROS 2 LiDAR UDP)
 * ====================================================================================
 * Merges your teammate's NavAI Web Dashboard HTTP motor controller WITH live LD14 LiDAR
 * + MPU-6050 IMU + ROS 2 Cognitive AI UDP streaming (zero external libraries required!).
 *
 * Pinout (matches CONNECTION_HARDWARE.ckt & real robot photos):
 *   Motor A (Left)  : ENA = 25, IN1 = 26, IN2 = 27
 *   Motor B (Right) : IN3 = 33, IN4 = 14, ENB = 32
 *   LD14 LiDAR      : TX  -> GPIO 13 (P13 / RX2), VCC -> 5V block, GND -> GND
 *   MPU-6050 IMU    : SDA -> GPIO 21 (P21), SCL -> GPIO 22 (P22)
 *
 * Setup in Arduino IDE:
 *   1. Board: Tools -> Board -> esp32 -> "ESP32 Dev Module"
 *   2. Upload this sketch to your ESP32.
 *   3. Connect your laptop Wi-Fi to "NavAI-Rover" (password: 12345678).
 *   4. Both work simultaneously:
 *      - Teammate's Web Dashboard: http://192.168.4.1/move  (and /test)
 *      - Your ROS 2 Cognitive AI : ros2 launch navichair_cognitive hardware.launch.py esp32_ip:=192.168.4.1
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WiFiUdp.h>
#include <Wire.h>

// =========================================================================
// 1. WI-FI SETTINGS (Matches your teammate's NavAI-Rover setup)
// =========================================================================
// true  -> ESP32 creates its own Wi-Fi ("NavAI-Rover") at 192.168.4.1
// false -> ESP32 joins your existing Wi-Fi router / phone hotspot
const bool USE_AP_MODE = true;

const char* AP_SSID = "NavAI-Rover";
const char* AP_PASS = "12345678"; // Must be at least 8 characters

const char* WIFI_SSID = "YOUR_WIFI_NAME";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";

const uint16_t ROS_UDP_PORT = 8888;

// =========================================================================
// 2. HARDWARE PINS & CALIBRATION (Matches your teammate's working robot)
// =========================================================================
// L298N Motor A (Left Wheel — OUT1 / OUT2)
const int ENA = 25;
const int IN1 = 26;
const int IN2 = 27;

// L298N Motor B (Right Wheel — OUT3 / OUT4)
const int IN3 = 33;
const int IN4 = 14;
const int ENB = 32;

// LD14 2D LiDAR (UART2)
const int LIDAR_RX_PIN = 13;          // P13 (right-side outermost 'S' pin)
const uint32_t LIDAR_BAUD = 115200;   // Standard LD14 = 115200 (LD14P = 230400)

// MPU-6050 IMU (I2C)
const int IMU_SDA_PIN = 21;           // P21
const int IMU_SCL_PIN = 22;           // P22

// Teammate's verified direction & PWM calibration
const bool SWAP_LEFT_RIGHT    = false;
const bool INVERT_LEFT_MOTOR  = true;
const bool INVERT_RIGHT_MOTOR = false;
const int  MIN_EFFECTIVE_PWM  = 140;

// Kinematics for ROS 2 /cmd_vel -> differential wheel speeds
const float WHEEL_SEPARATION_M  = 0.25f;
const float MAX_WHEEL_SPEED_MPS = 0.45f;

// Safety auto-stop failsafe (ms)
const unsigned long FAILSAFE_TIMEOUT_MS = 1200;

// =========================================================================
// 3. SERVERS & RUNTIME STATE
// =========================================================================
WebServer server(80);
WiFiUDP udp;

unsigned long lastCommandMs = 0;
bool motorsActive = false;

// ROS 2 UDP client state (auto-learned when WSL2/laptop sends heartbeat)
IPAddress rosClientIP;
uint16_t rosClientPort = 0;
bool hasRosClient = false;
uint32_t lastRosPacketMs = 0;
float lastRosLin = 0.0f;
float lastRosAng = 0.0f;

// LD14 packet batching (47 bytes per LD14 frame: 0x54 + (ver_len & 0x1F == 12))
static const size_t LD14_FRAME_SIZE = 47;
static const size_t MAX_BATCH_FRAMES = 6;
uint8_t frameBuf[LD14_FRAME_SIZE];
size_t frameIdx = 0;

uint8_t txPacket[23 + MAX_BATCH_FRAMES * LD14_FRAME_SIZE];
uint8_t batchedFrames = 0;
uint32_t txSeq = 0;
uint32_t lastFlushMs = 0;

// MPU-6050 state
uint8_t mpuAddr = 0x68;
bool imuAvailable = false;
int16_t imuRaw[6] = {0, 0, 0, 0, 0, 0};

// Serial diagnostics
uint32_t lidarFramesThisWindow = 0;
uint32_t lastDiagMs = 0;

// =========================================================================
// 4. MOTOR CONTROL HELPERS (Preserved from teammate's working sketch)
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
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
    analogWrite(enPin, pwm);
  } else if (pwm < 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
    analogWrite(enPin, -pwm);
  } else {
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

void applyTwistCommand(float linearX, float angularZ) {
  float vLeft  = linearX - 0.5f * WHEEL_SEPARATION_M * angularZ;
  float vRight = linearX + 0.5f * WHEEL_SEPARATION_M * angularZ;

  float normLeft  = vLeft / MAX_WHEEL_SPEED_MPS;
  float normRight = vRight / MAX_WHEEL_SPEED_MPS;

  float maxMag = max(fabsf(normLeft), fabsf(normRight));
  if (maxMag > 1.0f) {
    normLeft  /= maxMag;
    normRight /= maxMag;
  }

  int leftPwm  = mapPercentToPwm((int)(normLeft * 100.0f));
  int rightPwm = mapPercentToPwm((int)(normRight * 100.0f));
  setMotors(leftPwm, rightPwm);
}

// =========================================================================
// 5. MPU-6050 I2C HELPERS (Zero external libraries)
// =========================================================================
bool probeMpuAddr(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

void initMpu6050() {
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN, 400000);
  Wire.setTimeOut(5);

  if (probeMpuAddr(0x68)) {
    mpuAddr = 0x68;
    imuAvailable = true;
  } else if (probeMpuAddr(0x69)) {
    mpuAddr = 0x69;
    imuAvailable = true;
  } else {
    imuAvailable = false;
    return;
  }

  Wire.beginTransmission(mpuAddr); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission(); // Wake
  Wire.beginTransmission(mpuAddr); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission(); // DLPF 42Hz
  Wire.beginTransmission(mpuAddr); Wire.write(0x1B); Wire.write(0x00); Wire.endTransmission(); // Gyro +/-250 dps
  Wire.beginTransmission(mpuAddr); Wire.write(0x1C); Wire.write(0x00); Wire.endTransmission(); // Accel +/-2g
}

void readMpu6050() {
  if (!imuAvailable) return;
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return;
  if (Wire.requestFrom((int)mpuAddr, 14, (int)true) != 14) return;

  imuRaw[0] = (int16_t)((Wire.read() << 8) | Wire.read());
  imuRaw[1] = (int16_t)((Wire.read() << 8) | Wire.read());
  imuRaw[2] = (int16_t)((Wire.read() << 8) | Wire.read());
  (void)Wire.read(); (void)Wire.read(); // Skip temp
  imuRaw[3] = (int16_t)((Wire.read() << 8) | Wire.read());
  imuRaw[4] = (int16_t)((Wire.read() << 8) | Wire.read());
  imuRaw[5] = (int16_t)((Wire.read() << 8) | Wire.read());
}

// =========================================================================
// 6. ROS 2 UDP BRIDGE (LD14 LiDAR + IMU -> Laptop, /cmd_vel -> ESP32)
// =========================================================================
void pollRosUdpCommands() {
  int pktSize = udp.parsePacket();
  while (pktSize > 0) {
    uint8_t rxBuf[32];
    int len = udp.read(rxBuf, sizeof(rxBuf));
    if (len >= 13 && rxBuf[0] == 'N' && rxBuf[1] == 'C' && rxBuf[2] == 'C' && rxBuf[3] == '1') {
      rosClientIP = udp.remoteIP();
      rosClientPort = udp.remotePort();
      hasRosClient = true;
      lastRosPacketMs = millis();

      float linX = 0.0f, angZ = 0.0f;
      memcpy(&linX, &rxBuf[4], 4);
      memcpy(&angZ, &rxBuf[8], 4);
      uint8_t flags = rxBuf[12];

      lastRosLin = linX;
      lastRosAng = angZ;

      // Only drive motors from ROS 2 when not in dry_run/estop mode (flags bit 0)
      if (flags & 0x01) {
        if (motorsActive && (millis() - lastCommandMs > 300)) {
          stopMotors();
        }
      } else {
        lastCommandMs = millis();
        applyTwistCommand(linX, angZ);
      }
    }
    pktSize = udp.parsePacket();
  }
}

void flushRosTelemetryPacket() {
  if (!hasRosClient || (millis() - lastRosPacketMs) > 3000) {
    batchedFrames = 0;
    lastFlushMs = millis();
    return;
  }

  readMpu6050();

  txPacket[0] = 'N';
  txPacket[1] = 'C';
  txPacket[2] = 'L';
  txPacket[3] = '1';
  memcpy(&txPacket[4], &txSeq, 4);
  uint16_t ms16 = (uint16_t)(millis() & 0xFFFF);
  memcpy(&txPacket[8], &ms16, 2);
  memcpy(&txPacket[10], imuRaw, 12);
  txPacket[22] = (imuAvailable ? 0x80 : 0x00) | (batchedFrames & 0x7F);

  size_t totalBytes = 23 + (size_t)batchedFrames * LD14_FRAME_SIZE;
  udp.beginPacket(rosClientIP, rosClientPort);
  udp.write(txPacket, totalBytes);
  udp.endPacket();

  txSeq++;
  batchedFrames = 0;
  lastFlushMs = millis();
}

void readLidarBytes() {
  while (Serial2.available() > 0) {
    uint8_t b = (uint8_t)Serial2.read();
    if (frameIdx == 0) {
      if (b == 0x54) frameBuf[frameIdx++] = b;
    } else if (frameIdx == 1) {
      if ((b & 0x1F) == 12) {
        frameBuf[frameIdx++] = b;
      } else if (b == 0x54) {
        frameBuf[0] = 0x54;
        frameIdx = 1;
      } else {
        frameIdx = 0;
      }
    } else {
      frameBuf[frameIdx++] = b;
      if (frameIdx == LD14_FRAME_SIZE) {
        memcpy(&txPacket[23 + (size_t)batchedFrames * LD14_FRAME_SIZE], frameBuf, LD14_FRAME_SIZE);
        batchedFrames++;
        lidarFramesThisWindow++;
        frameIdx = 0;

        if (batchedFrames >= MAX_BATCH_FRAMES) {
          flushRosTelemetryPacket();
        }
      }
    }
  }
}

// =========================================================================
// 7. TEAMMATE'S HTTP DASHBOARD HANDLERS (100% Preserved)
// =========================================================================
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
  server.send(200, "application/json", "{\"status\":\"ok\",\"device\":\"NavAI-ESP32\",\"lidar_udp\":8888}");
}

void handleMotorTest() {
  sendCorsHeaders();
  server.send(200, "text/plain", "Running 4-step motor test (check wheels & Serial Monitor)...");

  Serial.println("=== TEST 1: Motor A Left (ENA=25, IN1=26, IN2=27) FORWARD ===");
  setSingleMotor(IN1, IN2, ENA, 255); setSingleMotor(IN3, IN4, ENB, 0); delay(1000);
  Serial.println("=== TEST 2: Motor A Left (ENA=25, IN1=26, IN2=27) REVERSE ===");
  setSingleMotor(IN1, IN2, ENA, -255); setSingleMotor(IN3, IN4, ENB, 0); delay(1000);
  Serial.println("=== TEST 3: Motor B Right (ENB=32, IN3=33, IN4=14) FORWARD ===");
  setSingleMotor(IN1, IN2, ENA, 0); setSingleMotor(IN3, IN4, ENB, 255); delay(1000);
  Serial.println("=== TEST 4: Motor B Right (ENB=32, IN3=33, IN4=14) REVERSE ===");
  setSingleMotor(IN1, IN2, ENA, 0); setSingleMotor(IN3, IN4, ENB, -255); delay(1000);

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

  int leftPwm = 0, rightPwm = 0;
  if (server.hasArg("left") && server.hasArg("right")) {
    leftPwm = mapPercentToPwm(server.arg("left").toInt());
    rightPwm = mapPercentToPwm(server.arg("right").toInt());
  } else if (server.hasArg("dir")) {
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

  int leftPwm = 0, rightPwm = 0, leftPct = 0, rightPct = 0;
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
// 8. SETUP & MAIN LOOP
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

  // Initialize LD14 UART2 on P13 (GPIO 13)
  Serial2.setRxBufferSize(2048);
  Serial2.begin(LIDAR_BAUD, SERIAL_8N1, LIDAR_RX_PIN, -1);

  // Initialize MPU-6050 IMU on P21/P22
  initMpu6050();

  if (USE_AP_MODE) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.println("\n=== NavAI + ROS2 LiDAR ESP32 Access Point Ready ===");
    Serial.print("Wi-Fi SSID   : "); Serial.println(AP_SSID);
    Serial.print("Password     : "); Serial.println(AP_PASS);
    Serial.print("HTTP Endpoint: http://"); Serial.print(WiFi.softAPIP()); Serial.println("/move");
    Serial.print("ROS2 UDP     : "); Serial.print(WiFi.softAPIP()); Serial.printf(":%u\n", ROS_UDP_PORT);
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.print("Connecting to Wi-Fi");
    while (WiFi.status() != WL_CONNECTED) {
      delay(400);
      Serial.print(".");
    }
    Serial.println("\n=== NavAI + ROS2 LiDAR ESP32 Connected ===");
    Serial.print("HTTP Endpoint: http://"); Serial.print(WiFi.localIP()); Serial.println("/move");
    Serial.print("ROS2 UDP     : "); Serial.print(WiFi.localIP()); Serial.printf(":%u\n", ROS_UDP_PORT);
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/test", HTTP_GET, handleMotorTest);
  server.on("/move", HTTP_OPTIONS, handleOptions);
  server.on("/move", HTTP_GET, handleMoveGet);
  server.on("/move", HTTP_POST, handleMovePost);
  server.begin();

  udp.begin(ROS_UDP_PORT);
  lastFlushMs = millis();
  lastDiagMs = millis();
  Serial.println("HTTP server (port 80) + ROS 2 LiDAR/IMU UDP bridge (port 8888) started.");
}

void loop() {
  server.handleClient();
  pollRosUdpCommands();
  readLidarBytes();

  uint32_t now = millis();

  // Safety failsafe: stop motors if both HTTP & ROS 2 commands time out
  if (motorsActive && (now - lastCommandMs > FAILSAFE_TIMEOUT_MS)) {
    stopMotors();
    Serial.println("[FAILSAFE] Command timeout — motors stopped.");
  }

  // Flush LD14 + IMU UDP telemetry at >= 40 Hz when ROS 2 is connected
  if ((now - lastFlushMs) >= 25) {
    flushRosTelemetryPacket();
  }

  // Print live status every 2 seconds on Serial Monitor
  if ((now - lastDiagMs) >= 2000) {
    float fps = (lidarFramesThisWindow * 1000.0f) / (float)(now - lastDiagMs);
    IPAddress myIp = USE_AP_MODE ? WiFi.softAPIP() : WiFi.localIP();
    bool rosActive = hasRosClient && ((now - lastRosPacketMs) <= 1500);
    Serial.printf("[Status] IP=%s | LiDAR=%.0f pkt/s (%s) | IMU=%s | ROS2=%s | cmd=(%.2f, %.2f)\n",
                  myIp.toString().c_str(),
                  fps,
                  (fps > 30.0f) ? "SPINNING OK" : "NO DATA - check P13/Yellow wire",
                  imuAvailable ? "OK" : "N/A",
                  rosActive ? "CONNECTED" : "WAITING",
                  lastRosLin,
                  lastRosAng);
    lidarFramesThisWindow = 0;
    lastDiagMs = now;
  }
}
