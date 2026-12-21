#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Adafruit_PWMServoDriver.h>
#include "BluetoothSerial.h"

// ================= PINS =================
const int SDA_PIN = 21;
const int SCL_PIN = 22;

// ================= WIFI (mode 2) =================
char ssid[] = "ur";
char pass[] = "creds";
const int UDP_PORT = 69;

Adafruit_PWMServoDriver pwm(0x40);
const uint8_t MPU = 0x68;
WiFiUDP udp;
BluetoothSerial SerialBT;

// ================= SERVOS (shared) =================
const int NUM = 4;
const int CH[NUM] = {0, 1, 2, 3};
const float CENTER = 90.0;
const float SERVO_DIR[NUM] = {1, 1, 1, 1};            // flip to -1 if a string loosens when it should tighten
const float ALPHA[NUM] = {0, 0.5f * PI, PI, 1.5f * PI};

// ================= ARM MODEL (modes 1 and 2) =================
const float TENDON_R = 0.034;
const float PULLEY_R = 0.018;
const float SERVO_LIMIT_DEG = 90.0;
const float MAX_BEND = 90.0;
const float GAIN = 3.0;
const float DEADBAND_MPU = 1.5;
const float DEADBAND_PHONE = 1.0;
const float SIGN_ROLL = 1;
const float SIGN_PITCH = 1;

// smoothing
const float CF = 0.98;
const float IN_ALPHA = 0.35;
const float QUAT_SLERP = 0.20;
const float OUT_SMOOTH = 0.6;
const float MAX_STEP = 4.0;
const unsigned long STEP_US = 20000;
const unsigned long TIMEOUT_MS = 1500;

// ================= MODE 3 (Bluetooth poses) =================
const int BT_MIN_US = 600;
const int BT_MAX_US = 2400;
const int STEP_DELAY = 8;      // ms per degree
const int HOLD_TIME = 500;     // ms at each pose

const int HELLO_COUNT = 5;
const int helloPoses[HELLO_COUNT][NUM] = {
  {120,   0,  60, 180},
  { 60, 180, 120,   0},
  {120,   0,  60, 180},
  { 60, 180, 120,   0},
  { 90,  90,  90,  90}
};
const int THANKS_COUNT = 2;
const int thanksPoses[THANKS_COUNT][NUM] = {
  {180, 120,   0,  60},
  { 90,  90,  90,  90}
};

// ================= STATE =================
const float RAD2DEG = 57.29578f;
float PHI_MAX;
int mode = 0;                       // 0 = idle, 1 = MPU, 2 = phone WiFi, 3 = Bluetooth
int pendingMode = -1;
bool mpuOk = false;

float cur[NUM] = {90, 90, 90, 90};  // shared current servo angles
int lastUs[NUM] = {-1, -1, -1, -1};
int currentAngle[NUM] = {90, 90, 90, 90};
float theta = 0, phi = 0;
unsigned long lastStep = 0, lastPrint = 0;

// mode 1 (MPU)
float gxBias = 0, gyBias = 0;
float roll = 0, pitch = 0, fRoll = 0, fPitch = 0, offRoll = 0, offPitch = 0;

// mode 2 (phone)
struct Q { float w, x, y, z; };
Q qt = {1, 0, 0, 0}, qs = {1, 0, 0, 0};
bool haveQ = false, haveQs = false, haveOff2 = false;
float rawRoll2 = 0, rawPitch2 = 0, off2Roll = 0, off2Pitch = 0;
unsigned long lastPacket = 0, wifiStart = 0;
bool udpStarted = false, wifiWarned = false;

// ================= SERVO OUTPUT =================
void writeDeg(int i, float deg, int minUs, int maxUs) {
  deg = constrain(deg, 0.0f, 180.0f);
  int us = minUs + (int)roundf((maxUs - minUs) * deg / 180.0f);
  if (us == lastUs[i]) return;
  lastUs[i] = us;
  pwm.writeMicroseconds(CH[i], us);
}

// ================= MPU =================
bool readMPU(float &ax, float &ay, float &az, float &gx, float &gy) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, 14) != 14) return false;
  int16_t rax = (Wire.read() << 8) | Wire.read();
  int16_t ray = (Wire.read() << 8) | Wire.read();
  int16_t raz = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  int16_t rgx = (Wire.read() << 8) | Wire.read();
  int16_t rgy = (Wire.read() << 8) | Wire.read();
  int16_t rgz = (Wire.read() << 8) | Wire.read();
  (void)rgz;
  ax = rax / 16384.0f; ay = ray / 16384.0f; az = raz / 16384.0f;
  gx = rgx / 131.0f;   gy = rgy / 131.0f;
  return true;
}

void initMPU() {
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();
  Wire.beginTransmission(MPU); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission();
  Wire.beginTransmission(MPU); Wire.write(0x1B); Wire.write(0x00); Wire.endTransmission();
  Wire.beginTransmission(MPU); Wire.write(0x1C); Wire.write(0x00); Wire.endTransmission();
}

void seedMPUAngles() {
  float ax, ay, az, gx, gy;
  if (readMPU(ax, ay, az, gx, gy)) {
    roll  = atan2f(ax, hypotf(ay, az)) * RAD2DEG;
    pitch = atan2f(ay, hypotf(ax, az)) * RAD2DEG;
    fRoll = roll; fPitch = pitch;
  }
}

void calibrateMPU() {
  Serial.println("Keep the sensor still and level, calibrating gyro...");
  float sx = 0, sy = 0; int n = 0;
  for (int i = 0; i < 400; i++) {
    float ax, ay, az, gx, gy;
    if (readMPU(ax, ay, az, gx, gy)) { sx += gx; sy += gy; n++; }
    delay(3);
  }
  if (n > 0) { gxBias = sx / n; gyBias = sy / n; }
  seedMPUAngles();
  offRoll = roll; offPitch = pitch;
  Serial.println("Calibrated. Neutral pose set.");
}

// ================= SHARED ARM DRIVER (modes 1 and 2) =================
void driveArm(float tx, float ty, const char* tag) {
  float vx = tx * GAIN, vy = ty * GAIN;
  phi = hypotf(vx, vy);
  if (phi > PHI_MAX) { vx *= PHI_MAX / phi; vy *= PHI_MAX / phi; phi = PHI_MAX; }
  if (phi > 1e-3f) theta = atan2f(vy, vx);

  float phiRad = phi / RAD2DEG;
  for (int i = 0; i < NUM; i++) {
    float windDeg = (TENDON_R * phiRad * cosf(theta - ALPHA[i]) / PULLEY_R) * RAD2DEG;
    float target = CENTER + SERVO_DIR[i] * windDeg;
    float desired = cur[i] + OUT_SMOOTH * (target - cur[i]);
    cur[i] += constrain(desired - cur[i], -MAX_STEP, MAX_STEP);
    writeDeg(i, cur[i], 500, 2500);
  }

  if (millis() - lastPrint > 500) {
    lastPrint = millis();
    Serial.printf("[%s] bend %.1f dir %.0f | servos %.0f %.0f %.0f %.0f\n",
                  tag, phi, theta * RAD2DEG, cur[0], cur[1], cur[2], cur[3]);
  }
}

// ================= MODE 1: MPU =================
void updateMode1(float dt) {
  float ax, ay, az, gx, gy;
  if (readMPU(ax, ay, az, gx, gy)) {
    float accRoll  = atan2f(ax, hypotf(ay, az)) * RAD2DEG;
    float accPitch = atan2f(ay, hypotf(ax, az)) * RAD2DEG;
    roll  = CF * (roll  + (-(gy - gyBias)) * dt) + (1 - CF) * accRoll;
    pitch = CF * (pitch + ( (gx - gxBias)) * dt) + (1 - CF) * accPitch;
  }
  fRoll  += IN_ALPHA * (roll  - fRoll);
  fPitch += IN_ALPHA * (pitch - fPitch);

  float tx = (fRoll  - offRoll)  * SIGN_ROLL;
  float ty = (fPitch - offPitch) * SIGN_PITCH;
  float m = hypotf(tx, ty);
  if (m < DEADBAND_MPU) { tx = ty = 0; }
  else { float k = (m - DEADBAND_MPU) / m; tx *= k; ty *= k; }
  driveArm(tx, ty, "MPU");
}

// ================= MODE 2: PHONE WIFI =================
float wrap180(float d) {
  d = fmodf(d + 180.0f, 360.0f);
  if (d < 0) d += 360.0f;
  return d - 180.0f;
}

Q slerpQ(Q a, Q b, float t) {
  float dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
  if (dot < 0) { b.w = -b.w; b.x = -b.x; b.y = -b.y; b.z = -b.z; dot = -dot; }
  float s0, s1;
  if (dot > 0.9995f) { s0 = 1 - t; s1 = t; }
  else {
    float th = acosf(dot), sn = sinf(th);
    s0 = sinf((1 - t) * th) / sn;
    s1 = sinf(t * th) / sn;
  }
  Q r = { s0 * a.w + s1 * b.w, s0 * a.x + s1 * b.x, s0 * a.y + s1 * b.y, s0 * a.z + s1 * b.z };
  float n = sqrtf(r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z);
  if (n > 1e-6f) { r.w /= n; r.x /= n; r.y /= n; r.z /= n; }
  return r;
}

void handlePacket(const char* s) {
  float a, b, c, d;
  int n = sscanf(s, "%f,%f,%f,%f", &a, &b, &c, &d);
  if (n >= 4) {
    float nrm = sqrtf(a * a + b * b + c * c + d * d);
    if (fabsf(nrm - 1.0f) > 0.1f) d = sqrtf(max(0.0f, 1.0f - a * a - b * b - c * c));
    qt = { d, a, b, c };
    haveQ = true;
    lastPacket = millis();
  } else if (sscanf(s, "%f,%f,%f", &a, &b, &c) == 3) {
    rawRoll2  = atan2f(a, hypotf(b, c)) * RAD2DEG;
    rawPitch2 = atan2f(b, hypotf(a, c)) * RAD2DEG;
    haveQ = false;
    lastPacket = millis();
    if (!haveOff2) { off2Roll = rawRoll2; off2Pitch = rawPitch2; haveOff2 = true; }
  }
}

void serviceWifi() {
  if (!udpStarted) {
    if (WiFi.status() == WL_CONNECTED) {
      udp.begin(UDP_PORT);
      udpStarted = true;
      Serial.print("WiFi connected. ESP32 IP: ");
      Serial.println(WiFi.localIP());
    } else if (!wifiWarned && millis() - wifiStart > 15000) {
      wifiWarned = true;
      Serial.println("WiFi still not connected - check hotspot name/password (still trying)");
    }
    return;
  }
  char buf[96];
  while (udp.parsePacket() > 0) {
    int len = udp.read(buf, sizeof(buf) - 1);
    if (len > 0) { buf[len] = 0; handlePacket(buf); }
  }
}

void updateMode2() {
  bool live = udpStarted && lastPacket != 0 && (millis() - lastPacket < TIMEOUT_MS);
  float tx = 0, ty = 0;
  if (live) {
    if (haveQ) {
      if (!haveQs) { qs = qt; haveQs = true; }
      qs = slerpQ(qs, qt, QUAT_SLERP);
      float ux = 2 * (qs.x * qs.z + qs.w * qs.y);
      float uy = 2 * (qs.y * qs.z - qs.w * qs.x);
      float uz = 1 - 2 * (qs.x * qs.x + qs.y * qs.y);
      rawRoll2  = atan2f(ux, hypotf(uy, uz)) * RAD2DEG;
      rawPitch2 = atan2f(uy, hypotf(ux, uz)) * RAD2DEG;
      if (!haveOff2) { off2Roll = rawRoll2; off2Pitch = rawPitch2; haveOff2 = true; }
    }
    tx = wrap180(rawRoll2  - off2Roll)  * SIGN_ROLL;
    ty = wrap180(rawPitch2 - off2Pitch) * SIGN_PITCH;
    float m = hypotf(tx, ty);
    if (m < DEADBAND_PHONE) { tx = ty = 0; }
    else { float k = (m - DEADBAND_PHONE) / m; tx *= k; ty *= k; }
  } else {
    haveQs = false;
  }
  driveArm(tx, ty, "PHONE");
}

// ================= MODE 3: BLUETOOTH POSES =================
// returns true if the user typed 1/2/3 (abort current sequence)
bool pollAbort() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c >= '1' && c <= '3') { pendingMode = c - '0'; return true; }
  }
  return false;
}

bool moveToPose(const int target[NUM]) {
  bool moving = true;
  while (moving) {
    moving = false;
    for (int i = 0; i < NUM; i++) {
      if (currentAngle[i] != target[i]) {
        currentAngle[i] += (target[i] > currentAngle[i]) ? 1 : -1;
        writeDeg(i, currentAngle[i], BT_MIN_US, BT_MAX_US);
        moving = true;
      }
    }
    delay(STEP_DELAY);
    if (pollAbort()) return false;
  }
  return true;
}

void playSequence(const int poses[][NUM], int count) {
  for (int p = 0; p < count; p++) {
    Serial.printf("Pose %d\n", p + 1);
    if (!moveToPose(poses[p])) return;
    unsigned long t = millis();
    while (millis() - t < HOLD_TIME) { if (pollAbort()) return; delay(5); }
  }
}

void handleBtCommand(String cmd) {
  cmd.toLowerCase();
  cmd.trim();
  if (cmd.length() == 0) return;
  Serial.println("Heard: " + cmd);

  if (cmd.indexOf("hello") >= 0) {
    SerialBT.println("Saying hello...");
    playSequence(helloPoses, HELLO_COUNT);
    SerialBT.println("Done");
  } else if (cmd.indexOf("thank") >= 0) {
    SerialBT.println("You're welcome...");
    playSequence(thanksPoses, THANKS_COUNT);
    SerialBT.println("Done");
  } else if (cmd.indexOf("center") >= 0 || cmd.indexOf("reset") >= 0 || cmd.indexOf("home") >= 0) {
    const int home[NUM] = {90, 90, 90, 90};
    moveToPose(home);
    SerialBT.println("Centered");
  } else {
    SerialBT.println("Not understood: " + cmd);
  }
  while (SerialBT.available()) SerialBT.read();
}

// ================= MODE SWITCHING =================
void setMode(int m) {
  if (m == mode) return;
  if (m == 1 && !mpuOk) { Serial.println("MPU6050 not available - mode 1 disabled"); return; }

  // leave old mode
  if (mode == 2) {
    udp.stop();
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    udpStarted = false;
  } else if (mode == 3) {
    SerialBT.end();
    for (int i = 0; i < NUM; i++) cur[i] = currentAngle[i];   // hand the pose back, no jump
  }

  mode = m;

  // enter new mode
  if (mode == 1) {
    seedMPUAngles();
    Serial.println(">>> MODE 1: MPU tilt control");
  } else if (mode == 2) {
    haveQ = false; haveQs = false; haveOff2 = false; lastPacket = 0;
    udpStarted = false; wifiWarned = false;
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(ssid, pass);
    wifiStart = millis();
    Serial.println(">>> MODE 2: phone over WiFi (connecting, watch for the IP)");
  } else if (mode == 3) {
    for (int i = 0; i < NUM; i++) currentAngle[i] = (int)roundf(cur[i]);
    SerialBT.begin("ESP32_Servo");
    Serial.println(">>> MODE 3: Bluetooth commands. Pair with ESP32_Servo, send hello / thanks / center");
  }
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '1' || c == '2' || c == '3') {
      setMode(c - '0');
    } else if (c == 'z') {
      if (mode == 1) {
        offRoll = roll; offPitch = pitch; fRoll = roll; fPitch = pitch;
        Serial.println("MPU zeroed");
      } else if (mode == 2) {
        haveOff2 = false;                       // re-zero on the next packet
        Serial.println("Phone zeroed");
      }
    } else if (c == '?') {
      Serial.println("1 = MPU, 2 = phone WiFi, 3 = Bluetooth, z = re-zero, ? = help");
    }
  }
}

// ================= SETUP / LOOP =================
void setup() {
  Serial.begin(115200);
  PHI_MAX = min(MAX_BEND, SERVO_LIMIT_DEG * PULLEY_R / TENDON_R);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);
  for (int i = 0; i < NUM; i++) writeDeg(i, cur[i], 500, 2500);

  Wire.beginTransmission(MPU);
  if (Wire.endTransmission() == 0) {
    initMPU();
    delay(100);
    calibrateMPU();
    mpuOk = true;
  } else {
    Serial.println("MPU6050 NOT FOUND - mode 1 disabled (modes 2 and 3 still work)");
  }

  Serial.println("Type 1 = MPU, 2 = phone WiFi, 3 = Bluetooth, z = re-zero, ? = help");
  if (mpuOk) setMode(1);
  lastStep = micros();
}

void loop() {
  handleSerial();
  if (pendingMode >= 0) { int m = pendingMode; pendingMode = -1; setMode(m); }

  if (mode == 2) serviceWifi();

  if (mode == 3) {
    if (SerialBT.available()) {
      String cmd = SerialBT.readStringUntil('\n');
      handleBtCommand(cmd);
    }
  }

  unsigned long now = micros();
  if (now - lastStep >= STEP_US) {
    float dt = (now - lastStep) / 1e6f;
    if (dt > 0.05f) dt = 0.05f;
    lastStep = now;
    if (mode == 1) updateMode1(dt);
    else if (mode == 2) updateMode2();
  }
}
