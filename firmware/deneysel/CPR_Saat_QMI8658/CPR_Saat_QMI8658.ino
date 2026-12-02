#include <Wire.h>
#include <esp_timer.h>
#include <math.h>

constexpr uint8_t QMI_ADDR = 0x6B;
constexpr uint32_t PERIOD_US = 10000;
constexpr float DT = 0.01f;
constexpr float G = 9.80665f;
constexpr float DEG_TO_RAD_F = 0.01745329252f;
constexpr float ARM_VELOCITY = 0.015f;
constexpr int MAX_CYCLE_SAMPLES = 252;
TwoWire imuWire(0);

struct Orientation {
  float w = 1, x = 0, y = 0, z = 0;

  void normalize() {
    float n = sqrtf(w*w + x*x + y*y + z*z);
    w /= n;
    x /= n;
    y /= n;
    z /= n;
  }

  void init(float ax, float ay, float az) {
    float n = sqrtf(ax*ax + ay*ay + az*az);
    az /= n;
    if (az < -0.9999f) {
      w = y = z = 0;
      x = 1;
    } else {
      w = 1 + az;
      x = ay / n;
      y = -ax / n;
      z = 0;
      normalize();
    }
  }

  void integrate(float gx, float gy, float gz, float dt) {
    float speed = sqrtf(gx*gx + gy*gy + gz*gz);
    float half = 0.5f * speed * dt;
    float scale = speed > 1e-8f ? sinf(half)/speed : 0.5f*dt;
    float dw = cosf(half), dx = gx*scale, dy = gy*scale, dz = gz*scale;

    float nw = w*dw - x*dx - y*dy - z*dz;
    float nx = w*dx + x*dw + y*dz - z*dy;
    float ny = w*dy - x*dz + y*dw + z*dx;
    float nz = w*dz + x*dy - y*dx + z*dw;
    w = nw;
    x = nx;
    y = ny;
    z = nz;
    normalize();
  }

  float vertical(const float a[6], const float bias[6], float dt) {
    integrate((a[3]-bias[3])*DEG_TO_RAD_F,
              (a[4]-bias[4])*DEG_TO_RAD_F,
              (a[5]-bias[5])*DEG_TO_RAD_F, dt);

    float n = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    float weight = fmaxf(0, 1 - fabsf(n-G)/(0.15f*G));

    if (n > 1e-6f && weight > 0) {
      float ax = a[0]/n, ay = a[1]/n, az = a[2]/n;
      float vx = 2*(x*z-w*y), vy = 2*(y*z+w*x), vz = 1-2*(x*x+y*y);
      float gain = 0.8f * weight;
      integrate(gain*(ay*vz-az*vy), gain*(az*vx-ax*vz),
                gain*(ax*vy-ay*vx), dt);
    }

    return 2*(x*z-w*y)*a[0] + 2*(y*z+w*x)*a[1]
         + (1-2*(x*x+y*y))*a[2] - G;
  }
};

Orientation orientation;

bool calibrating = true, dataFault = false;
bool havePrevious = false;
int stillCount = 0;
float mean[6] = {}, m2[6] = {};
uint64_t nextRead = 0, previousTime = 0, nextGrid = 0;
float previousVertical = 0;
const char *stateText = "SABIT TUT";

bool filtersReady = false, armed = false, haveBoundary = false;
float accelerationLow = 0, accelerationBaseline = 0, previousHigh = 0;
float velocityIntegral = 0, velocityBaseline = 0, previousVelocity = 0;
float cycleAcceleration[MAX_CYCLE_SAMPLES], cycleVelocity[MAX_CYCLE_SAMPLES];
int cycleLength = 0;
uint64_t boundaryTime = 0, resultStart = 0, resultEnd = 0;
uint32_t lastSampleMs = 0;

float resultDepth = 0, resultBpm = 0;
bool resultPending = false;
uint32_t acceptedCycles = 0, lastResultMs = 0, lastDisplayMs = 0;

bool qmiWrite(uint8_t reg, uint8_t value) {
  imuWire.beginTransmission(QMI_ADDR);
  imuWire.write(reg);
  imuWire.write(value);
  return imuWire.endTransmission() == 0;
}

bool qmiRead(uint8_t reg, uint8_t *buffer, uint8_t length) {
  imuWire.beginTransmission(QMI_ADDR);
  imuWire.write(reg);

  if (imuWire.endTransmission(false) != 0) return false;
  if (imuWire.requestFrom(QMI_ADDR, length, true) != length) return false;

  for (int i = 0; i < length; ++i) buffer[i] = imuWire.read();
  return true;
}

uint64_t clockUs() {
  return (uint64_t)esp_timer_get_time();
}

bool initImu() {
  imuWire.begin(47, 48);
  imuWire.setClock(100000);
  imuWire.setTimeOut(50);
  uint8_t identity;
  if (!qmiRead(0x00, &identity, 1) || identity != 0x05) return false;
  bool ok = qmiWrite(0x08, 0x00) && qmiWrite(0x02, 0x40) &&
            qmiWrite(0x03, 0x16) && qmiWrite(0x04, 0x46) &&
            qmiWrite(0x06, 0x00) && qmiWrite(0x08, 0x03);
  delay(200);
  uint8_t accelConfig, gyroConfig;
  return ok && qmiRead(0x03, &accelConfig, 1) &&
         qmiRead(0x04, &gyroConfig, 1) &&
         accelConfig == 0x16 && gyroConfig == 0x46;
}

int16_t signedWord(const uint8_t *bytes) {
  return (int16_t)((uint16_t(bytes[1]) << 8) | bytes[0]);
}

const char *readImu(float a[6]) {
  uint8_t raw[12];
  if (!qmiRead(0x35, raw, sizeof(raw))) return "QMI I2C OKUMA HATASI";
  for (int i = 0; i < 3; ++i) {
    int16_t accel = signedWord(raw + 2*i);
    int16_t gyro = signedWord(raw + 6 + 2*i);
    if (abs(int(accel)) > 32000) return "IVME OLCUM SINIRI (+/-4 g)";
    if (abs(int(gyro)) > 32000) return "JIROSKOP OLCUM SINIRI";
    a[i] = accel / 8192.0f * G;
    a[i+3] = gyro / 128.0f;
  }
  return nullptr;
}

void startCalibration() {
  calibrating = true;
  dataFault = false;
  havePrevious = false;
  filtersReady = armed = haveBoundary = resultPending = false;
  stillCount = cycleLength = 0;

  for (int i = 0; i < 6; ++i) mean[i] = m2[i] = 0;

  lastSampleMs = millis();
  stateText = "SABIT TUT";
  Serial.println("# 5 saniye sabit tut. Baslatma komutu gerekmiyor.");
}

void failData(const char *reason) {
  dataFault = true;
  resultPending = false;
  stateText = reason;
  Serial.print("# ");
  Serial.println(reason);
  Serial.println("# Sensor sabitken r gonder.");
}

void calibrate(const float a[6]) {
  ++stillCount;

  for (int i = 0; i < 6; ++i) {
    float d = a[i] - mean[i];
    mean[i] += d/stillCount;
    m2[i] += d*(a[i]-mean[i]);
  }

  if (stillCount < 500) return;

  float norm = sqrtf(mean[0]*mean[0] + mean[1]*mean[1] + mean[2]*mean[2]);
  bool valid = norm >= 0.8f*G && norm <= 1.2f*G;

  for (int i = 0; i < 6; ++i) {
    float limit = i < 3 ? 0.015f*G : 0.5f;
    if (sqrtf(m2[i]/(stillCount-1)) > limit) valid = false;
    if (i >= 3 && fabsf(mean[i]) > 10) valid = false;
  }

  if (!valid) {
    Serial.println("# Sabit olcum uygun degil. Tekrar deniyorum.");
    startCalibration();
    return;
  }

  orientation.init(mean[0], mean[1], mean[2]);
  accelerationLow = accelerationBaseline = norm-G;
  previousHigh = velocityIntegral = velocityBaseline = previousVelocity = 0;
  filtersReady = true;
  calibrating = false;
  acceptedCycles = 0;
  stateText = "BASIS BEKLENIYOR";
  Serial.println("# HAZIR. Bas-birak yapabilirsin.");
}

void finishCycle(uint64_t endTime) {
  if (cycleLength < 2) return;

  float duration = (cycleLength-1)*DT;
  if (duration < 0.25f || duration > 2.5f) return;

  float average = 0, sum = 0;
  for (int i = 0; i < cycleLength; ++i) {
    float d = cycleAcceleration[i] - average;
    average += d/(i+1);
    sum += d*(cycleAcceleration[i]-average);
  }
  if (sqrtf(sum/cycleLength) < 0.04f) return;

  cycleVelocity[0] = 0;
  for (int i = 1; i < cycleLength; ++i) {
    cycleVelocity[i] = cycleVelocity[i-1] +
      0.5f*DT*(cycleAcceleration[i-1]+cycleAcceleration[i]);
  }

  float endVelocity = cycleVelocity[cycleLength-1];
  for (int i = 0; i < cycleLength; ++i) {
    cycleVelocity[i] -= (float(i)/(cycleLength-1))*endVelocity;
  }

  float endPosition = 0;
  for (int i = 1; i < cycleLength; ++i) {
    endPosition += 0.5f*DT*(cycleVelocity[i-1]+cycleVelocity[i]);
  }

  float position = 0, low = 0, high = 0;
  for (int i = 1; i < cycleLength; ++i) {
    position += 0.5f*DT*(cycleVelocity[i-1]+cycleVelocity[i]);
    float corrected = position - (float(i)/(cycleLength-1))*endPosition;
    low = fminf(low, corrected);
    high = fmaxf(high, corrected);
  }

  float depth = (high-low)*100.0f;
  float bpm = 60.0f/duration;
  if (!isfinite(depth) || !isfinite(bpm)) return;

  resultStart = boundaryTime;
  resultEnd = endTime;
  resultDepth = depth;
  resultBpm = bpm;
  lastResultMs = millis();
  ++acceptedCycles;
  resultPending = true;
}

void processMotion(float a, uint64_t timeUs) {
  static const float alpha10 = 1-expf(-6.28318530718f*10.0f*DT);
  static const float alpha03 = 1-expf(-6.28318530718f*0.3f*DT);
  if (!filtersReady) return;

  accelerationLow += alpha10*(a-accelerationLow);
  accelerationBaseline += alpha03*(accelerationLow-accelerationBaseline);
  float high = accelerationLow-accelerationBaseline;
  velocityIntegral += 0.5f*DT*(previousHigh+high);
  previousHigh = high;
  velocityBaseline += alpha03*(velocityIntegral-velocityBaseline);
  float velocity = velocityIntegral-velocityBaseline;

  if (cycleLength > 0) {
    if (cycleLength < MAX_CYCLE_SAMPLES) cycleAcceleration[cycleLength++] = a;
    else cycleLength = 0;
  }

  if (velocity > ARM_VELOCITY) armed = true;

  if (armed && previousVelocity > 0 && velocity <= 0) {
    if (!haveBoundary || timeUs-boundaryTime >= 250000) {
      if (cycleLength > 0) finishCycle(timeUs);
      boundaryTime = timeUs;
      haveBoundary = true;
      cycleLength = 1;
      cycleAcceleration[0] = a;
    }
    armed = false;
  }

  previousVelocity = velocity;
}

void pollImu() {
  if (dataFault) return;

  uint64_t now = clockUs();
  if (now < nextRead) return;

  if (now-nextRead >= PERIOD_US) nextRead = now+PERIOD_US;
  else nextRead += PERIOD_US;

  uint8_t status;
  if (!qmiRead(0x2E, &status, 1)) {
    failData("QMI DURUM OKUMA HATASI");
    return;
  }
  if ((status & 0x03) != 0x03) {
    if (millis()-lastSampleMs > 500) failData("QMI VERI AKISI KESILDI");
    return;
  }
  lastSampleMs = millis();
  float a[6];
  const char *error = readImu(a);
  if (error) {
    failData(error);
    return;
  }

  if (calibrating) {
    calibrate(a);
    return;
  }

  uint64_t gap = havePrevious ? now-previousTime : PERIOD_US;
  if (gap > 50000) {
    failData("IVME VERISINDE BOSLUK");
    return;
  }

  float vertical = orientation.vertical(a, mean, gap*1e-6f);
  if (!isfinite(vertical)) {
    failData("IVME VERISI GECERSIZ");
    return;
  }

  if (!havePrevious) {
    havePrevious = true;
    nextGrid = now+PERIOD_US;
    processMotion(vertical, now);
  } else if (gap > 0) {
    while (now >= nextGrid) {
      float fraction = float(nextGrid-previousTime)/float(gap);
      float sample = previousVertical + fraction*(vertical-previousVertical);
      processMotion(sample, nextGrid);
      nextGrid += PERIOD_US;
    }
  }

  previousTime = now;
  previousVertical = vertical;
}

void printDisplay() {
  uint32_t now = millis();
  if (now-lastDisplayMs < 500) return;
  lastDisplayMs = now;
  if (resultPending && !calibrating && !dataFault && now-lastResultMs <= 1000) {
    Serial.printf("D,%lu,%llu,%llu,%.4f,%.2f\n",
                  (unsigned long)acceptedCycles,
                  (unsigned long long)resultStart,
                  (unsigned long long)resultEnd,
                  resultDepth, resultBpm);
    resultPending = false;
  }
}

void handleCommands() {
  static String command;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      uint64_t received = clockUs();
      if (command.startsWith("SYNC,")) {
        unsigned long id = strtoul(command.c_str()+5, nullptr, 10);
        uint64_t sent = clockUs();
        Serial.printf("SYNC,%lu,%llu,%llu\n", id,
                      (unsigned long long)received,
                      (unsigned long long)sent);
      } else if (command == "r" || command == "R") {
        startCalibration();
        nextRead = clockUs()+PERIOD_US;
      }
      command = "";
    } else if (command.length() < 64) {
      command += c;
    } else {
      command = "";
    }
  }
}

void setup() {
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  delay(1500);
  Serial.println("#BOOT,SAAT_QMI8658");
  if (!initImu()) {
    Serial.println("# HATA: QMI8658 bulunamadi veya ayarlanamadi.");
    while (true) delay(1000);
  }
  startCalibration();
  nextRead = clockUs()+PERIOD_US;
}

void loop() {
  handleCommands();
  pollImu();
  printDisplay();
  delay(1);
}
