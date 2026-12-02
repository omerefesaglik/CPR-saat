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
constexpr int STILL_SAMPLES = 100;  // Approximately 1 second of fresh data.
constexpr float ACCEL_COUNTS_PER_G = 4096;  // CTRL2 0x26: +/-8 g
constexpr float GYRO_COUNTS_PER_DPS = 32;   // CTRL3 0x66: +/-1024 dps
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

  float vertical(const float a[6], const float bias[3], float dt, float &lateral) {
    integrate((a[3]-bias[0])*DEG_TO_RAD_F,
              (a[4]-bias[1])*DEG_TO_RAD_F,
              (a[5]-bias[2])*DEG_TO_RAD_F, dt);

    float n = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    float weight = fmaxf(0, 1 - fabsf(n-G)/(0.15f*G));
    float vx = 2*(x*z-w*y), vy = 2*(y*z+w*x), vz = 1-2*(x*x+y*y);
    float up = vx*a[0] + vy*a[1] + vz*a[2];
    lateral = sqrtf(fmaxf(0, n*n-up*up));
    // Horizontal acceleration can resemble tilt even when |a| is close to 1 g.
    weight *= fmaxf(0, 1-lateral/(0.20f*G));

    if (n > 1e-6f && weight > 0) {
      float ax = a[0]/n, ay = a[1]/n, az = a[2]/n;
      float gain = 0.8f * weight;
      integrate(gain*(ay*vz-az*vy), gain*(az*vx-ax*vz),
                gain*(ax*vy-ay*vx), dt);
    }

    return 2*(x*z-w*y)*a[0] + 2*(y*z+w*x)*a[1]
         + (1-2*(x*x+y*y))*a[2] - G;
  }
};

Orientation orientation;

bool calibrating = true, configured = false, haveBias = false;
float gyroBias[3] = {};
float restingVertical = 0;
uint64_t nextConfigure = 0, suppressUntil = 0, lastFresh = 0;
bool havePrevious = false;
int stillCount = 0;
float mean[6] = {}, m2[6] = {};
uint64_t nextRead = 0, previousTime = 0, nextGrid = 0;
float previousVertical = 0;
float previousLateral = 0;
bool previousFastTurn = false, traceEnabled = false;

bool filtersReady = false, armed = false, haveBoundary = false;
float accelerationLow = 0, accelerationBaseline = 0, previousHigh = 0;
float velocityIntegral = 0, velocityBaseline = 0, previousVelocity = 0;
float cycleAcceleration[MAX_CYCLE_SAMPLES], cycleVelocity[MAX_CYCLE_SAMPLES];
int cycleLength = 0;
float downTravel = 0, returnTravel = 0;
bool sawDescent = false;
int quietSamples = 0;
int steadyImuSamples = 0;
uint64_t lastQuietUs = 0;
bool cycleStartedAtRest = false;
// Up to 200 ms of valid recent samples precede the first detectable descent.
constexpr int LEAD_SAMPLES = 20;
float leadA[LEAD_SAMPLES], leadSide[LEAD_SAMPLES];
bool leadTurn[LEAD_SAMPLES];
int leadWrite = 0, leadCount = 0;
float lateralSquares = 0;
int fastTurnSamples = 0;
uint64_t boundaryTime = 0, resultStart = 0, resultEnd = 0;

float resultDepth = 0, resultBpm = 0;
bool resultPending = false;
uint32_t acceptedCycles = 0;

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
  uint8_t identity;
  if (!qmiRead(0x00, &identity, 1) || identity != 0x05) return false;
  bool ok = qmiWrite(0x08, 0x00) && qmiWrite(0x02, 0x40) &&
            qmiWrite(0x03, 0x26) && qmiWrite(0x04, 0x66) &&
            qmiWrite(0x06, 0x00) && qmiWrite(0x08, 0x03);
  delay(200);
  uint8_t accelConfig, gyroConfig;
  return ok && qmiRead(0x03, &accelConfig, 1) &&
         qmiRead(0x04, &gyroConfig, 1) &&
         accelConfig == 0x26 && gyroConfig == 0x66;
}

int16_t signedWord(const uint8_t *bytes) {
  return (int16_t)((uint16_t(bytes[1]) << 8) | bytes[0]);
}

bool readImu(float a[6], bool &accelClip, bool &gyroClip) {
  uint8_t raw[12];
  if (!qmiRead(0x35, raw, sizeof(raw))) return false;
  for (int i = 0; i < 3; ++i) {
    int16_t accel = signedWord(raw + 2*i);
    int16_t gyro = signedWord(raw + 6 + 2*i);
    accelClip |= abs(int(accel)) > 32000;
    gyroClip |= abs(int(gyro)) > 32000;
    a[i] = accel / ACCEL_COUNTS_PER_G * G;
    a[i+3] = gyro / GYRO_COUNTS_PER_DPS;
  }
  return true;
}

void resetMotion() {
  havePrevious = false;
  filtersReady = armed = haveBoundary = resultPending = false;
  cycleLength = 0;
  quietSamples = 0;
  steadyImuSamples = 0;
  lastQuietUs = 0;
  cycleStartedAtRest = false;
  leadCount = 0;
  previousHigh = velocityIntegral = velocityBaseline = previousVelocity = 0;
}

void startCalibration() {
  calibrating = true;
  resetMotion();
  stillCount = 0;
  suppressUntil = 0;
  Serial.println("# Saati yaklasik 1 saniye sabit tut.");
}

void realignAfterLoss(const char *reason) {
  if (!calibrating) {
    Serial.print("# ");
    Serial.println(reason);
    startCalibration();
  }
  stillCount = 0;
}

bool updateStillWindow(const float a[6]) {
  float norm = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
  bool plausible = fabsf(norm-G) < 0.08f*G;
  for (int i = 0; i < 3; ++i) {
    float rate = a[i+3] - (haveBias ? gyroBias[i] : 0);
    if (fabsf(rate) > (haveBias ? 1.5f : 4.0f)) plausible = false;
  }
  if (!plausible) {
    stillCount = 0;
    return false;
  }
  if (!stillCount) {
    for (int i = 0; i < 6; ++i) mean[i] = m2[i] = 0;
  }
  ++stillCount;

  for (int i = 0; i < 6; ++i) {
    float d = a[i] - mean[i];
    mean[i] += d/stillCount;
    m2[i] += d*(a[i]-mean[i]);
  }

  if (stillCount < STILL_SAMPLES) return false;
  stillCount = 0;

  for (int i = 0; i < 6; ++i) {
    float limit = i < 3 ? 0.015f*G : 0.5f;
    if (m2[i] > limit*limit*(STILL_SAMPLES-1)) return false;
  }

  for (int i = 0; i < 3; ++i) {
    gyroBias[i] += (haveBias ? 0.1f : 1.0f)*(mean[i+3]-gyroBias[i]);
  }

  orientation.init(mean[0], mean[1], mean[2]);
  restingVertical = sqrtf(mean[0]*mean[0]+mean[1]*mean[1]+mean[2]*mean[2])-G;
  haveBias = true;
  resetMotion();
  lastQuietUs = lastFresh;
  if (calibrating) Serial.println("# HAZIR. Bas-birak yapabilirsin.");
  calibrating = false;
  return true;
}

void finishCycle(uint64_t endTime) {
  if (cycleLength < 2) return;

  float duration = (cycleLength-1)*DT;
  if (duration < 0.25f || duration > 2.5f) return;

  // A decaying velocity filter can cross zero after the hand has stopped.
  // Look for both phases in the observed velocity, before endpoint correction.
  float largerTravel = fmaxf(downTravel, returnTravel);
  float smallerTravel = fminf(downTravel, returnTravel);
  if (!sawDescent || smallerTravel <= 0 || smallerTravel < 0.25f*largerTravel) {
    if (traceEnabled) {
      Serial.printf("E,%llu,%llu,EKSIK_HAREKET\n",
                    (unsigned long long)boundaryTime, (unsigned long long)endTime);
    }
    return;
  }

  float average = 0, sum = 0;
  for (int i = 0; i < cycleLength; ++i) {
    float d = cycleAcceleration[i] - average;
    average += d/(i+1);
    sum += d*(cycleAcceleration[i]-average);
  }
  float verticalVariance = sum/cycleLength;
  if (sqrtf(verticalVariance) < 0.04f) return;
  // Evaluate the complete cycle. A single lateral jolt must not erase either boundary.
  float lateralPower = lateralSquares/cycleLength;
  // Lateral RMS floor in m/s2 avoids gating on small static tilt errors.
  bool mostlyLateral = lateralPower > 0.75f*0.75f &&
                       lateralPower > 2.25f*verticalVariance;
  bool sustainedTurn = fastTurnSamples > 0.30f*cycleLength;
  if (mostlyLateral || sustainedTurn) {
    if (traceEnabled) {
      Serial.printf("E,%llu,%llu,%s\n", (unsigned long long)boundaryTime,
                    (unsigned long long)endTime, mostlyLateral ? "YAN" : "DONUS");
    }
    return;
  }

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
    float fraction = float(i)/(cycleLength-1);
    // From rest, a constant acceleration bias produces quadratic position drift.
    // Removing it preserves the known zero initial speed and closes the cycle.
    float driftFraction = cycleStartedAtRest ? fraction*fraction : fraction;
    float corrected = position - driftFraction*endPosition;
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
  ++acceptedCycles;
  resultPending = true;
  if (traceEnabled && cycleStartedAtRest) {
    Serial.printf("F,%llu,%llu,ILK_BASIS\n", (unsigned long long)boundaryTime,
                  (unsigned long long)endTime);
  }
}

void beginCycle(float a, float lateral, bool fastTurn, uint64_t timeUs) {
  boundaryTime = timeUs;
  haveBoundary = true;
  cycleStartedAtRest = false;
  cycleLength = 1;
  cycleAcceleration[0] = a;
  lateralSquares = lateral*lateral;
  fastTurnSamples = fastTurn;
  downTravel = returnTravel = 0;
  sawDescent = false;
}

void beginFromRest(float a, float lateral, bool fastTurn, uint64_t timeUs) {
  // An empty history after a dropout or long cycle does not establish rest.
  bool recentRest = lastQuietUs != 0 && timeUs >= lastQuietUs &&
                    timeUs-lastQuietUs <= LEAD_SAMPLES*PERIOD_US;
  if (leadCount == 0) {
    beginCycle(a, lateral, fastTurn, timeUs);
    cycleStartedAtRest = recentRest;
    return;
  }
  int slot = (leadWrite+LEAD_SAMPLES-leadCount)%LEAD_SAMPLES;
  beginCycle(leadA[slot], leadSide[slot], leadTurn[slot], timeUs-leadCount*PERIOD_US);
  cycleStartedAtRest = recentRest;
  for (int i = 1; i < leadCount; ++i) {
    slot = (slot+1)%LEAD_SAMPLES;
    cycleAcceleration[cycleLength++] = leadA[slot];
    lateralSquares += leadSide[slot]*leadSide[slot];
    fastTurnSamples += leadTurn[slot];
  }
  cycleAcceleration[cycleLength++] = a;
  lateralSquares += lateral*lateral;
  fastTurnSamples += fastTurn;
  leadCount = 0;
}

void processMotion(float a, float lateral, bool fastTurn, uint64_t timeUs) {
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

  // Discard stale boundaries over a pause, without disturbing the orientation.
  if (fabsf(velocity) < ARM_VELOCITY && fabsf(high) < 0.25f) {
    if (quietSamples < 25) ++quietSamples;
  } else quietSamples = 0;
  if (quietSamples == 25 && steadyImuSamples >= 20) lastQuietUs = timeUs;
  if (quietSamples == 25 || cycleLength >= MAX_CYCLE_SAMPLES) {
    haveBoundary = armed = false;
    cycleLength = 0;
  }
  if (cycleLength > 0) {
    cycleAcceleration[cycleLength++] = a;
    lateralSquares += lateral*lateral;
    fastTurnSamples += fastTurn;
  } else if (velocity < -ARM_VELOCITY && previousVelocity >= -ARM_VELOCITY) {
    // First downward departure supplies the start that periodic crossings lack.
    beginFromRest(a, lateral, fastTurn, timeUs);
  } else {
    // Keep only the samples since the most recent near-rest point.
    if (fabsf(velocity) < 0.25f*ARM_VELOCITY && fabsf(high) < 0.15f) leadCount = 0;
    leadA[leadWrite] = a;
    leadSide[leadWrite] = lateral;
    leadTurn[leadWrite] = fastTurn;
    leadWrite = (leadWrite+1)%LEAD_SAMPLES;
    if (leadCount < LEAD_SAMPLES) ++leadCount;
  }
  if (cycleLength > 0) {
    if (velocity < -ARM_VELOCITY) sawDescent = true;
    downTravel += fmaxf(-velocity, 0)*DT;
    if (sawDescent) returnTravel += fmaxf(velocity, 0)*DT;
  }

  if (velocity > ARM_VELOCITY) armed = true;

  if (armed && previousVelocity > 0 && velocity <= 0) {
    if (!haveBoundary || timeUs-boundaryTime >= 250000) {
      if (cycleLength > 0) finishCycle(timeUs);
      beginCycle(a, lateral, fastTurn, timeUs);
      leadCount = 0;
    }
    armed = false;
  }

  previousVelocity = velocity;
}

void handleSample(const float a[6], bool accelClip, bool gyroClip, uint64_t now) {
  uint64_t gap = lastFresh ? now-lastFresh : PERIOD_US;
  lastFresh = now;
  // Raw accelerometer (m/s2) and gyro (deg/s), including rejected and resting samples.
  if (traceEnabled && Serial.availableForWrite() >= 96) {
    Serial.printf("A,%llu,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%d,%d\n",
                  (unsigned long long)now,a[0],a[1],a[2],a[3],a[4],a[5],
                  accelClip,gyroClip);
  }
  if (gap > 50000) realignAfterLoss("Veri araligi uzadi.");
  if (gyroClip) {
    realignAfterLoss("Jiroskop sinira ulasti.");
    return;
  }
  if (accelClip) {
    stillCount = 0;
    if (!calibrating) {
      orientation.integrate((a[3]-gyroBias[0])*DEG_TO_RAD_F,
                            (a[4]-gyroBias[1])*DEG_TO_RAD_F,
                            (a[5]-gyroBias[2])*DEG_TO_RAD_F, gap*1e-6f);
      resetMotion();
      suppressUntil = now+200000;
    }
    return;
  }
  if (updateStillWindow(a) || calibrating) return;
  float lateral;
  float vertical = orientation.vertical(a, gyroBias, gap*1e-6f, lateral);
  if (!isfinite(vertical)) {
    realignAfterLoss("Yonelim yeniden hesaplaniyor.");
    return;
  }
  float gx = a[3]-gyroBias[0], gy = a[4]-gyroBias[1], gz = a[5]-gyroBias[2];
  float rateSquared = gx*gx + gy*gy + gz*gz;
  if (rateSquared < 8.0f*8.0f && lateral < 0.8f &&
      fabsf(vertical-restingVertical) < 0.4f) {
    if (steadyImuSamples < 20) ++steadyImuSamples;
  } else {
    steadyImuSamples = 0;
  }
  bool fastTurn = rateSquared > 220.0f*220.0f;
  if (now < suppressUntil) return;
  if (!filtersReady) {
    accelerationLow = accelerationBaseline = restingVertical;
    filtersReady = true;
  }
  if (havePrevious && now <= previousTime) {
    resetMotion();
    return;
  }

  if (!havePrevious) {
    havePrevious = true;
    nextGrid = now+PERIOD_US;
    processMotion(vertical, lateral, fastTurn, now);
  } else if (gap > 0) {
    while (now >= nextGrid) {
      float fraction = float(nextGrid-previousTime)/float(gap);
      float sample = previousVertical + fraction*(vertical-previousVertical);
      float side = previousLateral + fraction*(lateral-previousLateral);
      processMotion(sample, side, fraction < 0.5f ? previousFastTurn : fastTurn, nextGrid);
      nextGrid += PERIOD_US;
    }
  }

  previousTime = now;
  previousVertical = vertical;
  previousLateral = lateral;
  previousFastTurn = fastTurn;
}

void pollImu() {
  uint64_t now = clockUs();
  if (!configured) {
    if (now < nextConfigure) return;
    configured = initImu();
    nextConfigure = clockUs()+1000000;
    if (configured) {
      lastFresh = clockUs();
      startCalibration();
      nextRead = lastFresh+PERIOD_US;
    } else {
      Serial.println("# QMI8658 baglantisi bekleniyor.");
    }
    return;
  }
  if (now < nextRead) return;
  nextRead += PERIOD_US;
  if (nextRead <= now) nextRead = now+PERIOD_US;
  if (now-lastFresh > 500000) {
    realignAfterLoss("QMI veri akisi kesildi.");
    configured = false;
    return;
  }
  uint8_t status;
  if (!qmiRead(0x2E, &status, 1)) {
    resetMotion();
    stillCount = 0;
    return;
  }
  if ((status & 0x03) != 0x03) return;
  float a[6];
  bool accelClip = false, gyroClip = false;
  if (!readImu(a, accelClip, gyroClip)) {
    resetMotion();
    stillCount = 0;
    return;
  }
  handleSample(a, accelClip, gyroClip, now);
}

void printDisplay() {
  if (resultPending) {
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
      } else if (command == "TRACE,1" || command == "TRACE,0") {
        traceEnabled = command == "TRACE,1";
        if (traceEnabled) Serial.println("# KAYIT ACIK: SAAT V2.3");
      } else if (command == "VERSION?") {
        Serial.println("#VERSION,SAAT_QMI8658_V2");
      } else if (command == "SESSION") {
        resetMotion();
        acceptedCycles = 0;
        Serial.println(calibrating ? "# Saati yaklasik 1 saniye sabit tut." :
                                     "# HAZIR. Bas-birak yapabilirsin.");
      } else if (command == "r" || command == "R") {
        acceptedCycles = 0;
        haveBias = false;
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
  Serial.println("#BOOT,SAAT_QMI8658");
  imuWire.begin(47, 48);
  imuWire.setClock(100000);
  imuWire.setTimeOut(50);
}

void loop() {
  handleCommands();
  pollImu();
  printDisplay();
  delay(1);
}
