// Upgraded V3 firmware (115200 baud, READY,MECANUM_TWIST_V3):
// - Higher Twist limits: vx,vy <= 500 mm/s, wz <= 1200 mrad/s, MAX_PWM=180, TWIST_PWM_MAX=180
// - Responsive feed-forward: SCALE_X=2.10, SCALE_Y=2.60, YAW_SCALE=2.15
// - Stronger PI authority: Kp=1.20, Ki=1.50, 80ms gyro LPF, CORR_MAX=0.45 rad/s (~45 PWM boost)
// - Preserves GPIO5 (FR PWM), GAIN=(1.000, 0.933, 0.960, 0.985), ramp 500 PWM/s, 300ms watchdog
#include <Arduino.h>
#include <Wire.h>
#include <esp_arduino_version.h>
#include <esp_task_wdt.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#if ESP_ARDUINO_VERSION_MAJOR != 3
#error "Use Arduino-ESP32 3.x"
#endif

constexpr int SDA_PIN = 32, SCL_PIN = 33, STBY = 4;
constexpr uint8_t IN1[4] = {21, 18, 13, 16}, IN2[4] = {22, 19, 14, 17};
constexpr uint8_t PWM[4] = {26, 5, 27, 23}; // FR = GPIO5
constexpr int GAIN[4] = {1000, 933, 960, 985};
constexpr uint8_t INA = 0x40;
uint8_t MPU = 0x68;
constexpr float SHUNT_MILLIOHM = 100.0f;
constexpr int GYRO_Z_SIGN = 1;
constexpr float GYRO_RAD_PER_LSB = 0.01745329252f / 131.0f;
constexpr int MAX_PWM = 180, TWIST_PWM_MAX = 180;
constexpr float KP = 1.20f, KI = 1.50f, YAW_SCALE = 2.15f, GYRO_TAU_S = 0.080f;
constexpr float SCALE_X = 2.10f, SCALE_Y = 2.60f;
constexpr uint32_t COMMAND_MS = 300, GYRO_MS = 10, INA_MS = 20;
constexpr uint32_t GYRO_AGE_MS = 50, INA_AGE_MS = 100;
constexpr int MOTOR_BUS_PRESENT_MV = 5000;

struct Sensors {
  uint32_t gyroAt = 0, inaAt = 0;
  uint8_t mpuStage = 0, id68 = 255, id69 = 255;
  uint16_t biasSamples = 0, inaAddressMask = 0;
  uint8_t inaAck = 255;
  int rawZ = 0;
  bool gyroOK = false, inaOK = false, biasOK = false, inaRangeFault = false;
  float wz = 0, wzRaw = 0;
  int32_t shunt_uV = 0, bus_mV = 0, current_mA = 0;
};

Sensors snapshot();
void publishSensors(const Sensors& data);
bool freshGyro(const Sensors& s, uint32_t now);
bool freshIna(const Sensors& s, uint32_t now);
bool motorPowerReady(const Sensors& s, uint32_t now);
void yawTargets(const Sensors& s, int (&goal)[4]);

portMUX_TYPE sensorMux = portMUX_INITIALIZER_UNLOCKED;
Sensors shared;

Sensors snapshot() {
  portENTER_CRITICAL(&sensorMux);
  const Sensors copy = shared;
  portEXIT_CRITICAL(&sensorMux);
  return copy;
}

void publishSensors(const Sensors& data) {
  portENTER_CRITICAL(&sensorMux);
  shared = data;
  portEXIT_CRITICAL(&sensorMux);
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t* data, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n, true) != n) return false;
  for (uint8_t i = 0; i < n; ++i) {
    int b = Wire.read();
    if (b < 0) return false;
    data[i] = static_cast<uint8_t>(b);
  }
  return true;
}

bool writeReg(uint8_t addr, uint8_t reg, const uint8_t* data, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  for (uint8_t i = 0; i < n; ++i) Wire.write(data[i]);
  return Wire.endTransmission() == 0;
}

bool writeMpu(uint8_t reg, uint8_t v) { return writeReg(MPU, reg, &v, 1); }

uint16_t be16(const uint8_t* p) { return (uint16_t(p[0]) << 8) | p[1]; }
int16_t signed16(const uint8_t* p) {
  const uint16_t v = be16(p);
  return static_cast<int16_t>(v < 32768 ? v : int32_t(v) - 65536);
}

bool mpuBegin(Sensors& s) {
  s.mpuStage = 1;
  s.id68 = s.id69 = 255;
  bool found = false;
  for (uint8_t addr : {uint8_t(0x68), uint8_t(0x69)}) {
    uint8_t id = 255;
    const bool answered = readRegs(addr, 0x75, &id, 1);
    if (addr == 0x68) s.id68 = id; else s.id69 = id;
    if (answered) s.mpuStage = 2;
    if (answered && (id == 0x68 || id == 0x70)) { MPU = addr; found = true; break; }
  }
  if (!found) return false;
  s.mpuStage = 3;
  if (!writeMpu(0x6B, 0x01)) return false;
  vTaskDelay(pdMS_TO_TICKS(50));
  if (!(writeMpu(0x6C, 0x00) && writeMpu(0x1A, 0x03)
      && writeMpu(0x19, 0x09) && writeMpu(0x1B, 0x00)
      && writeMpu(0x38, 0x01))) return false;
  uint8_t power = 0, scale = 255;
  if (!readRegs(MPU, 0x6B, &power, 1) || (power & 0x40)
      || !readRegs(MPU, 0x1B, &scale, 1) || (scale & 0x18)) return false;
  s.mpuStage = 4;
  return true;
}

bool triggerIna() {
  const uint8_t cfg[] = {0x39, 0x9B};
  return writeReg(INA, 0x00, cfg, 2);
}

void sensorTask(void*) {
  Sensors s;
  vTaskDelay(pdMS_TO_TICKS(100));
  for (uint8_t address = 0x40; address <= 0x4F; ++address) {
    Wire.beginTransmission(address);
    const uint8_t result = Wire.endTransmission();
    if (result == 0) s.inaAddressMask |= uint16_t(1) << (address - 0x40);
    if (address == INA) s.inaAck = result;
  }
  bool mpuReady = mpuBegin(s);
  uint32_t lastMpuAttempt = millis(), lastInaProbe = 0;
  publishSensors(s);
  bool inaTriggered = triggerIna();
  uint32_t lastG = millis(), lastI = lastG, prevGyroAt = 0;
  constexpr unsigned BIAS_N = 100;
  unsigned count = 0;
  int32_t sumZ = 0;
  int low[3] = {}, high[3] = {};
  float bias = 0;
  float wzFilt = 0;
  for (;;) {
    uint32_t now = millis();
    if (uint32_t(now - lastInaProbe) >= 1000) {
      lastInaProbe = now;
      Wire.beginTransmission(INA);
      s.inaAck = Wire.endTransmission();
      publishSensors(s);
    }
    if ((!mpuReady || (!s.gyroOK && uint32_t(now - s.gyroAt) > 500))
        && uint32_t(now - lastMpuAttempt) >= 1000) {
      s.gyroOK = s.biasOK = false;
      count = 0; sumZ = 0; s.biasSamples = 0; wzFilt = 0;
      mpuReady = mpuBegin(s);
      lastMpuAttempt = millis();
      publishSensors(s);
      now = millis();
    }
    if (mpuReady && uint32_t(now - lastG) >= GYRO_MS) {
      lastG = now;
      uint8_t status = 0, raw[6] = {};
      if (!readRegs(MPU, 0x3A, &status, 1)) {
        s.gyroOK = false;
      } else if (status & 1) {
        if (!readRegs(MPU, 0x43, raw, 6)) {
          s.gyroOK = false;
        } else {
          int g[3] = {signed16(raw), signed16(raw + 2), signed16(raw + 4)};
          s.rawZ = g[2];
          s.gyroOK = abs(g[0]) < 32760 && abs(g[1]) < 32760 && abs(g[2]) < 32760;
          if (s.gyroOK) {
            const uint32_t ts = millis();
            const uint32_t dtMs = prevGyroAt ? uint32_t(ts - prevGyroAt) : GYRO_MS;
            prevGyroAt = ts;
            s.gyroAt = ts;
            if (!s.biasOK) {
              bool stable = true;
              for (int j = 0; j < 3; ++j) {
                if (count == 0 || g[j] < low[j]) low[j] = g[j];
                if (count == 0 || g[j] > high[j]) high[j] = g[j];
                if (abs(g[j]) > 1310 || high[j] - low[j] > 393) stable = false;
              }
              if (!stable) { count = 0; sumZ = 0; }
              else {
                sumZ += g[2];
                if (++count == BIAS_N) {
                  bias = float(sumZ) / BIAS_N;
                  s.biasOK = true;
                  s.mpuStage = 5;
                  wzFilt = 0;
                }
              }
            }
            s.biasSamples = count;
            s.wzRaw = GYRO_Z_SIGN * (g[2] - (s.biasOK ? bias : 0)) * GYRO_RAD_PER_LSB;
            const float dtS = fminf(float(dtMs) * 0.001f, 0.05f);
            const float alpha = dtS / (GYRO_TAU_S + dtS);
            wzFilt = wzFilt + alpha * (s.wzRaw - wzFilt);
            s.wz = wzFilt;
          }
        }
      }
      if (!s.gyroOK && !s.biasOK) { count = 0; sumZ = 0; }
      publishSensors(s);
    }
    now = millis();
    if (uint32_t(now - lastI) >= INA_MS) {
      lastI = now;
      uint8_t bus[2] = {}, shunt[2] = {};
      if (inaTriggered && readRegs(INA, 0x02, bus, 2)) {
        const uint16_t b = be16(bus);
        if (b & 2) {
          if (readRegs(INA, 0x01, shunt, 2)) {
            const int countShunt = signed16(shunt);
            s.shunt_uV = int32_t(countShunt) * 10;
            s.bus_mV = int32_t(b >> 3) * 4;
            s.current_mA = lroundf(s.shunt_uV / SHUNT_MILLIOHM);
            s.inaRangeFault = abs(countShunt) >= 31999 || (b & 1);
            s.inaOK = !s.inaRangeFault;
            s.inaAt = millis();
          } else s.inaOK = false;
          inaTriggered = triggerIna();
        }
      } else {
        s.inaOK = false;
        inaTriggered = triggerIna();
      }
      publishSensors(s);
    }
    vTaskDelay(1);
  }
}

enum Fault { NONE = 0, INA_INVALID = 1, OVERCURRENT = 2, GYRO_INVALID = 3, INIT_FAILED = 4 };
void latch(Fault f);
Fault fault = NONE;
int target[4] = {}, reported[4] = {}, outPwm[4] = {};
float ramped[4] = {}, vRef[3] = {}, yawI = 0;
uint32_t lastCommand = 0, lastUs = 0, lastT = 0, lastS = 0, lastGyroUsed = 0;
bool valid = false, twist = false, pwmReady = false, timedOut = true, moving = false;
long seq = -1;
char rx[80];
size_t used = 0;
bool discard = false;

void invalidate() { valid = false; yawI = 0; }
void latch(Fault f) { if (fault == NONE) fault = f; invalidate(); digitalWrite(STBY, LOW); }

bool parseInt(const char*& p, long& value, char end) {
  if (!(*p == '-' || (*p >= '0' && *p <= '9'))) return false;
  char* e = nullptr;
  errno = 0;
  value = strtol(p, &e, 10);
  if (errno || e == p || *e != end) return false;
  p = e + (end != 0);
  return true;
}

void line(const char* s) {
  if (s[0] == '?' && !s[1]) {
    Serial.println("READY,MECANUM_TWIST_V3");
    return;
  }
  if ((s[0] != 'P' && s[0] != 'V') || s[1] != ',') { invalidate(); return; }
  const bool v = s[0] == 'V';
  const int n = v ? 3 : 4;
  // Expanded V3 wire limits: vx,vy <= 500 mm/s, wz <= 1200 mrad/s
  const long lim[4] = {v ? 500 : MAX_PWM, v ? 500 : MAX_PWM, v ? 1200 : MAX_PWM, MAX_PWM};
  long msgSeq, x[4] = {};
  const char* p = s + 2;
  if (!parseInt(p, msgSeq, ',') || msgSeq < 0 || msgSeq > 1000000000L) { invalidate(); return; }
  bool nonzero = false;
  for (int j = 0; j < n; ++j) {
    if (!parseInt(p, x[j], j + 1 < n ? ',' : 0) || x[j] < -lim[j] || x[j] > lim[j]) { invalidate(); return; }
    nonzero |= x[j] != 0;
  }
  if (!v && nonzero) { invalidate(); return; }
  if (!valid || twist != v || !nonzero) yawI = 0;
  if (v) for (int j = 0; j < 3; ++j) vRef[j] = x[j] * 0.001f;
  else for (int j = 0; j < 4; ++j) target[j] = static_cast<int>(x[j]);
  twist = v;
  seq = msgSeq;
  lastCommand = millis();
  valid = true;
}

bool freshGyro(const Sensors& s, uint32_t now) {
  return s.gyroOK && s.biasOK && uint32_t(now - s.gyroAt) < GYRO_AGE_MS;
}

bool freshIna(const Sensors& s, uint32_t now) {
  return s.inaOK && uint32_t(now - s.inaAt) < INA_AGE_MS;
}

bool motorPowerReady(const Sensors& s, uint32_t now) {
  return freshIna(s, now) && s.bus_mV >= MOTOR_BUS_PRESENT_MV;
}

float clampF(float v, float l) { return fmaxf(-l, fminf(l, v)); }

void mixedPwm(float wz, float (&wheel)[4]) {
  constexpr float K = 9.55f / 0.047f, A = 0.092f + 0.1375f;
  const float x = SCALE_X * vRef[0], y = SCALE_Y * vRef[1], a = A * YAW_SCALE * wz;
  wheel[0] = K * (x - y - a);
  wheel[1] = K * (x + y + a);
  wheel[2] = K * (x + y - a);
  wheel[3] = K * (x - y + a);
}

float largest(const float (&v)[4]) {
  float m = 0;
  for (int i = 0; i < 4; ++i) m = fmaxf(m, fabsf(v[i]));
  return m;
}

void yawTargets(const Sensors& s, int (&goal)[4]) {
  constexpr float CORR_MAX = 0.45f; // up to ~45 PWM torque boost for crisp turning
  const float e = vRef[2] - s.wz;
  const float p = KP * e;
  float wheel[4];
  if (s.gyroAt != lastGyroUsed) {
    const uint32_t dt = s.gyroAt - lastGyroUsed;
    lastGyroUsed = s.gyroAt;
    if (dt > 0 && dt < GYRO_AGE_MS) {
      const float next = clampF(yawI + KI * e * dt * 0.001f, CORR_MAX);
      mixedPwm(vRef[2] + clampF(p + next, CORR_MAX), wheel);
      if (fabsf(p + next) <= CORR_MAX && largest(wheel) <= TWIST_PWM_MAX) yawI = next;
      else if (fabsf(p + next) < fabsf(p + yawI)) yawI = next;
    }
  }
  mixedPwm(vRef[2] + clampF(p + yawI, CORR_MAX), wheel);
  const float scale = fmaxf(1.0f, largest(wheel) / TWIST_PWM_MAX);
  for (int i = 0; i < 4; ++i) goal[i] = lroundf(wheel[i] / scale);
}

void outputMotors(const int (&goal)[4], uint32_t dt, bool enabled) {
  if (!enabled) digitalWrite(STBY, LOW);
  float m = 0;
  for (int i = 0; i < 4; ++i) m = fmaxf(m, fabsf(goal[i] - ramped[i]));
  const float step = 500.0f * fminf(float(dt), 20000.0f) * 1e-6f;
  const float k = m > step ? step / m : 1.0f;
  bool any = false;
  for (int i = 0; i < 4; ++i) {
    ramped[i] = enabled ? ramped[i] + k * (goal[i] - ramped[i]) : 0;
    reported[i] = lroundf(ramped[i]);
    int p = lroundf(ramped[i] * GAIN[i] / 1000.0f);
    if (p * outPwm[i] < 0) p = 0;
    if (p != outPwm[i]) {
      digitalWrite(IN1[i], p > 0 ? HIGH : LOW);
      digitalWrite(IN2[i], p < 0 ? HIGH : LOW);
      ledcWrite(PWM[i], p ? abs(p) : 255);
      outPwm[i] = p;
    }
    any |= p != 0;
  }
  moving = any;
  digitalWrite(STBY, any ? HIGH : LOW);
}

void setup() {
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);
  Serial.begin(115200);
  esp_log_level_set("i2c.master", ESP_LOG_NONE);
  delay(500);
  if (!Wire.begin(SDA_PIN, SCL_PIN, 100000)) {
    Serial.println("ERROR,I2C_INIT");
    return;
  }
  Wire.setTimeOut(20);
  for (int i = 0; i < 4; ++i) {
    pinMode(IN1[i], OUTPUT); pinMode(IN2[i], OUTPUT);
    digitalWrite(IN1[i], LOW); digitalWrite(IN2[i], LOW);
    if (!ledcAttach(PWM[i], 20000, 8)) { latch(INIT_FAILED); Serial.println("ERROR,PWM_INIT"); return; }
    ledcWrite(PWM[i], 255);
  }
  esp_task_wdt_config_t wdt = {500, 0, true};
  if ((esp_task_wdt_reconfigure(&wdt) != ESP_OK && esp_task_wdt_init(&wdt) != ESP_OK)
      || esp_task_wdt_add(NULL) != ESP_OK
      || xTaskCreate(sensorTask, "sensors", 4096, nullptr, 1, nullptr) != pdPASS) {
    latch(INIT_FAILED);
    Serial.println("ERROR,V3_INIT");
    return;
  }
  pwmReady = true;
  lastUs = micros();
  lastT = millis(); lastS = lastT - 25;
  line("?");
  Serial.println("INFO,FW_V3_HIGHCAP_PWM180");
}

void emit(const char* b, int n, size_t capacity) {
  if (n > 0 && size_t(n) < capacity && Serial.availableForWrite() >= n)
    Serial.write(reinterpret_cast<const uint8_t*>(b), n);
}

void loop() {
  if (!pwmReady) { vTaskDelay(1); return; }
  esp_task_wdt_reset();
  for (int i = 0; i < 64 && Serial.available(); ++i) {
    const int c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (used && !discard) { rx[used] = 0; line(rx); }
      used = 0; discard = false;
    } else if (!discard) {
      if (c < 32 || c > 126 || used >= sizeof(rx) - 1) { discard = true; used = 0; invalidate(); }
      else rx[used++] = char(c);
    }
  }
  const Sensors s = snapshot();
  const uint32_t now = millis(), us = micros();
  if (valid && uint32_t(now - lastCommand) >= COMMAND_MS) invalidate();
  if (s.inaRangeFault) latch(OVERCURRENT);
  if (moving && !motorPowerReady(s, now)) latch(INA_INVALID);
  if (moving && twist && !freshGyro(s, now)) latch(GYRO_INVALID);

  if (uint32_t(us - lastUs) >= 2000) {
    const uint32_t dt = us - lastUs;
    lastUs = us;
    const bool requested = twist ? (vRef[0] != 0 || vRef[1] != 0 || vRef[2] != 0)
                                 : (target[0] || target[1] || target[2] || target[3]);
    const bool sensorsOK = motorPowerReady(s, now) && (!twist || freshGyro(s, now));
    if (valid && requested && !sensorsOK && fault == NONE)
      latch(motorPowerReady(s, now) ? GYRO_INVALID : INA_INVALID);
    const bool enabled = (fault == NONE) && valid && requested && sensorsOK;
    int goal[4] = {};
    if (enabled) {
      if (twist) yawTargets(s, goal);
      else for (int j = 0; j < 4; ++j) goal[j] = target[j];
    } else yawI = 0;
    outputMotors(goal, dt, enabled);
    timedOut = !valid || fault != NONE;
  }
  if (uint32_t(now - lastT) >= 50) {
    lastT = now;
    char b[72];
    const int n = snprintf(b, sizeof(b), "T,%lu,%ld,%d,%d,%d,%d,%d\n",
      (unsigned long)now, seq, reported[0], reported[1], reported[2], reported[3], int(timedOut));
    emit(b, n, sizeof(b));
  }
  if (uint32_t(now - lastS) >= 50) {
    lastS = now;
    const int flags = (freshGyro(s, now) ? 1 : 0) | (freshIna(s, now) ? 2 : 0) | 4;
    char b[112];
    const int n = snprintf(b, sizeof(b), "S,%lu,%d,%ld,%ld,%ld,%ld,%d,%d,%d,%d,%d\n",
      (unsigned long)now, flags, lroundf(s.wzRaw * 1000.0f), long(s.shunt_uV), long(s.bus_mV),
      long(s.current_mA), outPwm[0], outPwm[1], outPwm[2], outPwm[3], int(fault));
    emit(b, n, sizeof(b));
  }
}
