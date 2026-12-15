// TN4 test firmware (based on V3 GPIO5): PWM ramp 500 PWM/s, 100 Hz INA219 logging,
// runtime-configurable overcurrent latch (> duration_ms), STBY status in telemetry.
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
constexpr int MAX_PWM = 160;
constexpr uint32_t COMMAND_MS = 300, GYRO_MS = 10, INA_MS = 10;
constexpr uint32_t GYRO_AGE_MS = 50, INA_AGE_MS = 100;
constexpr int MOTOR_BUS_PRESENT_MV = 5000;

struct Sensors {
  uint32_t gyroAt = 0, inaAt = 0, inaSeq = 0;
  uint8_t mpuStage = 0, id68 = 255, id69 = 255;
  uint16_t biasSamples = 0, inaAddressMask = 0;
  uint8_t inaAck = 255;
  int rawZ = 0;
  bool gyroOK = false, inaOK = false, biasOK = false, inaRangeFault = false;
  float wz = 0;
  int32_t shunt_uV = 0, bus_mV = 0, current_mA = 0;
};

Sensors snapshot();
void publishSensors(const Sensors& data);
bool freshGyro(const Sensors& s, uint32_t now);
bool freshIna(const Sensors& s, uint32_t now);
bool motorPowerReady(const Sensors& s, uint32_t now);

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
  // 32 V range, +/-320 mV shunt, 12-bit shunt + 12-bit bus (~1.06 ms total), single triggered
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
  uint32_t lastG = millis(), lastI = lastG;
  constexpr unsigned BIAS_N = 100;
  unsigned count = 0;
  int32_t sumZ = 0;
  int low[3] = {}, high[3] = {};
  float bias = 0;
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
      count = 0; sumZ = 0; s.biasSamples = 0;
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
            s.gyroAt = millis();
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
                }
              }
            }
            s.biasSamples = count;
            s.wz = GYRO_Z_SIGN * (g[2] - (s.biasOK ? bias : 0)) * GYRO_RAD_PER_LSB;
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
            s.inaSeq++;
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
float ramped[4] = {};
uint32_t lastCommand = 0, lastUs = 0, lastT = 0, lastS = 0, lastInaSeq = 0;
bool valid = false, pwmReady = false, timedOut = true, moving = false;
int stbyState = 0;
long seq = -1;
long ocLimitMa = 0;       // 0 = disabled (except INA range fault)
uint32_t ocTripMs = 200;  // continuous duration before latching OVERCURRENT
bool ocActive = false;
uint32_t ocStartMs = 0, ocElapsedMs = 0;
char rx[80];
size_t used = 0;
bool discard = false;

void setStby(bool high) {
  stbyState = high ? 1 : 0;
  digitalWrite(STBY, high ? HIGH : LOW);
}

void invalidate() { valid = false; }
void latch(Fault f) {
  if (fault == NONE) fault = f;
  invalidate();
  setStby(false);
  for (int i = 0; i < 4; ++i) {
    ramped[i] = 0;
    reported[i] = 0;
    if (outPwm[i] != 0) {
      digitalWrite(IN1[i], LOW);
      digitalWrite(IN2[i], LOW);
      ledcWrite(PWM[i], 255);
      outPwm[i] = 0;
    }
  }
  moving = false;
}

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
    Serial.println("READY,MECANUM_TN4_V3");
    return;
  }
  if (s[0] == 'O' && s[1] == ',') {
    // O,<limit_mA>,<trip_ms> — configure overcurrent limit while stopped & no fault
    long lim = 0, dur = 200;
    const char* p = s + 2;
    if (!parseInt(p, lim, ',') || !parseInt(p, dur, 0)) { invalidate(); return; }
    if (lim < 0 || lim > 3100 || dur < 10 || dur > 5000 || moving || fault != NONE) {
      Serial.println("ERR,OC_CFG");
      return;
    }
    ocLimitMa = lim;
    ocTripMs = uint32_t(dur);
    ocActive = false;
    ocElapsedMs = 0;
    Serial.printf("OC_CFG,%ld,%lu\n", ocLimitMa, (unsigned long)ocTripMs);
    return;
  }
  if (s[0] == 'X' && !s[1]) {
    // Explicit fault reset command (only when not commanding motion)
    if (!moving && (!valid || (target[0] == 0 && target[1] == 0 && target[2] == 0 && target[3] == 0))) {
      fault = NONE;
      ocActive = false;
      ocElapsedMs = 0;
      Serial.println("FAULT_RESET,0");
    }
    return;
  }
  if (s[0] != 'P' || s[1] != ',') { invalidate(); return; }
  long msgSeq, x[4] = {};
  const char* p = s + 2;
  if (!parseInt(p, msgSeq, ',') || msgSeq < 0 || msgSeq > 1000000000L) { invalidate(); return; }
  for (int j = 0; j < 4; ++j) {
    if (!parseInt(p, x[j], j + 1 < 4 ? ',' : 0) || x[j] < -MAX_PWM || x[j] > MAX_PWM) { invalidate(); return; }
  }
  for (int j = 0; j < 4; ++j) target[j] = static_cast<int>(x[j]);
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

void outputMotors(const int (&goal)[4], uint32_t dt, bool enabled) {
  if (!enabled) setStby(false);
  float m = 0;
  for (int i = 0; i < 4; ++i) m = fmaxf(m, fabsf(goal[i] - ramped[i]));
  const float step = 500.0f * fminf(float(dt), 20000.0f) * 1e-6f;
  const float k = m > step ? step / m : 1.0f;
  bool any = false;
  for (int i = 0; i < 4; ++i) {
    ramped[i] = enabled ? ramped[i] + k * (goal[i] - ramped[i]) : 0;
    reported[i] = lroundf(ramped[i]);
    int p = lroundf(ramped[i] * GAIN[i] / 1000.0f);
    if (p * outPwm[i] < 0) p = 0; // zero-crossing protection
    if (p != outPwm[i]) {
      digitalWrite(IN1[i], p > 0 ? HIGH : LOW);
      digitalWrite(IN2[i], p < 0 ? HIGH : LOW);
      ledcWrite(PWM[i], p ? abs(p) : 255);
      outPwm[i] = p;
    }
    any |= p != 0;
  }
  moving = any;
  setStby(enabled && any);
}

void setup() {
  pinMode(STBY, OUTPUT);
  setStby(false);
  Serial.begin(230400);
  esp_log_level_set("i2c.master", ESP_LOG_NONE);
  delay(500);
  if (!Wire.begin(SDA_PIN, SCL_PIN, 100000)) {
    Serial.println("ERROR,I2C_INIT");
    return;
  }
  Wire.setTimeOut(20);
  Wire.beginTransmission(INA);
  const uint8_t setupAck = Wire.endTransmission();
  Serial.printf("D,SETUP,INA_ACK=%u\n", setupAck);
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
  lastT = millis(); lastS = lastT - 75;
  line("?");
  Serial.println("INFO,FW_TN4_V3");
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

  // Overcurrent protection with continuous duration > ocTripMs
  if (s.inaRangeFault) {
    latch(OVERCURRENT);
  } else if (ocLimitMa > 0 && freshIna(s, now) && fault == NONE) {
    if (labs(long(s.current_mA)) >= ocLimitMa) {
      if (!ocActive) {
        ocActive = true;
        ocStartMs = now;
      }
      ocElapsedMs = uint32_t(now - ocStartMs);
      if (ocElapsedMs >= ocTripMs) {
        latch(OVERCURRENT);
      }
    } else {
      ocActive = false;
      ocElapsedMs = 0;
    }
  } else if (fault == NONE) {
    ocActive = false;
    ocElapsedMs = 0;
  }
  if (moving && !motorPowerReady(s, now)) latch(INA_INVALID);

  if (uint32_t(us - lastUs) >= 2000) {
    const uint32_t dt = us - lastUs;
    lastUs = us;
    const bool requested = target[0] || target[1] || target[2] || target[3];
    const bool sensorsOK = motorPowerReady(s, now);
    if (valid && requested && !sensorsOK && fault == NONE) latch(INA_INVALID);
    const bool enabled = (fault == NONE) && valid && requested && sensorsOK;
    int goal[4] = {};
    if (enabled) {
      for (int j = 0; j < 4; ++j) goal[j] = target[j];
    }
    outputMotors(goal, dt, enabled);
    timedOut = !valid || fault != NONE;
  }

  // Emit 100 Hz INA219 packet on every fresh conversion
  if (s.inaSeq != lastInaSeq) {
    lastInaSeq = s.inaSeq;
    char b[120];
    const int n = snprintf(b, sizeof(b), "I,%lu,%ld,%ld,%ld,%d,%d,%lu,%ld,%lu\n",
      (unsigned long)s.inaAt, long(s.shunt_uV), long(s.bus_mV), long(s.current_mA),
      stbyState, int(fault), (unsigned long)ocElapsedMs, ocLimitMa, (unsigned long)ocTripMs);
    emit(b, n, sizeof(b));
  }

  // Emit 20 Hz T packet with INA219 & STBY/fault fields appended
  if (uint32_t(now - lastT) >= 50) {
    lastT = now;
    char b[120];
    const int n = snprintf(b, sizeof(b), "T,%lu,%ld,%d,%d,%d,%d,%d,%ld,%ld,%d,%d\n",
      (unsigned long)now, seq, reported[0], reported[1], reported[2], reported[3],
      int(timedOut), long(s.bus_mV), long(s.current_mA), stbyState, int(fault));
    emit(b, n, sizeof(b));
  }

  // Emit 10 Hz S packet (compatible with V3)
  if (uint32_t(now - lastS) >= 100) {
    lastS = now;
    const int flags = (freshGyro(s, now) ? 1 : 0) | (freshIna(s, now) ? 2 : 0) | 4;
    char b[120];
    const int n = snprintf(b, sizeof(b), "S,%lu,%d,%ld,%ld,%ld,%ld,%d,%d,%d,%d,%d\n",
      (unsigned long)now, flags, lroundf(s.wz * 1000), long(s.shunt_uV), long(s.bus_mV),
      long(s.current_mA), outPwm[0], outPwm[1], outPwm[2], outPwm[3], int(fault));
    emit(b, n, sizeof(b));
  }
}
