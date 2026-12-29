/*
 * SmartDrive v7 - Provisional Driving Score System
 * ESP32 Dev Module + MPU6050 (raw I2C, 0x68) + HC-SR04 + Wi-Fi dashboard
 * Harsh braking waits up to 3 s for a camera verdict from the laptop.
 *
 * Speed and distance values are ESTIMATED body motion from a single IMU.
 * The score is PROVISIONAL (no GPS, wheel speed or OBD-II).
 *
 * Vehicle frame (right-handed): x = forward, y = left, z = up.
 */

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

// ============================================================
//                      USER SETTINGS
// ============================================================
#include "secrets.h"  // Copy secrets.example.h locally before compiling.
static const char* HOST_NAME = "ESP32-DrivingScore";

// ---- VEHICLE PROFILE: edit these values, then upload the sketch ----
// Dates MUST use YYYY-MM-DD. Values are examples, not verified records.
static const char* VEH_REG = "MH20AB1234";
static const char* VEH_MAKE = "Hyundai";
static const char* VEH_MODEL = "Creta";
static const char* VEH_VARIANT = "SX";
static const char* VEH_REGISTERED = "2026-10-10";
static const char* VEH_OWNER = "XYZ";
static const char* INSURER = "Tata AIG General Insurance";
static const char* POLICY_NUMBER = "SAMPLE-POLICY-001";
static const char* POLICY_START = "2026-10-10";
static const char* POLICY_EXPIRY = "2027-10-10";
// NTP requires access to an NTP server; without it, dates are NOT VERIFIED.
static const char* IST_TZ = "IST-5:30";


static const uint8_t MPU_ADDR = 0x68;
static const int PIN_SDA = 21;
static const int PIN_SCL = 22;

// Ultrasonic (HC-SR04). ECHO must go through a voltage divider.
static const int PIN_TRIG = 25;
static const int PIN_ECHO = 26;

// Direction of TRAVEL in chip axes. {1,0,0} = chip +X forward.
static const float MOUNT_FORWARD[3] = { 1.0f, 0.0f, 0.0f };
// Set to -1.0f if LEFT and RIGHT turns are swapped.
static const float YAW_SIGN = 1.0f;

// ---- Acceleration event thresholds (m/s^2) ----
static const float BRAKE_NORMAL_MS2  = 2.8f;
static const float BRAKE_SEVERE_MS2  = 4.5f;
static const float BRAKE_RELEASE_MS2 = 1.0f;
static const float ACCEL_NORMAL_MS2  = 2.5f;
static const float ACCEL_SEVERE_MS2  = 4.0f;
static const float ACCEL_RELEASE_MS2 = 1.0f;

// ---- Sharp turn (episode based, deg/s and deg) ----
static const float TURN_START_DPS     = 35.0f;
static const float TURN_END_DPS       = 15.0f;
static const float TURN_NORMAL_DPS    = 60.0f;
static const float TURN_SEVERE_DPS    = 120.0f;
static const float TURN_MIN_ANGLE_DEG = 30.0f;

// ---- Estimated overspeed (experimental) ----
static const float    OVERSPEED_CMS         = 80.0f;
static const float    OVERSPEED_RELEASE_CMS = 70.0f;
static const uint16_t OVER_CONFIRM_SAMPLES  = 100;   // 1.0 s above threshold

// ---- Stop distance (ultrasonic, measured once per stop) ----
static const float    STOP_MIN_CM        = 5.0f;
static const float    STOP_SEVERE_CM     = 3.0f;
static const float    STOP_ARM_MOVE_S    = 0.3f;
static const uint8_t  US_SAMPLES         = 5;
static const uint8_t  US_MAX_TRIES       = 12;
static const uint32_t US_GAP_US          = 60000;
static const uint32_t US_TIMEOUT_US      = 30000;
static const uint32_t US_MIN_WIDTH_US    = 100;
static const uint32_t US_MAX_WIDTH_US    = 23200;
static const float    US_MAX_CM          = 400.0f;

// ---- Camera verdict window ----
static const uint32_t BRAKE_VERDICT_MS = 3000;

// ---- Nominal penalties (points) ----
static const int PEN_BRAKE_NORMAL = 4;
static const int PEN_BRAKE_SEVERE = 8;
static const int PEN_ACCEL_NORMAL = 3;
static const int PEN_ACCEL_SEVERE = 6;
static const int PEN_TURN_NORMAL  = 5;
static const int PEN_TURN_SEVERE  = 8;
static const int PEN_OVERSPEED    = 3;
static const int PEN_STOP_NORMAL  = 5;
static const int PEN_STOP_SEVERE  = 8;

// ---- Score normalisation ----
static const float DIST_REF_M = 10.0f;
static const float REPEAT_W2  = 0.7f;
static const float REPEAT_W3  = 0.5f;

// ---- Trip segmentation ----
static const float TRIP_END_IDLE_S = 60.0f;

// ---- Timing and filtering ----
static const uint32_t SAMPLE_PERIOD_US = 10000;   // 100 Hz
static const uint16_t CONFIRM_SAMPLES  = 3;
static const float    ACC_LPF_HZ       = 8.0f;
static const float    YAW_LPF_HZ       = 8.0f;

// ---- Calibration ----
static const uint32_t CAL_SAMPLES          = 300;
static const float    CAL_ACC_STD_MAX_G    = 0.05f;
static const float    CAL_GYRO_STD_MAX_DPS = 1.5f;
static const float    GYRO_BIAS_ALPHA      = 0.002f;
static const float    ACC_BIAS_ALPHA       = 0.002f;
static const float    QUIET_ACC_MIN        = 0.08f;
static const float    QUIET_ACC_MAX        = 0.30f;
static const float    QUIET_YAW_MIN        = 2.5f;
static const float    QUIET_YAW_MAX        = 8.0f;

// ---- Attitude (gravity tracking) ----
static const float ATT_GATE_G        = 0.04f;
static const float ATT_GYRO_GATE_DPS = 4.0f;
static const float ATT_CORR_PER_S    = 2.0f;

// ---- Velocity ----
static const float    G_MS2            = 9.80665f;
static const float    ACC_LSB_PER_G    = 8192.0f;
static const float    GYRO_LSB_PER_DPS = 65.5f;
static const float    VEL_DEADBAND_MS2 = 0.05f;
static const float    VEL_LEAK_PER_S   = 0.10f;
static const float    ZUPT_HOLD_S      = 0.6f;
static const float    STOP_CONFIRM_S   = 1.0f;
static const float    MAX_SPEED_MS     = 15.0f;
static const float    DIR_ENTER_MS     = 0.04f;
static const uint16_t DIR_CONFIRM_SAMPLES = 10;
static const float    SPEED_FLOOR_CMS  = 1.5f;

static const float DEG2RAD = 0.0174532925f;
static const float RAD2DEG = 57.2957795f;
static const float PI_F    = 3.14159265f;

// ============================================================
//                 EVENTS, TRIPS AND STATE
// ============================================================
enum EventType : uint8_t {
  EV_BRAKE, EV_ACCEL, EV_TURN_L, EV_TURN_R, EV_OVERSPEED, EV_STOP_DIST, EV_COUNT
};

static const char* EV_NAMES[EV_COUNT] = {
  "HARSH BRAKING",
  "SUDDEN ACCELERATION",
  "SHARP LEFT TURN",
  "SHARP RIGHT TURN",
  "OVERSPEED (ESTIMATED)",
  "STOP DISTANCE TOO CLOSE"
};
static const uint32_t EV_COOLDOWN_MS[EV_COUNT] = { 1500, 1500, 1500, 1500, 3000, 2000 };

struct EvStat {
  uint16_t count;
  uint16_t severe;
  float    penNom;
  float    wPen;
  uint32_t activeMs;
};

struct Trip {
  bool     active;
  uint32_t startMs;
  float    distM;
  float    movingS;
  float    wPen;
  uint16_t events;
  uint16_t severe;
  uint16_t stopChecks;
  EvStat   st[EV_COUNT];
};

struct EventRec {
  uint32_t  tMs;
  float     distM;
  EventType type;
  bool      severe;
  int       pen;
  bool      emergency;
};

static const uint8_t MAX_EVENTS = 20;
static EventRec evLog[MAX_EVENTS];
static uint8_t  evHead  = 0;
static uint8_t  evCount = 0;

static Trip cur;
static Trip lastTrip;
static bool lastValid = false;

static uint16_t evConfirmCnt[EV_COUNT];
static bool     evLatched[EV_COUNT];
static uint32_t evLastMs[EV_COUNT];

struct TurnTrk {
  bool     inEp;
  bool     latched;
  float    angleDeg;
  float    peakDps;
  uint16_t cnt;
};
static TurnTrk trkL = { false, false, 0.0f, 0.0f, 0 };
static TurnTrk trkR = { false, false, 0.0f, 0.0f, 0 };

enum DirCode : uint8_t { DIR_STAT, DIR_FWD, DIR_BACK };
static uint8_t dirState    = DIR_STAT;
static uint8_t dirCandCnt  = 0;
static int8_t  dirCandSign = 0;

// Sensor and calibration
static bool     sensorOnline = false;
static bool     calRunning   = false;
static bool     calDone      = false;
static uint32_t calCount     = 0;
static double   calSumA[3], calSqA[3], calSumG[3], calSqG[3];

// Orientation and bias
static float upVec[3]    = { 0.0f, 0.0f, 1.0f };
static float upCal[3]    = { 0.0f, 0.0f, 1.0f };
static float gBias[3]    = { 0.0f, 0.0f, 0.0f };
static float mountN[3]   = { 1.0f, 0.0f, 0.0f };
static char  mountLbl[8] = "+X";
static float aFwdBias    = 0.0f;
static float aLeftBias   = 0.0f;

// Calibrated thresholds
static float quietAccMs2  = 0.15f;
static float quietYawDps  = 5.0f;
static float noiseAccG    = 0.0f;
static float noiseGyroDps = 0.0f;

// Filters
static float accAlpha = 0.3f;
static float yawAlpha = 0.5f;

// Motion state
static float    aFwdF      = 0.0f;
static float    aLeftF     = 0.0f;
static float    yawF       = 0.0f;
static float    velMs      = 0.0f;
static float    quietS     = 0.0f;
static float    stillS     = 0.0f;
static float    moveRunS   = 0.0f;
static float    speedCms   = 0.0f;
static float    tiltDeg    = 0.0f;
static float    outGyro[3] = { 0.0f, 0.0f, 0.0f };
static bool     vehStopped = false;

// Network
static WebServer server(80);
static bool serverRunning = false;
static char ipStr[16] = "0.0.0.0";

// ============================================================
//                     SMALL HELPERS
// ============================================================
static void fmtUptime(uint32_t ms, char* out, size_t cap) {
  uint32_t s = ms / 1000UL;
  snprintf(out, cap, "%02lu:%02lu:%02lu",
           (unsigned long)(s / 3600UL),
           (unsigned long)((s / 60UL) % 60UL),
           (unsigned long)(s % 60UL));
}

static void addf(char* b, size_t& n, size_t cap, const char* fmt, ...) {
  if (n >= cap) return;
  va_list ap;
  va_start(ap, fmt);
  int w = vsnprintf(b + n, cap - n, fmt, ap);
  va_end(ap);
  if (w > 0) {
    size_t room = cap - n;
    n += ((size_t)w < room) ? (size_t)w : (room - 1);
  }
}

static float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static float vnorm(const float v[3]) {
  return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static void vnormalize(float v[3]) {
  float n = vnorm(v);
  if (n > 1e-6f) { v[0] /= n; v[1] /= n; v[2] /= n; }
}

static float vdot(const float a[3], const float b[3]) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// ============================================================
//                 ULTRASONIC HARDWARE (ISR timing)
// ============================================================
volatile uint32_t echoRiseUs  = 0;
volatile uint32_t echoWidthUs = 0;
volatile bool     echoDone    = false;

void IRAM_ATTR echoISR() {
  uint32_t t = micros();
  if (digitalRead(PIN_ECHO)) {
    echoRiseUs = t;
  } else {
    echoWidthUs = t - echoRiseUs;
    echoDone = true;
  }
}

static void ultrasonicInit() {
  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echoISR, CHANGE);
}

// ============================================================
//                 MPU6050 RAW I2C ACCESS
// ============================================================
static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool mpuRead(uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t got = Wire.requestFrom((uint8_t)MPU_ADDR, len, (bool)true);
  if (got != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

// 0x70 = MPU6500, 0x71 = MPU9250, 0x72 = MPU6050 clone.
static bool mpuIsKnownId(uint8_t who) {
  return who == 0x68 || who == 0x70 || who == 0x71 || who == 0x72;
}

static bool mpuInit() {
  Wire.end();
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(20);

  uint8_t who = 0;
  if (!mpuRead(0x75, &who, 1)) return false;
  if (!mpuIsKnownId(who)) {
    Serial.printf("WHO_AM_I = 0x%02X (unknown chip)\n", (unsigned)who);
    return false;
  }
  Serial.printf("WHO_AM_I = 0x%02X accepted\n", (unsigned)who);

  if (!mpuWrite(0x6B, 0x00)) return false;
  mpuWrite(0x19, 9);
  mpuWrite(0x1A, 3);
  mpuWrite(0x1B, 0x08);
  mpuWrite(0x1C, 0x08);
  return true;
}

// ============================================================
//         CALIBRATION (mean, noise, gravity, gyro bias)
// ============================================================
static void calStart() {
  calRunning = true;
  calDone    = false;
  calCount   = 0;
  for (int i = 0; i < 3; i++) {
    calSumA[i] = 0; calSqA[i] = 0;
    calSumG[i] = 0; calSqG[i] = 0;
  }
}

static void calAddSample(const float aG[3], const float gD[3]) {
  for (int i = 0; i < 3; i++) {
    calSumA[i] += aG[i];
    calSqA[i]  += (double)aG[i] * aG[i];
    calSumG[i] += gD[i];
    calSqG[i]  += (double)gD[i] * gD[i];
  }
  calCount++;
  if (calCount < CAL_SAMPLES) return;

  const double n = (double)CAL_SAMPLES;
  float meanA[3], meanG[3], sdA[3], sdG[3];
  for (int i = 0; i < 3; i++) {
    double mA = calSumA[i] / n;
    double vA = calSqA[i] / n - mA * mA;
    double mG = calSumG[i] / n;
    double vG = calSqG[i] / n - mG * mG;
    meanA[i] = (float)mA;
    meanG[i] = (float)mG;
    sdA[i]   = (float)sqrt(vA > 0.0 ? vA : 0.0);
    sdG[i]   = (float)sqrt(vG > 0.0 ? vG : 0.0);
  }

  float maxSdA = fmaxf(sdA[0], fmaxf(sdA[1], sdA[2]));
  float maxSdG = fmaxf(sdG[0], fmaxf(sdG[1], sdG[2]));

  if (maxSdA > CAL_ACC_STD_MAX_G || maxSdG > CAL_GYRO_STD_MAX_DPS) {
    Serial.printf("Calibration unstable (accel sd %.3f g, gyro sd %.2f dps). Hold still - restarting.\n",
                  maxSdA, maxSdG);
    calStart();
    return;
  }

  float mag = vnorm(meanA);
  if (mag < 0.7f || mag > 1.3f) {
    Serial.println(F("Calibration invalid (gravity out of range). Restarting."));
    calStart();
    return;
  }

  for (int i = 0; i < 3; i++) {
    upVec[i] = meanA[i] / mag;
    upCal[i] = upVec[i];
    gBias[i] = meanG[i];
  }

  noiseAccG    = maxSdA;
  noiseGyroDps = maxSdG;
  quietAccMs2 = clampf(4.0f * maxSdA * G_MS2, QUIET_ACC_MIN, QUIET_ACC_MAX);
  quietYawDps = clampf(4.0f * maxSdG,         QUIET_YAW_MIN, QUIET_YAW_MAX);

  aFwdBias   = 0.0f;
  aLeftBias  = 0.0f;
  calRunning = false;
  calDone    = true;

  Serial.println(F("Calibration complete."));
  Serial.printf("Gravity (chip): x=%.3f y=%.3f z=%.3f g  |g|=%.3f\n", upVec[0], upVec[1], upVec[2], mag);
  Serial.printf("Gyro bias: x=%.2f y=%.2f z=%.2f dps\n", gBias[0], gBias[1], gBias[2]);
  Serial.printf("Noise: accel sd %.4f g, gyro sd %.3f dps\n", noiseAccG, noiseGyroDps);
  Serial.printf("Stationary thresholds: accel %.3f m/s^2, yaw %.2f dps\n", quietAccMs2, quietYawDps);
  if (fabsf(vdot(mountN, upVec)) > 0.85f) {
    Serial.println(F("Warning: forward axis is nearly vertical. Choose a horizontal axis."));
  }
}

// ============================================================
//               ATTITUDE AND VEHICLE FRAME
// ============================================================
static void attitudeUpdate(const float wDps[3], const float aG[3], float dt) {
  float w[3] = { wDps[0] * DEG2RAD, wDps[1] * DEG2RAD, wDps[2] * DEG2RAD };

  float cx = w[1] * upVec[2] - w[2] * upVec[1];
  float cy = w[2] * upVec[0] - w[0] * upVec[2];
  float cz = w[0] * upVec[1] - w[1] * upVec[0];
  upVec[0] -= cx * dt;
  upVec[1] -= cy * dt;
  upVec[2] -= cz * dt;

  float aMag = vnorm(aG);
  float wMag = vnorm(wDps);
  if (aMag > 0.5f && fabsf(aMag - 1.0f) < ATT_GATE_G && wMag < ATT_GYRO_GATE_DPS) {
    float gain = ATT_CORR_PER_S * dt;
    for (int i = 0; i < 3; i++) {
      upVec[i] += gain * (aG[i] / aMag - upVec[i]);
    }
  }
  vnormalize(upVec);
}

static void vehicleAxes(float fwd[3], float left[3]) {
  float d = vdot(mountN, upVec);
  for (int i = 0; i < 3; i++) fwd[i] = mountN[i] - d * upVec[i];
  float n = vnorm(fwd);
  if (n < 0.2f) {
    for (int i = 0; i < 3; i++) fwd[i] = mountN[i];
  } else {
    for (int i = 0; i < 3; i++) fwd[i] /= n;
  }
  left[0] = upVec[1] * fwd[2] - upVec[2] * fwd[1];
  left[1] = upVec[2] * fwd[0] - upVec[0] * fwd[2];
  left[2] = upVec[0] * fwd[1] - upVec[1] * fwd[0];
  vnormalize(left);
}

// ============================================================
//                 SCORE AND TRIP HELPERS
// ============================================================
static float distWeight(const Trip& t) {
  if (t.distM <= DIST_REF_M) return 1.0f;
  return DIST_REF_M / t.distM;
}

static float tripScore(const Trip& t) {
  float s = 100.0f - t.wPen * distWeight(t);
  return clampf(s, 0.0f, 100.0f);
}

static const char* ratingTxt(float s) {
  if (s >= 85.0f) return "GOOD CONTROL";
  if (s >= 60.0f) return "FAIR CONTROL";
  return "POOR CONTROL";
}

static int penaltyFor(EventType ev, bool severe) {
  switch (ev) {
    case EV_BRAKE:      return severe ? PEN_BRAKE_SEVERE : PEN_BRAKE_NORMAL;
    case EV_ACCEL:      return severe ? PEN_ACCEL_SEVERE : PEN_ACCEL_NORMAL;
    case EV_TURN_L:
    case EV_TURN_R:     return severe ? PEN_TURN_SEVERE  : PEN_TURN_NORMAL;
    case EV_OVERSPEED:  return PEN_OVERSPEED;
    case EV_STOP_DIST:  return severe ? PEN_STOP_SEVERE  : PEN_STOP_NORMAL;
    default:            return 0;
  }
}

static float repeatWeight(uint16_t priorCount) {
  if (priorCount == 0) return 1.0f;
  if (priorCount == 1) return REPEAT_W2;
  return REPEAT_W3;
}

static void tripStart(uint32_t nowMs) {
  if (cur.events > 0 || cur.distM > 0.05f) {
    lastTrip = cur;
    lastValid = true;
  }
  memset(&cur, 0, sizeof(cur));
  cur.active  = true;
  cur.startMs = nowMs;
  evCount = 0;
  evHead  = 0;
  Serial.println(F("Trip started."));
}

static void tripEnd() {
  cur.active = false;
  Serial.printf("Trip ended: %.2f m, %u events, score %.0f\n",
                cur.distM, (unsigned)cur.events, tripScore(cur));
}

static void accumActive(EventType ev, bool cond, float dt) {
  if (cond && cur.active) {
    cur.st[ev].activeMs += (uint32_t)(dt * 1000.0f + 0.5f);
  }
}

// ============================================================
//                     EVENT REGISTRATION
// ============================================================
static void registerEvent(EventType ev, bool severe, uint32_t nowMs) {
  EvStat& s = cur.st[ev];
  int pen = penaltyFor(ev, severe);
  float w = repeatWeight(s.count);

  s.count++;
  if (severe) s.severe++;
  s.penNom += (float)pen;
  s.wPen   += pen * w;
  cur.wPen += pen * w;
  cur.events++;
  if (severe) cur.severe++;

  evLog[evHead].tMs       = nowMs;
  evLog[evHead].distM     = cur.distM;
  evLog[evHead].type      = ev;
  evLog[evHead].severe    = severe;
  evLog[evHead].pen       = -pen;
  evLog[evHead].emergency = false;
  evHead = (evHead + 1) % MAX_EVENTS;
  if (evCount < MAX_EVENTS) evCount++;

  Serial.printf("[EVENT] %s%s  -%d pts  at %.2f m  score %.0f\n",
                severe ? "SEVERE " : "", EV_NAMES[ev], pen, cur.distM, tripScore(cur));
}

static bool confirmEvent(EventType ev, bool cond, bool rel, uint16_t need, uint32_t nowMs) {
  if (rel) {
    evLatched[ev] = false;
    evConfirmCnt[ev] = 0;
    return false;
  }
  if (cond) {
    if (evConfirmCnt[ev] < 65535) evConfirmCnt[ev]++;
  } else {
    evConfirmCnt[ev] = 0;
  }
  if (!evLatched[ev] && evConfirmCnt[ev] >= need) {
    evLatched[ev] = true;
    bool cooldownOk = (evLastMs[ev] == 0) || (nowMs - evLastMs[ev] >= EV_COOLDOWN_MS[ev]);
    if (cooldownOk) {
      evLastMs[ev] = nowMs;
      return true;
    }
  }
  return false;
}

static void processTurn(TurnTrk& t, float rate, float dt, EventType ev, uint32_t nowMs) {
  if (!t.inEp) {
    if (rate > TURN_START_DPS) {
      t.inEp = true;
      t.latched = false;
      t.angleDeg = 0.0f;
      t.peakDps = 0.0f;
      t.cnt = 0;
    } else {
      return;
    }
  }

  accumActive(ev, true, dt);
  t.angleDeg += rate * dt;
  if (rate > t.peakDps) t.peakDps = rate;

  if (rate >= TURN_NORMAL_DPS) {
    if (t.cnt < 65535) t.cnt++;
  } else {
    t.cnt = 0;
  }

  if (!t.latched && t.cnt >= CONFIRM_SAMPLES && t.angleDeg >= TURN_MIN_ANGLE_DEG) {
    t.latched = true;
    registerEvent(ev, t.peakDps >= TURN_SEVERE_DPS, nowMs);
  }

  if (rate < TURN_END_DPS) {
    t.inEp = false;
  }
}

// ============================================================
//      CAMERA-ASSISTED BRAKE VERDICT (penalty held for 3 s)
// ============================================================
struct PendBrake {
  bool     active;
  uint32_t id;
  uint32_t tMs;
  uint32_t deadlineMs;
  bool     severe;
};
static PendBrake pendBrake = { false, 0, 0, 0, false };
static uint32_t  brakeSeq  = 0;

static const char* recName(const EventRec& r) {
  return r.emergency ? "EMERGENCY BRAKE - OBJECT AHEAD (NO PENALTY)"
                     : EV_NAMES[r.type];
}

static void logEmergencyBrake(bool severe, uint32_t nowMs) {
  evLog[evHead].tMs       = nowMs;
  evLog[evHead].distM     = cur.distM;
  evLog[evHead].type      = EV_BRAKE;
  evLog[evHead].severe    = severe;
  evLog[evHead].pen       = 0;
  evLog[evHead].emergency = true;
  evHead = (evHead + 1) % MAX_EVENTS;
  if (evCount < MAX_EVENTS) evCount++;
  Serial.println(F("[EVENT] Harsh braking with object ahead (camera). Emergency - no penalty."));
}

static void queueBrake(bool severe, uint32_t nowMs) {
  if (pendBrake.active) return;
  pendBrake.active     = true;
  pendBrake.id         = ++brakeSeq;
  pendBrake.tMs        = nowMs;
  pendBrake.deadlineMs = nowMs + BRAKE_VERDICT_MS;
  pendBrake.severe     = severe;
  Serial.printf("Harsh braking (id %lu) - waiting for camera verdict.\n",
                (unsigned long)pendBrake.id);
}

static void checkBrakeDeadline(uint32_t nowMs) {
  if (!pendBrake.active) return;
  if ((int32_t)(nowMs - pendBrake.deadlineMs) >= 0) {
    pendBrake.active = false;
    Serial.println(F("No camera verdict in time - brake penalty applied."));
    registerEvent(EV_BRAKE, pendBrake.severe, nowMs);
  }
}

// GET /api/verdict?id=N&emg=1  (emergency, no penalty)
// GET /api/verdict?id=N&emg=0  (no object, penalty applied)
static void handleVerdict() {
  uint32_t id  = (uint32_t)server.arg("id").toInt();
  bool     emg = (server.arg("emg") == "1");
  server.sendHeader("Cache-Control", "no-store");

  if (!pendBrake.active || pendBrake.id != id) {
    server.send(409, "application/json", "{\"ok\":0,\"msg\":\"no matching pending brake\"}");
    return;
  }

  pendBrake.active = false;
  uint32_t now = millis();
  if (emg) {
    logEmergencyBrake(pendBrake.severe, now);
  } else {
    Serial.println(F("Camera verdict: no object ahead - brake penalty applied."));
    registerEvent(EV_BRAKE, pendBrake.severe, now);
  }
  server.send(200, "application/json", "{\"ok\":1}");
}

// ============================================================
//      STOP DISTANCE: ONE MEASUREMENT PER STOP (ultrasonic)
// ============================================================
static bool     usArmed      = false;
static bool     usActive     = false;
static uint8_t  usGot        = 0;
static uint8_t  usTries      = 0;
static uint8_t  usPhase      = 0;
static bool     usGap        = false;
static uint32_t usPhaseUs    = 0;
static uint32_t usNextUs     = 0;
static float    usBuf[US_SAMPLES];
static float    distCm       = US_MAX_CM;
static bool     distValid    = false;
static uint32_t distUpdateMs = 0;

static void usStartMeasure() {
  usActive = true;
  usArmed  = false;
  usGot    = 0;
  usTries  = 0;
  usPhase  = 0;
  usGap    = false;
  Serial.println(F("Vehicle at rest - measuring distance ahead."));
}

static void usCancel() {
  usActive = false;
  usGot    = 0;
  usTries  = 0;
  usPhase  = 0;
  usGap    = false;
  Serial.println(F("Movement during measurement - cancelled."));
}

static void usFinish(uint32_t nowMs) {
  for (uint8_t i = 1; i < US_SAMPLES; i++) {
    float v = usBuf[i];
    int j = (int)i - 1;
    while (j >= 0 && usBuf[j] > v) {
      usBuf[j + 1] = usBuf[j];
      j--;
    }
    usBuf[j + 1] = v;
  }
  float med = usBuf[US_SAMPLES / 2];

  usActive     = false;
  usGot        = 0;
  distCm       = clampf(med, 0.0f, US_MAX_CM);
  distValid    = true;
  distUpdateMs = nowMs;

  if (cur.active) {
    cur.stopChecks++;
    if (distCm < STOP_MIN_CM) {
      registerEvent(EV_STOP_DIST, distCm < STOP_SEVERE_CM, nowMs);
    }
  }
  Serial.printf("Stop distance: %.1f cm (%s)\n", distCm,
                distCm < STOP_MIN_CM ? "penalty" : "ok");
}

static void ultrasonicTick(uint32_t nowUs, uint32_t nowMs) {
  if (!usActive) return;

  if (usPhase == 0) {
    if (usGap && (int32_t)(nowUs - usNextUs) < 0) return;
    if (usTries >= US_MAX_TRIES) {
      if (usGot > 0) {
        for (uint8_t i = usGot; i < US_SAMPLES; i++) usBuf[i] = usBuf[usGot - 1];
        usFinish(nowMs);
      } else {
        usCancel();
      }
      return;
    }

    usTries++;
    noInterrupts();
    echoDone = false;
    interrupts();
    digitalWrite(PIN_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);

    usPhase   = 1;
    usPhaseUs = nowUs;
    return;
  }

  bool got = false;
  uint32_t width = 0;
  noInterrupts();
  if (echoDone) {
    width    = echoWidthUs;
    echoDone = false;
    got      = true;
  }
  interrupts();

  bool timedOut = (nowUs - usPhaseUs) >= US_TIMEOUT_US;
  if (!got && !timedOut) return;

  usPhase = 0;
  usGap   = true;
  usNextUs = nowUs + US_GAP_US;

  if (got) {
    if (width < US_MIN_WIDTH_US || width > US_MAX_WIDTH_US) return;
    usBuf[usGot++] = (float)width / 58.0f;
  } else {
    usBuf[usGot++] = US_MAX_CM;
  }

  if (usGot >= US_SAMPLES) {
    usFinish(nowMs);
  }
}

static void resetMotion() {
  velMs = 0; aFwdF = 0; aLeftF = 0; yawF = 0;
  quietS = 0; stillS = 0; moveRunS = 0; speedCms = 0; tiltDeg = 0;
  vehStopped = false;
  dirState = DIR_STAT; dirCandCnt = 0; dirCandSign = 0;
  for (int i = 0; i < 3; i++) outGyro[i] = 0.0f;
  for (int i = 0; i < EV_COUNT; i++) {
    evLatched[i] = false;
    evConfirmCnt[i] = 0;
  }
  trkL.inEp = false; trkR.inEp = false;
  trkL.latched = false; trkR.latched = false;
  usArmed = false;
  if (usActive) usCancel();
  pendBrake.active = false;
}

// ============================================================
//                 MOTION PROCESSING (100 Hz)
// ============================================================
static void processMotion(const float aG[3], const float gRaw[3], float dt, uint32_t nowMs) {
  // 1. Gyro with bias removed
  float w[3] = { gRaw[0] - gBias[0], gRaw[1] - gBias[1], gRaw[2] - gBias[2] };
  for (int i = 0; i < 3; i++) outGyro[i] = w[i];

  // 2. Attitude
  attitudeUpdate(w, aG, dt);
  {
    float c = clampf(vdot(upVec, upCal), -1.0f, 1.0f);
    tiltDeg = acosf(c) * RAD2DEG;
  }

  // 3. Linear acceleration in chip frame
  float lin[3];
  for (int i = 0; i < 3; i++) lin[i] = (aG[i] - upVec[i]) * G_MS2;

  // 4. Vehicle axes and projections
  float fwd[3], left[3];
  vehicleAxes(fwd, left);
  float aFRaw  = vdot(lin, fwd);
  float aLRaw  = vdot(lin, left);
  float yawRaw = YAW_SIGN * vdot(w, upVec);

  // 5. Filter
  aFwdF  += accAlpha * ((aFRaw - aFwdBias) - aFwdF);
  aLeftF += accAlpha * ((aLRaw - aLeftBias) - aLeftF);
  yawF   += yawAlpha * (yawRaw - yawF);

  // 6. Stationary detection
  bool quiet = fabsf(aFwdF) < quietAccMs2 &&
               fabsf(aLeftF) < quietAccMs2 &&
               fabsf(yawF) < quietYawDps;
  quietS = quiet ? (quietS + dt) : 0.0f;
  bool stationary = (quietS >= ZUPT_HOLD_S);

  // 7. Velocity integration, ZUPT and bias learning while still
  if (stationary) {
    velMs = 0.0f;
    aFwdBias  += ACC_BIAS_ALPHA * (aFRaw - aFwdBias);
    aLeftBias += ACC_BIAS_ALPHA * (aLRaw - aLeftBias);
    for (int i = 0; i < 3; i++) gBias[i] += GYRO_BIAS_ALPHA * (gRaw[i] - gBias[i]);
  } else {
    float a = (fabsf(aFwdF) < VEL_DEADBAND_MS2) ? 0.0f : aFwdF;
    velMs += a * dt;
    velMs *= (1.0f - VEL_LEAK_PER_S * dt);
    velMs = clampf(velMs, -MAX_SPEED_MS, MAX_SPEED_MS);
  }

  // 8. Direction with hysteresis
  if (stationary) {
    dirState = DIR_STAT;
    dirCandCnt = 0;
  } else if (fabsf(velMs) >= DIR_ENTER_MS) {
    int8_t sign = (velMs > 0.0f) ? 1 : -1;
    uint8_t want = (sign > 0) ? DIR_FWD : DIR_BACK;
    if (want == dirState) {
      dirCandCnt = 0;
    } else {
      if (sign != dirCandSign) { dirCandSign = sign; dirCandCnt = 0; }
      if (dirCandCnt < 255) dirCandCnt++;
      if (dirCandCnt >= DIR_CONFIRM_SAMPLES) {
        dirState = want;
        dirCandCnt = 0;
      }
    }
  } else {
    dirCandCnt = 0;
  }

  // 9. Speed output
  float spdMs = fabsf(velMs);
  if (dirState == DIR_STAT) {
    speedCms = 0.0f;
  } else {
    speedCms = spdMs * 100.0f;
    if (speedCms < SPEED_FLOOR_CMS) speedCms = 0.0f;
  }

  // 10. Trip segmentation and stop state
  if (stationary) {
    stillS += dt;
  } else {
    stillS = 0.0f;
    if (!cur.active) tripStart(nowMs);
  }
  vehStopped = stationary && (stillS >= STOP_CONFIRM_S);
  if (cur.active && stillS >= TRIP_END_IDLE_S) tripEnd();

  // 11. Distance and moving time
  if (cur.active && dirState != DIR_STAT) {
    cur.distM  += spdMs * dt;
    cur.movingS += dt;
  }

  // 12. Stop-distance trigger
  if (dirState != DIR_STAT) {
    moveRunS += dt;
    if (moveRunS >= STOP_ARM_MOVE_S) usArmed = true;
  } else {
    moveRunS = 0.0f;
  }

  if (vehStopped) {
    if (usArmed && !usActive && cur.active) usStartMeasure();
  } else if (usActive) {
    usCancel();
  }

  // 13. Acceleration and braking events
  const bool moving  = (dirState != DIR_STAT);
  const float aMot   = aFwdF * ((dirState == DIR_BACK) ? -1.0f : 1.0f);
  const float aStart = fabsf(aFwdF);

  bool bCond = moving && (aMot < -BRAKE_NORMAL_MS2);
  accumActive(EV_BRAKE, bCond, dt);
  bool bRel  = !moving || (aMot > -BRAKE_RELEASE_MS2);
  if (confirmEvent(EV_BRAKE, bCond, bRel, CONFIRM_SAMPLES, nowMs)) {
    queueBrake(fabsf(aMot) >= BRAKE_SEVERE_MS2, nowMs);
  }

  bool aCond = moving ? (aMot > ACCEL_NORMAL_MS2) : (aStart > ACCEL_NORMAL_MS2);
  accumActive(EV_ACCEL, aCond, dt);
  bool aRel  = moving ? (aMot < ACCEL_RELEASE_MS2) : (aStart < ACCEL_RELEASE_MS2);
  if (confirmEvent(EV_ACCEL, aCond, aRel, CONFIRM_SAMPLES, nowMs)) {
    float mag = moving ? aMot : aStart;
    registerEvent(EV_ACCEL, mag >= ACCEL_SEVERE_MS2, nowMs);
  }

  // 14. Sharp turns
  processTurn(trkL,  yawF, dt, EV_TURN_L, nowMs);
  processTurn(trkR, -yawF, dt, EV_TURN_R, nowMs);

  // 15. Estimated overspeed
  bool oCond = speedCms > OVERSPEED_CMS;
  accumActive(EV_OVERSPEED, oCond, dt);
  bool oRel  = speedCms < OVERSPEED_RELEASE_CMS;
  if (confirmEvent(EV_OVERSPEED, oCond, oRel, OVER_CONFIRM_SAMPLES, nowMs)) {
    registerEvent(EV_OVERSPEED, false, nowMs);
  }
}

// ============================================================
//                 SENSOR TASK (called at 100 Hz)
// ============================================================
static void sensorTick(uint32_t nowMs, uint32_t nowUs) {
  static uint32_t lastInitMs = 0;
  static uint8_t  failCnt    = 0;
  static uint32_t lastUs     = 0;

  if (!sensorOnline) {
    if (nowMs - lastInitMs >= 2000UL) {
      lastInitMs = nowMs;
      if (mpuInit()) {
        sensorOnline = true;
        failCnt = 0;
        lastUs = 0;
        resetMotion();
        calStart();
        Serial.println(F("MPU6050 reconnected - calibrating, keep sensor still."));
      }
    }
    return;
  }

  uint8_t r[14];
  if (!mpuRead(0x3B, r, 14)) {
    if (++failCnt >= 10) {
      sensorOnline = false;
      calRunning   = false;
      calDone      = false;
      resetMotion();
      Serial.println(F("MPU6050 read error - SENSOR OFFLINE, retrying."));
    }
    return;
  }
  failCnt = 0;

  int16_t rax = (int16_t)((r[0]  << 8) | r[1]);
  int16_t ray = (int16_t)((r[2]  << 8) | r[3]);
  int16_t raz = (int16_t)((r[4]  << 8) | r[5]);
  int16_t rgx = (int16_t)((r[8]  << 8) | r[9]);
  int16_t rgy = (int16_t)((r[10] << 8) | r[11]);
  int16_t rgz = (int16_t)((r[12] << 8) | r[13]);

  float aG[3] = { rax / ACC_LSB_PER_G, ray / ACC_LSB_PER_G, raz / ACC_LSB_PER_G };
  float gD[3] = { rgx / GYRO_LSB_PER_DPS, rgy / GYRO_LSB_PER_DPS, rgz / GYRO_LSB_PER_DPS };

  float dt = (lastUs == 0) ? 0.01f : (nowUs - lastUs) / 1e6f;
  lastUs = nowUs;
  dt = clampf(dt, 0.002f, 0.03f);

  if (calRunning) {
    calAddSample(aG, gD);
    return;
  }
  if (!calDone) return;

  processMotion(aG, gD, dt, nowMs);
}

// ============================================================
//                     JSON API (no String use)
// ============================================================
// Escape configurable text before inserting it into JSON.
static void addJsonString(char* b, size_t& n, size_t cap, const char* v) {
  addf(b,n,cap,"\"");
  for (const unsigned char* p=(const unsigned char*)v; *p; ++p) {
    if (*p=='"' || *p=='\\') addf(b,n,cap,"\\%c",*p);
    else if (*p < 32) addf(b,n,cap," ");
    else addf(b,n,cap,"%c",*p);
  }
  addf(b,n,cap,"\"");
}
static void addJsonField(char* b, size_t& n, size_t cap, const char* key, const char* val, bool comma=true) {
  addf(b,n,cap,"\"%s\":",key); addJsonString(b,n,cap,val);
  if (comma) addf(b,n,cap,",");
}
static bool reliableClock(time_t& now) {
  time(&now);
  return now >= 1760000000; // 2025-10: reject unset ESP32 epoch
}
static void appendProfileJson(char* b, size_t& n, size_t cap) {
  time_t now;
  bool synced = reliableClock(now);
  char date[24] = "";
  if (synced) {
    struct tm tmNow;
    localtime_r(&now, &tmNow);
    strftime(date,sizeof(date),"%Y-%m-%d %H:%M:%S",&tmNow);
  }
  addf(b,n,cap,"\"clock\":{");
  addf(b,n,cap,"\"synced\":%s,",synced?"true":"false");
  addJsonField(b,n,cap,"ist",date,false);
  addf(b,n,cap,"},\"vehicle\":{");
  addJsonField(b,n,cap,"reg",VEH_REG);
  addJsonField(b,n,cap,"make",VEH_MAKE);
  addJsonField(b,n,cap,"model",VEH_MODEL);
  addJsonField(b,n,cap,"variant",VEH_VARIANT);
  addJsonField(b,n,cap,"registered",VEH_REGISTERED);
  addJsonField(b,n,cap,"owner",VEH_OWNER);
  addJsonField(b,n,cap,"insurer",INSURER);
  addJsonField(b,n,cap,"policy",POLICY_NUMBER);
  addJsonField(b,n,cap,"start",POLICY_START);
  addJsonField(b,n,cap,"expiry",POLICY_EXPIRY,false);
  addf(b,n,cap,"},");
}

static size_t buildStatusJson(char* b, size_t cap) {
  size_t n = 0;
  char up[12];
  fmtUptime(millis(), up, sizeof(up));

  float sc  = tripScore(cur);
  int   scI = (int)(sc + 0.5f);
  const char* tripTxt = cur.active ? "ACTIVE" :
                        ((cur.events > 0 || cur.distM > 0.05f) ? "ENDED" : "IDLE");
  const char* calTxt  = calDone ? "CALIBRATED" : (calRunning ? "CALIBRATING" : "PENDING");
  int calPct = calDone ? 100 : (calRunning ? (int)(calCount * 100UL / CAL_SAMPLES) : 0);
  const char* wifiTxt = (WiFi.status() == WL_CONNECTED) ? "CONNECTED" : "RECONNECTING";
  const char* overTxt = evLatched[EV_OVERSPEED] ? "OVERSPEED" :
                        (speedCms > OVERSPEED_CMS ? "CONFIRMING" : "OK");
  const char* vstTxt  = vehStopped ? "STOPPED" : "MOVING";

  const char* usTxt  = usActive ? "MEASURING" : (usArmed ? "WAITING FOR STOP" : "STANDBY");
  const char* dstTxt = !distValid ? "NO DATA" :
                       (distCm >= US_MAX_CM ? "CLEAR" :
                       (distCm < STOP_MIN_CM ? "TOO CLOSE" : "SAFE"));

  char usAt[12] = "--";
  if (distValid) fmtUptime(distUpdateMs, usAt, sizeof(usAt));

  addf(b, n, cap,
       "{\"score\":%d,\"rating\":\"%s\",\"cms\":%.1f,\"osCms\":%.0f,\"over\":\"%s\",",
       scI, ratingTxt(sc), speedCms, OVERSPEED_CMS, overTxt);

  addf(b, n, cap,
       "\"dist\":%.1f,\"dst\":\"%s\",\"usst\":\"%s\",\"usAt\":\"%s\",\"vst\":\"%s\","
       "\"smin\":%.1f,\"ssev\":%.1f,",
       distValid ? distCm : -1.0f, dstTxt, usTxt, usAt, vstTxt,
       STOP_MIN_CM, STOP_SEVERE_CM);

  addf(b, n, cap,
       "\"trip\":{\"st\":\"%s\",\"d\":%.2f,\"t\":%.1f,\"ev\":%u,\"sev\":%u,\"pen\":%.1f,"
       "\"os\":%.1f,\"f\":%.2f,\"chk\":%u},",
       tripTxt, cur.distM, cur.movingS, (unsigned)cur.events, (unsigned)cur.severe,
       cur.wPen, cur.st[EV_OVERSPEED].activeMs / 1000.0f, distWeight(cur),
       (unsigned)cur.stopChecks);

  if (lastValid) {
    addf(b, n, cap,
         "\"last\":{\"score\":%d,\"d\":%.2f,\"ev\":%u,\"sev\":%u},",
         (int)(tripScore(lastTrip) + 0.5f), lastTrip.distM,
         (unsigned)lastTrip.events, (unsigned)lastTrip.severe);
  } else {
    addf(b, n, cap, "\"last\":null,");
  }

  if (pendBrake.active) {
    int32_t rem = (int32_t)(pendBrake.deadlineMs - millis());
    if (rem < 0) rem = 0;
    addf(b, n, cap, "\"pend\":{\"id\":%lu,\"ms\":%ld,\"sev\":%d},",
         (unsigned long)pendBrake.id, (long)rem, pendBrake.severe ? 1 : 0);
  } else {
    addf(b, n, cap, "\"pend\":null,");
  }

  addf(b, n, cap,
       "\"sensor\":\"%s\",\"cal\":\"%s\",\"calPct\":%d,\"nA\":%.4f,\"nG\":%.3f,"
       "\"mount\":\"%s\",\"wifi\":\"%s\",\"ip\":\"%s\",\"uptime\":\"%s\",",
       sensorOnline ? "ONLINE" : "SENSOR OFFLINE", calTxt, calPct,
       noiseAccG, noiseGyroDps, mountLbl, wifiTxt, ipStr, up);

  if (evCount == 0) {
    addf(b, n, cap, "\"latest\":null,");
  } else {
    uint8_t idx = (evHead + MAX_EVENTS - 1) % MAX_EVENTS;
    char t[12];
    fmtUptime(evLog[idx].tMs, t, sizeof(t));
    addf(b, n, cap,
         "\"latest\":{\"t\":\"%s\",\"x\":\"%s\",\"p\":%d,\"sev\":%d,\"d\":%.2f},",
         t, recName(evLog[idx]), evLog[idx].pen,
         evLog[idx].severe ? 1 : 0, evLog[idx].distM);
  }

  addf(b, n, cap, "\"ev\":[");
  for (uint8_t i = 0; i < evCount; i++) {
    uint8_t idx = (evHead + MAX_EVENTS - 1 - i) % MAX_EVENTS;
    char t[12];
    fmtUptime(evLog[idx].tMs, t, sizeof(t));
    addf(b, n, cap, "%s{\"t\":\"%s\",\"x\":\"%s\",\"p\":%d,\"sev\":%d,\"d\":%.2f}",
         i ? "," : "", t, recName(evLog[idx]), evLog[idx].pen,
         evLog[idx].severe ? 1 : 0, evLog[idx].distM);
  }
  addf(b, n, cap, "],");

  appendProfileJson(b, n, cap);
  addf(b, n, cap, "\"an\":[");
  for (int e = 0; e < EV_COUNT; e++) {
    const EvStat& s = cur.st[e];
    float rate10 = (cur.distM >= 0.5f) ? (s.count * 10.0f / cur.distM) : 0.0f;
    addf(b, n, cap,
         "%s{\"k\":\"%s\",\"c\":%u,\"sv\":%u,\"p\":%.1f,\"dur\":%.1f,\"r\":%.2f}",
         e ? "," : "", EV_NAMES[e], (unsigned)s.count, (unsigned)s.severe,
         -s.penNom, s.activeMs / 1000.0f, rate10);
  }
  addf(b, n, cap, "],\"ok\":1}");
  return n;
}

// ============================================================
//                     WEB DASHBOARD (HTML)
// ============================================================
static const char INDEX_HTML[] PROGMEM = R"HTML(

<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#070a0f">
<title>SmartDrive | Automotive Intelligence</title>
<style>
:root{
  --bg:#070a0f;--panel:#101720;--panel2:#151e29;
  --line:#263341;--white:#eef6fc;--muted:#8798aa;
  --cyan:#51dcf5;--lime:#c9fb69;--amber:#ffbf69;
  --red:#ff7185;--green:#5fe0b1;
}
*{box-sizing:border-box}
html{scroll-behavior:smooth}
body{
  margin:0;background:var(--bg);color:var(--white);
  font:14px/1.5 system-ui,-apple-system,Segoe UI,Arial,sans-serif;
  overflow-x:hidden
}
body:before{
  content:"";position:fixed;inset:0;pointer-events:none;
  background:radial-gradient(ellipse at 85% 0%,#12334455,transparent 42%);
  z-index:-1
}
button,select{font:inherit}
button{cursor:pointer}
.shell{max-width:1500px;margin:auto;padding:0 28px 50px}
.topbar{
  height:76px;display:flex;align-items:center;justify-content:space-between;
  border-bottom:1px solid var(--line);gap:15px
}
.brand{display:flex;align-items:center;gap:12px}
.logo{
  width:40px;height:40px;border:1px solid var(--cyan);
  border-radius:12px;display:grid;place-items:center;color:var(--cyan);
  font-size:24px;box-shadow:0 0 25px #51dcf51c
}
.brand strong{font-size:21px;letter-spacing:-.8px}
.brand strong span{color:var(--cyan)}
.brand small{display:block;color:var(--muted);font-size:9px;letter-spacing:2.5px}
.topright{display:flex;gap:10px;align-items:center;flex-wrap:wrap}
.pill{
  display:inline-flex;align-items:center;gap:7px;padding:7px 11px;
  border:1px solid var(--line);border-radius:30px;
  color:var(--muted);font-size:10px;letter-spacing:1px;font-weight:800
}
.dot{width:7px;height:7px;background:var(--cyan);border-radius:50%;box-shadow:0 0 10px var(--cyan)}
.ok{color:var(--green)!important}
.warn{color:var(--amber)!important}
.bad{color:var(--red)!important}
.heading{margin:31px 0 15px;display:flex;justify-content:space-between;align-items:end;gap:10px}
.eyebrow{color:var(--cyan);font-size:10px;letter-spacing:3px;font-weight:800;text-transform:uppercase}
h1,h2,h3,p{margin:0}
h1{font-size:clamp(27px,3vw,42px);letter-spacing:-1.8px;font-weight:750}
h2{font-size:20px;letter-spacing:-.5px}
h3{font-size:15px}
.sub{color:var(--muted);font-size:12px;margin-top:5px}
.card{
  border:1px solid var(--line);border-radius:19px;
  background:linear-gradient(145deg,#141c26,#0d131b);
  padding:22px;min-width:0;position:relative;overflow:hidden
}
.card:before{
  content:"";position:absolute;left:0;right:0;top:0;height:1px;
  background:linear-gradient(90deg,transparent,#51dcf54a,transparent)
}
.vehicle{
  display:grid;grid-template-columns:1.1fr 1fr .9fr;gap:15px
}
.vehicleMain{
  background:linear-gradient(125deg,#182632,#0c131c);
  min-height:240px;display:flex;flex-direction:column;justify-content:space-between
}
.reg{
  font-size:clamp(27px,3vw,42px);font-weight:800;letter-spacing:1px;
  margin:8px 0;color:white
}
.model{font-size:19px;font-weight:700}
.vehicleTag{
  display:inline-block;color:var(--lime);font-size:10px;
  letter-spacing:2px;font-weight:800
}
.vehicleMark{
  position:absolute;right:-10px;bottom:-35px;font-size:155px;
  font-weight:900;color:#ffffff05;letter-spacing:-15px;pointer-events:none
}
.details{display:grid;grid-template-columns:1fr 1fr;gap:16px;margin-top:17px}
.detail small{display:block;color:var(--muted);font-size:10px;letter-spacing:.7px}
.detail strong{display:block;font-size:13px;margin-top:4px;overflow-wrap:anywhere}
.insuranceStatus{margin:14px 0 18px;font-size:22px;font-weight:800;letter-spacing:-.6px}
.rule{height:1px;background:var(--line);margin:15px 0}
.insrow{display:flex;justify-content:space-between;gap:12px;margin:11px 0;font-size:12px}
.insrow span{color:var(--muted)}
.insrow strong{text-align:right;overflow-wrap:anywhere}
.stage{
  margin-top:16px;min-height:340px;position:relative;overflow:hidden;
  border-radius:21px;border:1px solid #2a3b47;
  background:radial-gradient(ellipse at 50% 5%,#173847,#0a1119 65%);
}
.stageTop{
  position:absolute;top:23px;left:28px;right:28px;z-index:4;
  display:flex;justify-content:space-between;gap:12px;align-items:center
}
.stageTitle{font-size:10px;letter-spacing:3px;color:var(--cyan);font-weight:800}
.stageBottom{
  position:absolute;bottom:18px;left:25px;right:25px;z-index:4;
  display:flex;justify-content:space-between;gap:12px;color:#b3c5d2;
  font-size:10px;letter-spacing:1.5px
}
.horizon{
  position:absolute;top:41%;left:0;right:0;height:1px;
  background:linear-gradient(90deg,transparent,#5dd9f55c,transparent);
  box-shadow:0 0 35px #4cc9e7
}
.city{
  position:absolute;top:18%;left:0;width:100%;height:26%;opacity:.38;
  background:repeating-linear-gradient(90deg,transparent 0 36px,#183444 37px 54px,transparent 55px 90px);
  clip-path:polygon(0 75%,8% 75%,8% 30%,13% 30%,13% 65%,22% 65%,22% 15%,28% 15%,28% 72%,40% 72%,40% 36%,49% 36%,49% 70%,61% 70%,61% 5%,68% 5%,68% 70%,80% 70%,80% 30%,86% 30%,86% 75%,100% 75%,100% 100%,0 100%)
}
.road{
  position:absolute;top:43%;left:-50%;width:200%;height:125%;
  background:linear-gradient(180deg,#26313a,#080d12 72%);
  clip-path:polygon(42% 0,58% 0,100% 100%,0 100%);
  overflow:hidden
}
.road:after{
  content:"";position:absolute;inset:0;
  background:linear-gradient(90deg,transparent 49.9%,#c8f6ff26 50%,transparent 50.1%)
}
.lane{
  position:absolute;top:0;height:100%;width:3px;
  background:repeating-linear-gradient(to bottom,#d1f8ff 0 26px,transparent 26px 105px);
  transform-origin:top;
  animation:roadMove 1.1s linear infinite
}
.lane.left{left:43%;transform:skewX(-17deg)}
.lane.right{left:57%;transform:skewX(17deg)}
@keyframes roadMove{to{background-position:0 105px}}
.car{
  position:absolute;left:50%;top:61%;width:105px;height:155px;
  transform:translate(-50%,-35%);z-index:3;
  animation:floatCar 2.8s ease-in-out infinite
}
@keyframes floatCar{50%{transform:translate(-50%,-37%)}}
.carBody{
  position:absolute;inset:0;border-radius:34px 34px 24px 24px;
  background:linear-gradient(90deg,#111e29,#4a6a7b 23%,#233b4b 50%,#4a6a7b 77%,#111e29);
  border:2px solid #6e9caf;box-shadow:0 20px 50px #000,0 0 45px #51dcf51a
}
.windshield{
  position:absolute;left:15%;right:15%;top:25%;height:26%;
  background:linear-gradient(160deg,#09141d,#3e7188);
  border-radius:15px 15px 6px 6px;border:1px solid #7cabb6
}
.rearWindow{
  position:absolute;left:19%;right:19%;bottom:16%;height:16%;
  background:#102735;border-radius:5px 5px 12px 12px
}
.tail{position:absolute;bottom:10px;width:27px;height:7px;background:#ff536d;box-shadow:0 0 22px #ff536d}
.tail.l{left:6px}.tail.r{right:6px}
.wheel{position:absolute;width:12px;height:36px;background:#030608;border-radius:5px;z-index:-1}
.wheel.w1{left:-8px;top:25px}.wheel.w2{right:-8px;top:25px}
.wheel.w3{left:-8px;bottom:22px}.wheel.w4{right:-8px;bottom:22px}
.stageGlow{
  position:absolute;left:50%;bottom:2%;width:260px;height:80px;
  transform:translateX(-50%);background:#3acfe51c;filter:blur(30px)
}
.dashboard{display:grid;grid-template-columns:1.15fr 1fr 1fr;gap:15px;margin-top:16px}
.scorePanel{grid-row:span 2}
.cardLabel{font-size:10px;letter-spacing:2px;color:var(--muted);font-weight:800;text-transform:uppercase}
.gauge{
  width:210px;height:210px;margin:25px auto 17px;
  border-radius:50%;display:grid;place-items:center;
  background:conic-gradient(var(--lime) 360deg,#263441 0);
  transition:background .5s;position:relative
}
.gauge:before{
  content:"";position:absolute;inset:12px;border-radius:50%;
  background:#101720;border:1px solid #2c3c49
}
.gaugeInside{z-index:1;text-align:center}
.scoreNum{font-size:72px;line-height:1;font-weight:800;letter-spacing:-5px}
.scoreOut{font-size:11px;color:var(--muted);letter-spacing:2px}
.rating{text-align:center;font-size:12px;letter-spacing:2px;color:var(--lime);font-weight:800}
.scoreFoot{display:flex;justify-content:space-between;margin-top:26px;border-top:1px solid var(--line);padding-top:17px}
.scoreFoot small{display:block;color:var(--muted);font-size:10px}
.scoreFoot strong{font-size:20px}
.bigMetric{font-size:clamp(35px,4vw,56px);font-weight:800;letter-spacing:-2px;margin-top:12px}
.metricUnit{font-size:13px;color:var(--muted);letter-spacing:0;font-weight:500}
.metricFoot{margin-top:12px;color:var(--muted);font-size:11px}
.metricFoot strong{color:var(--white)}
select{
  background:#17242f;color:var(--cyan);border:1px solid #334553;
  padding:5px 8px;border-radius:7px;outline:none
}
.miniTrack{height:4px;background:#263543;border-radius:8px;margin-top:19px;overflow:hidden}
.miniTrack span{display:block;height:100%;background:var(--cyan);width:0%;transition:width .5s}
.twoCol{display:grid;grid-template-columns:1fr 1fr;gap:15px;margin-top:16px}
.sectionTitle{display:flex;justify-content:space-between;align-items:center;margin-bottom:19px;gap:10px}
.behaviorGrid{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}
.behavior{
  background:#101c27;border:1px solid #253644;border-radius:13px;
  padding:15px;transition:transform .2s,border-color .2s
}
.behavior:hover{transform:translateY(-3px);border-color:#51dcf57a}
.behaviorName{color:#b4c6d3;font-size:11px}
.behaviorCount{font-size:29px;font-weight:800;margin-top:7px}
.behaviorMeta{font-size:10px;color:var(--muted);margin-top:5px}
.liveRows{display:grid;grid-template-columns:1fr 1fr;gap:12px}
.liveItem{padding:13px;background:#101c27;border:1px solid #243543;border-radius:12px}
.liveItem small{display:block;color:var(--muted);font-size:10px}
.liveItem strong{display:block;margin-top:5px;font-size:13px;overflow-wrap:anywhere}
.camera{
  display:flex;align-items:center;gap:16px;
  padding:18px;background:#10212a;border:1px solid #294653;border-radius:14px
}
.cameraIcon{
  width:52px;height:52px;border-radius:14px;display:grid;place-items:center;
  background:#173644;color:var(--cyan);font-size:26px;flex-shrink:0
}
.camera h3{margin-bottom:4px}
.camera p{font-size:11px;color:var(--muted)}
.tableWrap{overflow-x:auto}
table{border-collapse:collapse;width:100%;font-size:11px;white-space:nowrap}
th{text-align:left;color:var(--muted);font-size:10px;letter-spacing:1px;font-weight:700}
th,td{padding:13px 10px;border-bottom:1px solid #24313c}
td{color:#c9d7e2}
th:first-child,td:first-child{padding-left:0}
.empty{text-align:center;color:var(--muted);padding:25px}
.footer{
  text-align:center;color:#607385;font-size:10px;letter-spacing:2px;
  padding:35px 0 5px
}
.pulse{animation:pulse 1.7s ease-in-out infinite}
@keyframes pulse{50%{opacity:.35}}
.reveal{animation:appear .65s ease both}
@keyframes appear{from{opacity:0;transform:translateY(15px)}to{opacity:1;transform:translateY(0)}}
@media(max-width:1050px){
  .vehicle{grid-template-columns:1fr 1fr}
  .vehicleMain{grid-column:1/-1}
  .dashboard{grid-template-columns:1fr 1fr}
  .scorePanel{grid-row:auto;grid-column:1/-1}
  .twoCol{grid-template-columns:1fr}
}
@media(max-width:650px){
  .shell{padding:0 13px 30px}
  .topbar{height:auto;min-height:75px;flex-wrap:wrap;padding:13px 0}
  .topright{gap:5px}
  .pill{font-size:9px;padding:6px 8px}
  .vehicle,.dashboard{grid-template-columns:1fr}
  .vehicleMain,.scorePanel{grid-column:auto}
  .heading{margin-top:24px}
  .stage{min-height:300px}
  .behaviorGrid{grid-template-columns:1fr 1fr}
  .card{padding:17px}
  .reg{font-size:32px}
  .stageTop{left:15px;right:15px}
  .stageBottom{left:15px;right:15px}
}
@media(prefers-reduced-motion:reduce){
  *,*:before,*:after{animation-duration:.01ms!important;transition-duration:.01ms!important}
}
</style>
</head>
<body>
<div class="shell">

<header class="topbar">
  <div class="brand">
    <div class="logo">&#9889;</div>
    <div>
      <strong>SMART<span>DRIVE</span></strong>
      <small>VEHICLE INTELLIGENCE SYSTEM</small>
    </div>
  </div>
  <div class="topright">
    <span class="pill" id="clockStatus">TIME UNVERIFIED</span>
    <span class="pill"><span class="dot pulse"></span><span id="connection">CONNECTING</span></span>
  </div>
</header>

<main>
<div class="heading reveal">
  <div>
    <div class="eyebrow">01 / My Garage</div>
    <h1>Vehicle Overview<span style="color:var(--cyan)">.</span></h1>
    <p class="sub">Your vehicle identity, ownership and insurance at a glance.</p>
  </div>
  <span class="pill">REGISTERED VEHICLE</span>
</div>

<section class="vehicle reveal">
  <article class="card vehicleMain">
    <div>
      <span class="vehicleTag">PRIMARY VEHICLE</span>
      <div class="reg" id="reg">--</div>
      <div class="model" id="vehicleName">--</div>
      <p class="sub" id="vehicleVariant">--</p>
    </div>
    <div>
      <div class="rule"></div>
      <div class="details">
        <div class="detail"><small>REGISTERED OWNER</small><strong id="owner">--</strong></div>
        <div class="detail"><small>REGISTRATION DATE</small><strong id="registered">--</strong></div>
      </div>
    </div>
    <div class="vehicleMark">SD</div>
  </article>

  <article class="card">
    <div class="cardLabel">Vehicle Information</div>
    <div class="details">
      <div class="detail"><small>MANUFACTURER</small><strong id="make">--</strong></div>
      <div class="detail"><small>MODEL</small><strong id="model">--</strong></div>
      <div class="detail"><small>VARIANT</small><strong id="variant">--</strong></div>
      <div class="detail"><small>VEHICLE AGE</small><strong id="age">--</strong></div>
      <div class="detail"><small>REGISTRATION</small><strong id="regSmall">--</strong></div>
      <div class="detail"><small>TIME SOURCE</small><strong id="timeSource">--</strong></div>
    </div>
    <div class="rule"></div>
    <div class="sub">Vehicle details are configured in your ESP32 firmware.</div>
  </article>

  <article class="card">
    <div class="cardLabel">Insurance Protection</div>
    <div class="insuranceStatus" id="insStatus">DATE NOT VERIFIED</div>
    <div class="insrow"><span>Insurance company</span><strong id="insurer">--</strong></div>
    <div class="insrow"><span>Policy number</span><strong id="policy">--</strong></div>
    <div class="insrow"><span>Policy start</span><strong id="insStart">--</strong></div>
    <div class="insrow"><span>Policy expiry</span><strong id="insExpiry">--</strong></div>
    <div class="rule"></div>
    <div class="sub" id="insRemaining">Awaiting verified date</div>
  </article>
</section>

<section class="stage reveal" aria-label="Animated vehicle highway visualization">
  <div class="stageTop">
    <div>
      <div class="stageTitle">SMARTDRIVE / MOTION VISUALIZATION</div>
      <p class="sub">Automotive telemetry experience</p>
    </div>
    <span class="pill" id="roadState">STANDBY</span>
  </div>
  <div class="city"></div>
  <div class="horizon"></div>
  <div class="road">
    <div class="lane left"></div>
    <div class="lane right"></div>
  </div>
  <div class="stageGlow"></div>
  <div class="car">
    <div class="wheel w1"></div><div class="wheel w2"></div>
    <div class="wheel w3"></div><div class="wheel w4"></div>
    <div class="carBody">
      <div class="windshield"></div>
      <div class="rearWindow"></div>
      <div class="tail l"></div><div class="tail r"></div>
    </div>
  </div>
  <div class="stageBottom">
    <span>LIVE SENSOR TELEMETRY</span>
    <span id="roadSpeed">0.0 cm/s EST.</span>
  </div>
</section>

<div class="heading">
  <div>
    <div class="eyebrow">02 / Driving Intelligence</div>
    <h1>Command Center<span style="color:var(--cyan)">.</span></h1>
    <p class="sub">Real-time driving score and vehicle motion analytics.</p>
  </div>
  <span class="pill" id="tripStatus">IDLE</span>
</div>

<section class="dashboard">
  <article class="card scorePanel">
    <div class="cardLabel">Provisional Driving Score</div>
    <div class="gauge" id="gauge">
      <div class="gaugeInside">
        <div class="scoreNum" id="score">100</div>
        <div class="scoreOut">OUT OF 100</div>
      </div>
    </div>
    <div class="rating" id="rating">AWAITING DATA</div>
    <div class="scoreFoot">
      <div><small>TOTAL PENALTY</small><strong id="penalty">0.0</strong></div>
      <div style="text-align:right"><small>TRIP EVENTS</small><strong id="eventCount">0</strong></div>
    </div>
  </article>

  <article class="card">
    <div class="cardLabel">Estimated Speed</div>
    <div class="bigMetric"><span id="speed">0.0</span> <span class="metricUnit" id="speedUnit">cm/s</span></div>
    <div class="metricFoot">Unit <select id="unit">
      <option value="cms">cm/s</option>
      <option value="ms">m/s</option>
      <option value="kmh">km/h</option>
    </select></div>
    <div class="miniTrack"><span id="speedBar"></span></div>
    <div class="metricFoot">Experimental overspeed threshold: <strong id="speedLimit">--</strong></div>
  </article>

  <article class="card">
    <div class="cardLabel">Estimated Trip Distance</div>
    <div class="bigMetric"><span id="tripDistance">0.00</span> <span class="metricUnit">m</span></div>
    <div class="metricFoot">Moving time: <strong id="movingTime">--</strong></div>
    <div class="miniTrack"><span id="distanceBar"></span></div>
    <div class="metricFoot">Trip state: <strong id="tripState">--</strong></div>
  </article>

  <article class="card">
    <div class="cardLabel">Ultrasonic Stop Distance</div>
    <div class="bigMetric"><span id="stopDistance">--</span> <span class="metricUnit">cm</span></div>
    <div class="metricFoot">Assessment: <strong id="distanceState">--</strong></div>
    <div class="miniTrack"><span id="stopBar"></span></div>
    <div class="metricFoot">Sensor: <strong id="ultrasonic">--</strong></div>
  </article>

  <article class="card">
    <div class="cardLabel">Driving Activity</div>
    <div class="bigMetric"><span id="severeCount">0</span> <span class="metricUnit">severe events</span></div>
    <div class="metricFoot">Stop checks: <strong id="stopChecks">0</strong></div>
    <div class="metricFoot">Overspeed duration: <strong id="overDuration">0 s</strong></div>
    <div class="metricFoot">Current state: <strong id="vehicleState">--</strong></div>
  </article>
</section>

<div class="heading">
  <div>
    <div class="eyebrow">03 / Behaviour Analysis</div>
    <h1>Driving Behaviour<span style="color:var(--lime)">.</span></h1>
  </div>
  <span class="pill ok">ACTIVE MODULE</span>
</div>

<section class="twoCol">
  <article class="card">
    <div class="sectionTitle">
      <h2>Event Monitoring</h2>
      <span class="pill">REAL SENSOR DATA</span>
    </div>
    <div class="behaviorGrid" id="behaviorGrid">
      <div class="empty">Waiting for sensor data...</div>
    </div>
    <p class="sub" style="margin-top:16px">Counts and penalties are calculated by the ESP32 firmware.</p>
  </article>

  <article class="card">
    <div class="sectionTitle"><h2>System Diagnostics</h2><span class="pill">ESP32</span></div>
    <div class="liveRows">
      <div class="liveItem"><small>MPU6050</small><strong id="sensor">--</strong></div>
      <div class="liveItem"><small>CALIBRATION</small><strong id="cal">--</strong></div>
      <div class="liveItem"><small>WI-FI</small><strong id="wifi">--</strong></div>
      <div class="liveItem"><small>UPTIME</small><strong id="uptime">--</strong></div>
      <div class="liveItem"><small>IMU MOUNT</small><strong id="mount">--</strong></div>
      <div class="liveItem"><small>OVERSPEED STATE</small><strong id="over">--</strong></div>
      <div class="liveItem"><small>NOISE ACC / GYRO</small><strong id="noise">--</strong></div>
      <div class="liveItem"><small>LAST STOP CHECK</small><strong id="usAt">--</strong></div>
    </div>
  </article>
</section>

<div class="heading">
  <div>
    <div class="eyebrow">04 / Safety Verification</div>
    <h1>Camera Brake Verification<span style="color:var(--cyan)">.</span></h1>
  </div>
</div>

<section class="card">
  <div class="camera">
    <div class="cameraIcon">&#9678;</div>
    <div style="flex:1">
      <h3 id="cameraStatus">NO PENDING CHECK</h3>
      <p id="cameraInfo">Waiting for a harsh-braking event.</p>
    </div>
    <span class="pill" id="cameraTimer">--</span>
  </div>
  <p class="sub" style="margin-top:13px">Camera detection runs separately on the laptop. This dashboard only displays ESP32-confirmed results.</p>
</section>

<div class="heading">
  <div>
    <div class="eyebrow">05 / Analytics</div>
    <h1>Trip & Event History<span style="color:var(--cyan)">.</span></h1>
  </div>
</div>

<section class="twoCol">
  <article class="card">
    <div class="sectionTitle"><h2>Event History</h2><span class="pill">LATEST FIRST</span></div>
    <div class="tableWrap">
      <table>
        <thead><tr><th>EVENT</th><th>UPTIME</th><th>SEVERITY</th><th>PENALTY</th><th>DISTANCE</th></tr></thead>
        <tbody id="history"><tr><td colspan="5" class="empty">No events recorded</td></tr></tbody>
      </table>
    </div>
  </article>
  <article class="card">
    <div class="sectionTitle"><h2>Trip Summary</h2><span class="pill">CURRENT SESSION</span></div>
    <div class="liveRows">
      <div class="liveItem"><small>TOTAL EVENTS</small><strong id="summaryEvents">0</strong></div>
      <div class="liveItem"><small>SEVERE EVENTS</small><strong id="summarySevere">0</strong></div>
      <div class="liveItem"><small>PENALTY POINTS</small><strong id="summaryPenalty">0</strong></div>
      <div class="liveItem"><small>PREVIOUS TRIP SCORE</small><strong id="previousScore">--</strong></div>
      <div class="liveItem"><small>PREVIOUS TRIP DISTANCE</small><strong id="previousDistance">--</strong></div>
      <div class="liveItem"><small>TIME SYNC</small><strong id="ist">--</strong></div>
    </div>
  </article>
</section>

<section class="card" style="margin-top:15px">
  <div class="sectionTitle"><h2>Detailed Behaviour Analytics</h2><span class="pill">EVENT-WISE</span></div>
  <div class="tableWrap">
    <table>
      <thead><tr><th>PARAMETER</th><th>COUNT</th><th>SEVERE</th><th>PENALTY</th><th>DURATION</th><th>RATE / 10 M</th></tr></thead>
      <tbody id="analytics"></tbody>
    </table>
  </div>
</section>

</main>
<footer class="footer">SMARTDRIVE V7 &nbsp; / &nbsp; PROVISIONAL DRIVING INTELLIGENCE &nbsp; / &nbsp; ESP32</footer>
</div>

<script>
const $=id=>document.getElementById(id);
let data=null;
const units={
  cms:{factor:1,dec:1,label:"cm/s"},
  ms:{factor:.01,dec:2,label:"m/s"},
  kmh:{factor:.036,dec:2,label:"km/h"}
};
const safe=(v,f="--")=>v===null||v===undefined?f:String(v);
function put(id,value){let e=$(id);if(e)e.textContent=safe(value)}
function fixed(v,n=1){return Number(v||0).toFixed(n)}
function duration(v){
  let s=Math.max(0,Math.floor(Number(v)||0));
  return Math.floor(s/60)+"m "+String(s%60).padStart(2,"0")+"s";
}
function parseDate(s){
  if(!/^\d{4}-\d{2}-\d{2}$/.test(s||""))return null;
  let a=s.split("-").map(Number);
  let t=new Date(Date.UTC(a[0],a[1]-1,a[2]));
  if(t.getUTCFullYear()!==a[0]||t.getUTCMonth()!==a[1]-1||t.getUTCDate()!==a[2])return null;
  return a;
}
function dayDiff(a,b){
  return Math.round((Date.UTC(a[0],a[1]-1,a[2])-Date.UTC(b[0],b[1]-1,b[2]))/86400000);
}
function vehicleAge(start,today){
  if(!start||!today)return "DATE NOT VERIFIED";
  if(dayDiff(today,start)<0)return "FUTURE DATE";
  let y=today[0]-start[0],m=today[1]-start[1],d=today[2]-start[2];
  if(d<0){m--;d+=new Date(Date.UTC(today[0],today[1]-1,0)).getUTCDate()}
  if(m<0){y--;m+=12}
  return [y?y+"y":"",m?m+"m":"",d?d+"d":""].filter(Boolean).join(" ")||"0 days";
}
function insurance(v,c){
  let st=parseDate(v.start),ex=parseDate(v.expiry);
  let now=c.synced?parseDate(c.ist.slice(0,10)):null;
  if(!now||!st||!ex||dayDiff(ex,st)<0)return ["DATE NOT VERIFIED","warn","Date unavailable or invalid"];
  let left=dayDiff(ex,now);
  if(dayDiff(now,st)<0)return ["NOT YET ACTIVE","warn","Policy starts in "+(-dayDiff(now,st))+" days"];
  if(left<0)return ["EXPIRED","bad","Expired "+(-left)+" days ago"];
  if(left<=30)return ["EXPIRING SOON","warn",left+" days remaining"];
  return ["ACTIVE","ok",left+" days remaining"];
}
function setStatus(id,label,cls){
  let e=$(id);e.textContent=label;
  e.classList.remove("ok","warn","bad");
  if(cls)e.classList.add(cls);
}
function renderVehicle(d){
  let v=d.vehicle||{},c=d.clock||{};
  put("reg",v.reg);put("regSmall",v.reg);
  put("vehicleName",safe(v.make)+" "+safe(v.model));
  put("vehicleVariant",v.variant);
  put("make",v.make);put("model",v.model);put("variant",v.variant);
  put("owner",v.owner);put("registered",v.registered);
  put("age",vehicleAge(parseDate(v.registered),c.synced?parseDate((c.ist||"").slice(0,10)):null));
  put("insurer",v.insurer);put("policy",v.policy);
  put("insStart",v.start);put("insExpiry",v.expiry);
  put("timeSource",c.synced?"NTP / IST":"UNVERIFIED");
  put("ist",c.synced?c.ist+" IST":"NOT SYNCHRONIZED");
  setStatus("clockStatus",c.synced?"IST SYNCED":"TIME UNVERIFIED",c.synced?"ok":"warn");
  let s=insurance(v,c);
  setStatus("insStatus",s[0],s[1]);
  put("insRemaining",s[2]);
}
function renderScore(d){
  let score=Math.max(0,Math.min(100,Number(d.score)||0));
  put("score",Math.round(score));put("rating",d.rating);
  let color=score>=85?"#c9fb69":score>=60?"#ffbf69":"#ff7185";
  $("gauge").style.background="conic-gradient("+color+" "+(score*3.6)+"deg,#263441 0)";
  $("rating").style.color=color;
  put("penalty",fixed(d.trip.pen));
  put("eventCount",d.trip.ev);
  put("tripStatus",d.trip.st);
  put("tripState",d.trip.st);
  put("summaryEvents",d.trip.ev);
  put("summarySevere",d.trip.sev);
  put("summaryPenalty",fixed(d.trip.pen));
  put("severeCount",d.trip.sev);
  put("stopChecks",d.trip.chk);
  put("overDuration",fixed(d.trip.os)+" s");
  put("previousScore",d.last?d.last.score+"/100":"NO PREVIOUS TRIP");
  put("previousDistance",d.last?fixed(d.last.d,2)+" m":"--");
}
function renderMotion(d){
  let u=units[$("unit").value]||units.cms;
  let speed=Number(d.cms)||0;
  let speedShown=speed*u.factor;
  put("speed",fixed(speedShown,u.dec));
  put("speedUnit",u.label);
  put("speedLimit",fixed((d.osCms||0)*u.factor,u.dec)+" "+u.label);
  put("roadSpeed",fixed(speedShown,u.dec)+" "+u.label+" EST.");
  put("tripDistance",fixed(d.trip.d,2));
  put("movingTime",duration(d.trip.t));
  put("stopDistance",d.dist<0?"--":fixed(d.dist));
  put("distanceState",d.dst);
  put("ultrasonic",d.usst);
  put("vehicleState",d.vst);
  put("roadState",d.vst);
  put("over",d.over);
  $("speedBar").style.width=Math.min(100,Math.max(0,speed/(d.osCms||1)*100))+"%";
  $("distanceBar").style.width=Math.min(100,Math.max(0,(d.trip.d||0)/20*100))+"%";
  $("stopBar").style.width=d.dist<0?"0%":Math.min(100,Math.max(0,d.dist/(d.smin||20)*100))+"%";
  let moving=d.vst==="MOVING";
  document.querySelectorAll(".lane").forEach(el=>{
    el.style.animationPlayState=moving?"running":"paused";
  });
  $("roadState").classList.toggle("ok",moving);
}
function renderDiagnostics(d){
  put("sensor",d.sensor);
  put("cal",safe(d.cal)+" ("+safe(d.calPct)+"%)");
  put("wifi",d.wifi);put("uptime",d.uptime);
  put("mount",d.mount);
  put("noise",fixed(d.nA,3)+" g / "+fixed(d.nG,2)+" dps");
  put("usAt",d.usAt);
}
function renderCamera(d){
  if(d.pend){
    setStatus("cameraStatus","AWAITING CAMERA VERDICT","warn");
    put("cameraTimer",fixed(d.pend.ms/1000)+" s");
    put("cameraInfo","Harsh-braking event pending. Timeout will apply the configured penalty.");
  }else{
    setStatus("cameraStatus","NO PENDING CHECK","");
    put("cameraTimer","STANDBY");
    put("cameraInfo","Camera verdicts are recorded only when received and processed by the ESP32.");
  }
}
function cell(tr,value){
  let td=document.createElement("td");td.textContent=safe(value);tr.appendChild(td);
}
function renderHistory(d){
  let body=$("history");body.replaceChildren();
  if(!d.ev||!d.ev.length){
    let tr=document.createElement("tr"),td=document.createElement("td");
    td.colSpan=5;td.className="empty";td.textContent="No events recorded";
    tr.appendChild(td);body.appendChild(tr);return;
  }
  d.ev.forEach(e=>{
    let tr=document.createElement("tr");
    [e.x,e.t,e.sev?"SEVERE":"NORMAL",e.p,fixed(e.d,2)+" m"].forEach(x=>cell(tr,x));
    body.appendChild(tr);
  });
}
function renderAnalytics(d){
  let body=$("analytics"),grid=$("behaviorGrid");
  body.replaceChildren();grid.replaceChildren();
  (d.an||[]).forEach(a=>{
    let tr=document.createElement("tr");
    [a.k,a.c,a.sv,fixed(a.p),fixed(a.dur)+" s",fixed(a.r,2)].forEach(x=>cell(tr,x));
    body.appendChild(tr);
    let item=document.createElement("div");item.className="behavior";
    let name=document.createElement("div");name.className="behaviorName";name.textContent=a.k;
    let count=document.createElement("div");count.className="behaviorCount";count.textContent=a.c;
    let meta=document.createElement("div");meta.className="behaviorMeta";
    meta.textContent=a.sv+" severe | "+fixed(a.p)+" penalty";
    item.append(name,count,meta);grid.appendChild(item);
  });
}
function render(d){
  if(!d||!d.trip)return;
  renderVehicle(d);renderScore(d);renderMotion(d);
  renderDiagnostics(d);renderCamera(d);
  renderHistory(d);renderAnalytics(d);
}
$("unit").addEventListener("change",()=>{if(data)renderMotion(data)});
async function poll(){
  try{
    let response=await fetch("/api/status",{cache:"no-store"});
    if(!response.ok)throw Error("HTTP "+response.status);
    data=await response.json();
    render(data);
    setStatus("connection","ESP32 LIVE","ok");
  }catch(e){
    setStatus("connection","RECONNECTING","warn");
  }
  setTimeout(poll,650);
}
poll();
</script>
</body>
</html>


)HTML";

static void handleRoot() {
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "text/html", INDEX_HTML);
}

static void handleStatus() {
  static char json[8192];
  buildStatusJson(json, sizeof(json));
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

static void handleNotFound() {
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

// ============================================================
//                   WI-FI (station mode, non-blocking)
// ============================================================
static void wifiTask(uint32_t nowMs) {
  static bool     wasUp   = false;
  static uint32_t lastTry = 0;

  bool up = (WiFi.status() == WL_CONNECTED);

  if (up && !wasUp) {
    wasUp = true;
    IPAddress ip = WiFi.localIP();
    snprintf(ipStr, sizeof(ipStr), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    Serial.print(F("WiFi connected. Local IP: "));
    Serial.println(ipStr);
    Serial.print(F("Dashboard: http://"));
    Serial.println(ipStr);

    configTzTime(IST_TZ, "pool.ntp.org", "time.google.com", "time.cloudflare.com");
    if (MDNS.begin(HOST_NAME)) {
      Serial.print(F("Also try: http://"));
      Serial.print(HOST_NAME);
      Serial.println(F(".local"));
    }
    if (!serverRunning) {
      server.on("/", handleRoot);
      server.on("/api/status", handleStatus);
      server.on("/api/verdict", handleVerdict);
      server.onNotFound(handleNotFound);
      server.begin();
      serverRunning = true;
    }
  }

  if (!up && wasUp) {
    wasUp = false;
    Serial.println(F("WiFi lost - reconnecting..."));
  }

  if (!up && (nowMs - lastTry >= 15000UL)) {
    lastTry = nowMs;
    WiFi.reconnect();
  }
}

// ============================================================
//                          SETUP / LOOP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n== SmartDrive Provisional Driving Score v7 =="));
  Serial.println(F("Speed and distance are ESTIMATED. Score is PROVISIONAL."));

  for (int i = 0; i < 3; i++) mountN[i] = MOUNT_FORWARD[i];
  vnormalize(mountN);
  int ax = 0;
  for (int i = 1; i < 3; i++) {
    if (fabsf(mountN[i]) > fabsf(mountN[ax])) ax = i;
  }
  mountLbl[0] = (mountN[ax] < 0) ? '-' : '+';
  mountLbl[1] = "XYZ"[ax];
  mountLbl[2] = '\0';
  Serial.printf("Forward axis: chip %s. Left = up x forward. Yaw left = +.\n", mountLbl);

  const float dtNom = 0.01f;
  accAlpha = 1.0f - expf(-2.0f * PI_F * ACC_LPF_HZ * dtNom);
  yawAlpha = 1.0f - expf(-2.0f * PI_F * YAW_LPF_HZ * dtNom);

  for (int i = 0; i < EV_COUNT; i++) {
    evLastMs[i]     = 0;
    evLatched[i]    = false;
    evConfirmCnt[i] = 0;
  }
  memset(&cur, 0, sizeof(cur));
  memset(&lastTrip, 0, sizeof(lastTrip));

  ultrasonicInit();
  Serial.printf("Ultrasonic: TRIG GPIO%d, ECHO GPIO%d. Measured once per stop after movement.\n",
                PIN_TRIG, PIN_ECHO);
  Serial.printf("Stop rule: below %.0f cm = penalty, below %.0f cm = severe.\n",
                STOP_MIN_CM, STOP_SEVERE_CM);
  Serial.printf("Camera verdict window: %lu ms.\n", (unsigned long)BRAKE_VERDICT_MS);

  if (mpuInit()) {
    sensorOnline = true;
    calStart();
    Serial.println(F("MPU6050 detected. Calibrating - keep sensor still for 3 s."));
  } else {
    Serial.println(F("MPU6050 not found - SENSOR OFFLINE, retrying every 2 s."));
  }

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOST_NAME);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print(F("Connecting to Wi-Fi: "));
  Serial.println(WIFI_SSID);
}

void loop() {
  static uint32_t nextUs = 0;
  uint32_t nowUs = micros();
  uint32_t nowMs = millis();

  wifiTask(nowMs);
  if (serverRunning) server.handleClient();
  checkBrakeDeadline(nowMs);

  ultrasonicTick(nowUs, nowMs);

  if ((int32_t)(nowUs - nextUs) >= 0) {
    nextUs = nowUs + SAMPLE_PERIOD_US;
    sensorTick(nowMs, nowUs);
  }
}