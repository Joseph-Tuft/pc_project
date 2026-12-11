// =====================================================================
//  PID experiment program (env:pid) - velocity-form PID on pitch & roll
//
//  Controller (velocity / incremental form, one per axis):
//
//    e_k   = SP_k - PV_k
//    dOP_k = Kc * [ (e_k - e_{k-1})
//                 + (dt / tauI) * e_k
//                 - (tauD / dt) * (PV_k - 2 PV_{k-1} + PV_{k-2}) ]
//    OP_k  = clamp(OP_{k-1} + dOP_k)
//
//  PV = platform angle (deg) from the MPU6050 DMP
//  OP = servo angle offset from center (deg)
//  The derivative acts on PV (not error) so setpoint steps don't cause a
//  derivative kick. Clamping OP gives anti-windup for free in velocity
//  form. tauI <= 0 turns integral action off; tauD = 0 turns D off.
//
//  Talk to it over serial at 115200 (gimbal_lab.py does this for you).
//  Commands (one per line, case-insensitive):
//    TUNE <P|R|B> <Kc> <tauI> <tauD>   set tuning for pitch/roll/both
//    AXIS <P|R>                         axis the tests act on
//    AMP <deg>                          setpoint step / OP step size
//    DIST <deg>                         injected disturbance size
//    DUR <s>                            length of a RUN LOG
//    RUN SP     setpoint changes: 0 -> +AMP -> -AMP -> 0
//    RUN DIST   disturbance rejection: OP disturbance of DIST deg on/off
//    RUN STEP   open-loop step in OP (manual mode) for model fitting
//    RUN LOG    closed loop at SP = 0, just logging (physical bumps)
//    STOP       end a test early
//    SHOW       print current settings
//  Outside a test the gimbal stabilizes normally (SP = 0).
// =====================================================================
#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "config.h"
#include "imu.h"
#include "gimbal_servo.h"

#define LOG_EVERY 2          // log every Nth DMP sample (100 Hz / 2 = 50 Hz)

// ---------------------------------------------------------------------
struct VelocityPID {
  float Kc, tauI, tauD;
  float lo, hi;
  float op = 0.0f;
  float e1 = 0.0f, pv1 = 0.0f, pv2 = 0.0f;

  // Bumpless (re)start from the current output.
  void reset(float opNow, float sp, float pv) {
    op = opNow;
    e1 = sp - pv;
    pv1 = pv;
    pv2 = pv;
  }

  float update(float sp, float pv, float dt) {
    float e = sp - pv;
    float dP = e - e1;
    float dI = (tauI > 0.0f) ? (dt / tauI) * e : 0.0f;
    float dD = (tauD > 0.0f) ? -(tauD / dt) * (pv - 2.0f * pv1 + pv2) : 0.0f;
    op += Kc * (dP + dI + dD);
    op = constrain(op, lo, hi);
    e1 = e;
    pv2 = pv1;
    pv1 = pv;
    return op;
  }
};

enum Axis : uint8_t { PITCH = 0, ROLL = 1 };
enum Test : uint8_t { T_NONE, T_SP, T_DIST, T_STEP, T_LOG };

static GimbalServo servoYaw, servoPitch, servoRoll;
static VelocityPID pid[2];
static const float centers[2] = {CENTER_PITCH, CENTER_ROLL};
static const float dirs[2]    = {DIR_PITCH_SERVO, DIR_ROLL_SERVO};
static const float trims[2]   = {TRIM_PITCH, TRIM_ROLL};

// Experiment settings
static uint8_t testAxis = PITCH;
static float amp = 10.0f;       // deg
static float distMag = 15.0f;   // deg
static float logDur = 20.0f;    // s

// Experiment state
static Test test = T_NONE;
static unsigned long testStartMs = 0;
static float testLen = 0.0f;
static bool manual[2] = {false, false};
static float sp[2] = {0, 0};
static float dist = 0.0f;       // added to the test axis's OP
static uint8_t logCount = 0;
static unsigned long lastUs = 0;

// ---------------------------------------------------------------------
static void writeServo(uint8_t ax, float op) {
  float cmd = centers[ax] + dirs[ax] * op;
  if (ax == PITCH) servoPitch.write(cmd); else servoRoll.write(cmd);
}

static const __FlashStringHelper *testName(Test t) {
  switch (t) {
    case T_SP: return F("SP");
    case T_DIST: return F("DIST");
    case T_STEP: return F("STEP");
    case T_LOG: return F("LOG");
    default: return F("NONE");
  }
}

static void printTuning(uint8_t ax) {
  const __FlashStringHelper *pre = (ax == PITCH) ? F(" pitch_") : F(" roll_");
  Serial.print(pre); Serial.print(F("Kc="));   Serial.print(pid[ax].Kc, 4);
  Serial.print(pre); Serial.print(F("tauI=")); Serial.print(pid[ax].tauI, 4);
  Serial.print(pre); Serial.print(F("tauD=")); Serial.print(pid[ax].tauD, 4);
}

static void printSettings() {
  Serial.print(F("axis=")); Serial.print(testAxis == PITCH ? 'P' : 'R');
  Serial.print(F(" amp=")); Serial.print(amp, 2);
  Serial.print(F(" dist=")); Serial.print(distMag, 2);
  Serial.print(F(" dur=")); Serial.print(logDur, 1);
  printTuning(PITCH);
  printTuning(ROLL);
  Serial.println();
}

static void startTest(Test t, float pvNow[2]) {
  test = t;
  testStartMs = millis();
  logCount = 0;
  dist = 0.0f;
  sp[0] = trims[0];
  sp[1] = trims[1];
  switch (t) {
    case T_SP:   testLen = 17.0f; break;
    case T_DIST: testLen = 17.0f; break;
    case T_STEP: testLen = 12.0f; break;
    case T_LOG:  testLen = logDur; break;
    default: break;
  }
  for (uint8_t ax = 0; ax < 2; ax++) {
    manual[ax] = false;
    pid[ax].reset(pid[ax].op, sp[ax], pvNow[ax]);
  }
  if (t == T_STEP) {             // manual mode, start from servo center
    manual[testAxis] = true;
    pid[testAxis].op = 0.0f;
  }
  Serial.print(F("#BEGIN test=")); Serial.print(testName(t));
  Serial.print(' ');
  printSettings();
  Serial.println(F("t_s,sp_pitch,pv_pitch,op_pitch,sp_roll,pv_roll,op_roll,dist"));
}

static void endTest(float pvNow[2]) {
  for (uint8_t ax = 0; ax < 2; ax++) {
    manual[ax] = false;
    sp[ax] = trims[ax];
    pid[ax].reset(pid[ax].op, sp[ax], pvNow[ax]);   // bumpless back to auto
  }
  dist = 0.0f;
  test = T_NONE;
  Serial.println(F("#END"));
}

// Updates setpoints / manual OP / disturbance from the test profile.
// Returns false when the test is over.
static bool runProfile(float t) {
  if (t >= testLen) return false;
  float base = trims[testAxis];
  switch (test) {
    case T_SP:
      if (t < 2.0f)       sp[testAxis] = base;
      else if (t < 7.0f)  sp[testAxis] = base + amp;
      else if (t < 12.0f) sp[testAxis] = base - amp;
      else                sp[testAxis] = base;
      break;
    case T_DIST:
      dist = (t >= 3.0f && t < 10.0f) ? distMag : 0.0f;
      break;
    case T_STEP:
      pid[testAxis].op = (t >= 2.0f && t < 7.0f) ? amp : 0.0f;
      break;
    default:
      break;
  }
  return true;
}

// ---------------------------------------------------------------------
static char line[40];
static uint8_t lineLen = 0;
static bool pendingRun = false;
static Test pendingTest = T_NONE;

static uint8_t parseAxis(const char *s, bool allowBoth) {
  if (!s) return 255;
  char c = toupper(s[0]);
  if (c == 'P') return PITCH;
  if (c == 'R') return ROLL;
  if (allowBoth && c == 'B') return 2;
  return 255;
}

static void handleCommand(char *cmd) {
  for (char *p = cmd; *p; p++) *p = toupper(*p);
  char *tok = strtok(cmd, " \t");
  if (!tok) return;
  bool ok = true;

  if (!strcmp(tok, "TUNE")) {
    uint8_t ax = parseAxis(strtok(NULL, " \t"), true);
    char *a = strtok(NULL, " \t"), *b = strtok(NULL, " \t"), *c = strtok(NULL, " \t");
    if (ax == 255 || !a || !b || !c) ok = false;
    else {
      for (uint8_t i = 0; i < 2; i++) {
        if (ax == 2 || ax == i) {
          pid[i].Kc = atof(a);
          pid[i].tauI = atof(b);
          pid[i].tauD = atof(c);
        }
      }
    }
  } else if (!strcmp(tok, "AXIS")) {
    uint8_t ax = parseAxis(strtok(NULL, " \t"), false);
    if (ax == 255) ok = false; else testAxis = ax;
  } else if (!strcmp(tok, "AMP")) {
    char *a = strtok(NULL, " \t");
    if (!a) ok = false; else amp = constrain(atof(a), -TRAVEL_PITCH, TRAVEL_PITCH);
  } else if (!strcmp(tok, "DIST")) {
    char *a = strtok(NULL, " \t");
    if (!a) ok = false; else distMag = atof(a);
  } else if (!strcmp(tok, "DUR")) {
    char *a = strtok(NULL, " \t");
    if (!a) ok = false; else logDur = constrain(atof(a), 1.0f, 600.0f);
  } else if (!strcmp(tok, "RUN")) {
    char *a = strtok(NULL, " \t");
    if (!a) ok = false;
    else if (!strcmp(a, "SP"))   pendingTest = T_SP;
    else if (!strcmp(a, "DIST")) pendingTest = T_DIST;
    else if (!strcmp(a, "STEP")) pendingTest = T_STEP;
    else if (!strcmp(a, "LOG"))  pendingTest = T_LOG;
    else ok = false;
    if (ok) {
      if (test != T_NONE) ok = false;   // one test at a time
      else pendingRun = true;
    }
  } else if (!strcmp(tok, "STOP")) {
    testLen = 0.0f;                     // ends at next sample
  } else if (!strcmp(tok, "SHOW")) {
    Serial.print(F("#SETTINGS "));
    printSettings();
    return;
  } else {
    ok = false;
  }

  if (ok) { Serial.print(F("#OK ")); printSettings(); }
  else Serial.println(F("#ERR"));
}

static void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen) {
        line[lineLen] = '\0';
        handleCommand(line);
        lineLen = 0;
      }
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    }
  }
}

// ---------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial.println(F("#PID experiment starting"));

  servoYaw.begin(PIN_SERVO_YAW, CENTER_YAW);
  servoPitch.begin(PIN_SERVO_PITCH, CENTER_PITCH);
  servoRoll.begin(PIN_SERVO_ROLL, CENTER_ROLL);

  // Default tuning = the PI gains that worked in main.cpp, converted to
  // standard form: Kc = KP, tauI = KP / KI.
  pid[PITCH].Kc = KP_PITCH; pid[PITCH].tauI = KP_PITCH / KI_PITCH; pid[PITCH].tauD = 0.0f;
  pid[ROLL].Kc  = KP_ROLL;  pid[ROLL].tauI  = KP_ROLL / KI_ROLL;   pid[ROLL].tauD  = 0.0f;
  pid[PITCH].lo = -TRAVEL_PITCH; pid[PITCH].hi = TRAVEL_PITCH;
  pid[ROLL].lo  = -TRAVEL_ROLL;  pid[ROLL].hi  = TRAVEL_ROLL;

#if HAVE_STORED_OFFSETS
  ImuCal cal = CALIBRATE_GYRO_AT_STARTUP ? IMU_CAL_GYRO : IMU_CAL_NONE;
#else
  ImuCal cal = IMU_CAL_FULL;
#endif
  if (!imuBegin(cal)) {
    Serial.println(F("#FATAL imu"));
    while (true) {}
  }

  // Let the DMP settle with servos centered, then start stabilizing.
  unsigned long t0 = millis();
  Angles a;
  while (millis() - t0 < STARTUP_SETTLE_MS) imuRead(a);
  while (!imuRead(a)) {}
  float pv[2] = {a[SRC_PITCH_SERVO], a[SRC_ROLL_SERVO]};
  for (uint8_t ax = 0; ax < 2; ax++) {
    sp[ax] = trims[ax];
    pid[ax].reset(0.0f, sp[ax], pv[ax]);
  }
  lastUs = micros();
  Serial.print(F("#READY "));
  printSettings();
}

void loop() {
  pollSerial();

  Angles a;
  if (!imuRead(a)) return;

  unsigned long nowUs = micros();
  float dt = (nowUs - lastUs) * 1e-6f;
  lastUs = nowUs;
  if (dt > 0.05f) dt = 0.05f;
  if (dt < 1e-4f) dt = 1e-4f;

  float pv[2] = {a[SRC_PITCH_SERVO], a[SRC_ROLL_SERVO]};

  if (pendingRun) {
    pendingRun = false;
    startTest(pendingTest, pv);
  }

  float t = (millis() - testStartMs) * 1e-3f;
  if (test != T_NONE && !runProfile(t)) endTest(pv);

  for (uint8_t ax = 0; ax < 2; ax++) {
    float op = manual[ax] ? pid[ax].op : pid[ax].update(sp[ax], pv[ax], dt);
    if (manual[ax]) {           // keep the PID's memory current for bumpless return
      pid[ax].e1 = sp[ax] - pv[ax];
      pid[ax].pv2 = pid[ax].pv1;
      pid[ax].pv1 = pv[ax];
    }
    float d = (ax == testAxis) ? dist : 0.0f;
    writeServo(ax, op + d);
  }
  servoYaw.write(CENTER_YAW);

  if (test != T_NONE && ++logCount >= LOG_EVERY) {
    logCount = 0;
    Serial.print(t, 3);
    Serial.print(','); Serial.print(sp[0], 2);
    Serial.print(','); Serial.print(pv[0], 2);
    Serial.print(','); Serial.print(pid[0].op, 2);
    Serial.print(','); Serial.print(sp[1], 2);
    Serial.print(','); Serial.print(pv[1], 2);
    Serial.print(','); Serial.print(pid[1].op, 2);
    Serial.print(','); Serial.println(dist, 2);
  }
}
