// =====================================================================
//  Setup program (env:setup) - run once before the real gimbal code.
//
//  1. Calibrates the MPU6050 and prints offsets to paste into config.h.
//  2. Moves each servo a little, watches which angle changes and which
//     way, and prints the SRC_/DIR_ lines to paste into config.h.
//  3. Streams live angles so you can sanity-check by tilting it by hand.
//
//  Open the PlatformIO Serial Monitor (115200 baud) after uploading and
//  follow the prompts. "Press Enter" = type Enter in the monitor.
// =====================================================================
#include <Arduino.h>
#include "config.h"
#include "imu.h"
#include "gimbal_servo.h"

static const float TEST_STEP_DEG = 20.0f;   // how far each servo moves

static GimbalServo servos[3];
static const uint8_t pins[3]     = {PIN_SERVO_YAW, PIN_SERVO_PITCH, PIN_SERVO_ROLL};
static const float   centers[3]  = {CENTER_YAW, CENTER_PITCH, CENTER_ROLL};
static const char   *servoName[3] = {"YAW", "PITCH", "ROLL"};
static const char   *angName[3]   = {"ANG_YAW", "ANG_PITCH", "ANG_ROLL"};

static Angles latest = {0, 0, 0};

// Keep draining the DMP FIFO so readings stay fresh.
static void pump() {
  Angles a;
  if (imuRead(a)) latest = a;
}

static void waitPump(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) pump();
}

static void waitForEnter() {
  while (Serial.available()) Serial.read();
  while (!Serial.available()) pump();
  delay(50);
  while (Serial.available()) Serial.read();
}

// Average angles over `ms`, unwrapping relative to the first sample.
static void averageAngles(unsigned long ms, float out[3]) {
  float first[3] = {latest.yaw, latest.pitch, latest.roll};
  float sum[3] = {0, 0, 0};
  long n = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    Angles a;
    if (imuRead(a)) {
      latest = a;
      for (uint8_t k = 0; k < 3; k++) sum[k] += wrap180(a[k] - first[k]);
      n++;
    }
  }
  for (uint8_t k = 0; k < 3; k++) out[k] = wrap180(first[k] + (n ? sum[k] / n : 0));
}

static void rampServo(uint8_t i, float from, float to) {
  const int steps = 25;
  for (int s = 1; s <= steps; s++) {
    servos[i].write(from + (to - from) * s / steps);
    waitPump(20);
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 3; i++) servos[i].begin(pins[i], centers[i]);
  delay(500);

  Serial.println(F("\n===== GIMBAL SETUP ====="));
  Serial.println(F("All servos are at center now."));
  Serial.println(F("\nSTEP 1 - SENSOR CALIBRATION"));
  Serial.println(F("Set the gimbal on a table. Make the PLATFORM level (a phone"));
  Serial.println(F("level app works), then don't touch it. Press Enter."));
  waitForEnter();

  if (!imuBegin(IMU_CAL_FULL)) {
    Serial.println(F("Stopping. Fix the sensor wiring and reset."));
    while (true) {}
  }
  Serial.println(F("\n--- Paste into config.h (replace the offset block) ---"));
  imuPrintOffsetsForConfig();
  Serial.println(F("------------------------------------------------------"));

  Serial.println(F("\nLetting the sensor settle (10 s)..."));
  waitPump(10000);

  Serial.println(F("\nSTEP 2 - SERVO DIRECTION TEST"));
  Serial.println(F("Each servo will move 20 deg and back. Keep the gimbal on the"));
  Serial.println(F("table and don't touch it. Press Enter to start."));
  waitForEnter();

  int8_t src[3], dir[3];
  bool ok = true;
  for (uint8_t i = 0; i < 3; i++) {
    float before[3], after[3], d[3];
    Serial.print(F("Moving ")); Serial.print(servoName[i]); Serial.println(F(" servo..."));
    averageAngles(500, before);
    rampServo(i, centers[i], centers[i] + TEST_STEP_DEG);
    waitPump(1200);
    averageAngles(500, after);
    rampServo(i, centers[i] + TEST_STEP_DEG, centers[i]);
    waitPump(1000);

    uint8_t best = 0;
    for (uint8_t k = 0; k < 3; k++) {
      d[k] = wrap180(after[k] - before[k]);
      if (fabs(d[k]) > fabs(d[best])) best = k;
    }
    src[i] = best;
    dir[i] = d[best] >= 0 ? 1 : -1;

    Serial.print(F("  change  yaw ")); Serial.print(d[0], 1);
    Serial.print(F("  pitch ")); Serial.print(d[1], 1);
    Serial.print(F("  roll ")); Serial.println(d[2], 1);
    if (fabs(d[best]) < 5.0f) {
      Serial.println(F("  WARNING: barely changed. Is this servo connected/powered?"));
      ok = false;
    }
  }

  Serial.println(F("\n--- Paste into config.h (replace the SRC_/DIR_ lines) ---"));
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(F("#define SRC_")); Serial.print(servoName[i]); Serial.print(F("_SERVO  "));
    Serial.println(angName[src[i]]);
    Serial.print(F("#define DIR_")); Serial.print(servoName[i]); Serial.print(F("_SERVO  ("));
    Serial.print(dir[i] > 0 ? F("+1") : F("-1")); Serial.println(F(")"));
  }
  Serial.println(F("---------------------------------------------------------"));
  if (src[0] == src[1] || src[1] == src[2] || src[0] == src[2]) {
    Serial.println(F("WARNING: two servos map to the same angle. Re-run, and check"));
    Serial.println(F("the platform is roughly level at center."));
    ok = false;
  }
  if (ok) Serial.println(F("Looks good."));

  Serial.println(F("\nSTEP 3 - LIVE ANGLES (tilt it by hand to check). Ctrl+C to quit."));
}

void loop() {
  static unsigned long lastPrint = 0;
  pump();
  if (millis() - lastPrint >= 200) {
    lastPrint = millis();
    Serial.print(F("yaw ")); Serial.print(latest.yaw, 1);
    Serial.print(F("  pitch ")); Serial.print(latest.pitch, 1);
    Serial.print(F("  roll ")); Serial.println(latest.roll, 1);
  }
}
