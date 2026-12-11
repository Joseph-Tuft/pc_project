// =====================================================================
//  3-axis servo gimbal, MPU6050 mounted ON THE PLATFORM (closed loop)
//
//  Chain: handle -> yaw servo -> roll servo -> pitch servo -> platform+IMU
//
//  Because the sensor rides on the platform, it measures the thing we
//  want to hold still. Each axis is a PI feedback loop:
//
//      e = setpoint - measured platform angle
//      servo = center + DIR * (Kp*e + Ki*integral(e))
//
//  The servos are position-controlled, so the "plant" from servo command
//  to platform angle is roughly a gain of 1 with some lag. Integral action
//  removes steady-state tilt; the small P term speeds up the response.
//
//  Yaw FOLLOW mode: the handle's heading is estimated as
//      handle = platform yaw - DIR*(yaw servo offset)
//  and the yaw setpoint is a first-order low-pass of that, so the platform
//  rejects quick twists but slowly turns to where the handle points. Gyro
//  drift shifts both terms equally, so drift doesn't matter in this mode.
// =====================================================================
#include <Arduino.h>
#include "config.h"
#include "imu.h"
#include "gimbal_servo.h"

// One PI loop. Output is the servo offset from center, in degrees.
struct AxisController {
  float kp, ki, dir, travel;
  float integ = 0.0f;   // integral contribution (servo deg)
  float out = 0.0f;     // last total output (servo deg)

  AxisController(float kp_, float ki_, float dir_, float travel_)
      : kp(kp_), ki(ki_), dir(dir_), travel(travel_) {}

  void reset() { integ = 0.0f; out = 0.0f; }

  float update(float err, float dt) {
    integ += dir * ki * err * dt;
    integ = constrain(integ, -travel, travel);           // anti-windup
    out = constrain(integ + dir * kp * err, -travel, travel);
    return out;
  }
};

static GimbalServo servoYaw, servoPitch, servoRoll;

static AxisController ctlPitch(KP_PITCH, KI_PITCH, DIR_PITCH_SERVO, TRAVEL_PITCH);
static AxisController ctlRoll (KP_ROLL,  KI_ROLL,  DIR_ROLL_SERVO,  TRAVEL_ROLL);
static AxisController ctlYaw  (KP_YAW,   KI_YAW,   DIR_YAW_SERVO,   TRAVEL_YAW);

static unsigned long startMs;
static unsigned long lastSampleUs;
static bool running = false;
static float yawTarget = 0.0f;

static void centerAll() {
  servoYaw.write(CENTER_YAW);
  servoPitch.write(CENTER_PITCH);
  servoRoll.write(CENTER_ROLL);
}

static void haltWithError() {
  pinMode(LED_BUILTIN, OUTPUT);
  while (true) {                 // fast blink = sensor problem
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(100);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("\nGimbal starting"));

  servoYaw.begin(PIN_SERVO_YAW, CENTER_YAW);
  servoPitch.begin(PIN_SERVO_PITCH, CENTER_PITCH);
  servoRoll.begin(PIN_SERVO_ROLL, CENTER_ROLL);

#if HAVE_STORED_OFFSETS
  ImuCal cal = CALIBRATE_GYRO_AT_STARTUP ? IMU_CAL_GYRO : IMU_CAL_NONE;
#else
  Serial.println(F("No stored offsets: hold the platform LEVEL and STILL."));
  ImuCal cal = IMU_CAL_FULL;
#endif
  if (!imuBegin(cal)) haltWithError();

  Serial.println(F("Settling..."));
  startMs = millis();
  lastSampleUs = micros();
}

void loop() {
  Angles a;
  if (!imuRead(a)) return;       // new DMP sample ~100 Hz

  unsigned long nowUs = micros();
  float dt = (nowUs - lastSampleUs) * 1e-6f;
  lastSampleUs = nowUs;
  if (dt > 0.05f) dt = 0.05f;    // guard against long gaps

  float pitchMeas = a[SRC_PITCH_SERVO];
  float rollMeas  = a[SRC_ROLL_SERVO];
  float yawMeas   = a[SRC_YAW_SERVO];

  // Hold everything centered while the DMP settles.
  if (!running) {
    centerAll();
    if (millis() - startMs < STARTUP_SETTLE_MS) return;
    ctlPitch.reset();
    ctlRoll.reset();
    ctlYaw.reset();
    yawTarget = yawMeas;
    running = true;
    Serial.println(F("Stabilizing"));
  }

  // ---- Pitch and roll: hold level (plus trim) ----
  float ePitch = TRIM_PITCH - pitchMeas;
  float eRoll  = TRIM_ROLL  - rollMeas;
  servoPitch.write(CENTER_PITCH + ctlPitch.update(ePitch, dt));
  servoRoll.write (CENTER_ROLL  + ctlRoll.update(eRoll, dt));

  // ---- Yaw ----
  float eYaw = 0.0f;
#if YAW_MODE == YAW_MODE_OFF
  servoYaw.write(CENTER_YAW);
#else
  #if YAW_MODE == YAW_MODE_FOLLOW
  // Estimated handle heading, then low-pass it to get the setpoint.
  float handleYaw = wrap180(yawMeas - DIR_YAW_SERVO * ctlYaw.out);
  float alpha = dt / YAW_FOLLOW_TAU;
  if (alpha > 1.0f) alpha = 1.0f;
  yawTarget = wrap180(yawTarget + alpha * wrap180(handleYaw - yawTarget));
  #endif
  eYaw = wrap180(yawTarget - yawMeas);
  servoYaw.write(CENTER_YAW + ctlYaw.update(eYaw, dt));
#endif

#if DEBUG_PRINT
  // Format: measured angles | errors | servo commands. Works with the
  // VS Code "Serial Plotter" extensions too (space separated).
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= DEBUG_INTERVAL_MS) {
    lastPrint = millis();
    Serial.print(F("P ")); Serial.print(pitchMeas, 1);
    Serial.print(F(" R ")); Serial.print(rollMeas, 1);
    Serial.print(F(" Y ")); Serial.print(yawMeas, 1);
    Serial.print(F(" | eY ")); Serial.print(eYaw, 1);
    Serial.print(F(" | sP ")); Serial.print(servoPitch.read(), 1);
    Serial.print(F(" sR ")); Serial.print(servoRoll.read(), 1);
    Serial.print(F(" sY ")); Serial.println(servoYaw.read(), 1);
  }
#endif
}
