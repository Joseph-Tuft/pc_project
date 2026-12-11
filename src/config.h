#pragma once
// =====================================================================
//  Gimbal configuration - everything you should need to change is here
// =====================================================================

// ---------- Pins (same as the HowToMechatronics build) ----------------
// MPU6050: SDA -> A4, SCL -> A5, VCC -> 5V, GND -> GND. INT is not used.
#define PIN_SERVO_YAW     8   // swapped vs. original build (yaw cable is on D8)
#define PIN_SERVO_PITCH   9
#define PIN_SERVO_ROLL   10   // swapped vs. original build (roll cable is on D10)

// MPU6050 I2C address: 0x68 normally, 0x69 if the AD0 pin is tied high.
#define MPU_I2C_ADDRESS  0x68

// ---------- Servo neutral positions and travel (degrees) --------------
// CENTER = the servo command for each joint's "straight" position.
// TRAVEL = how far the controller may move each servo from center.
#define CENTER_YAW    90.0f
#define CENTER_PITCH  90.0f
#define CENTER_ROLL   90.0f
#define TRAVEL_YAW    80.0f
#define TRAVEL_PITCH  70.0f
#define TRAVEL_ROLL   70.0f

// ---------- Sensor-to-servo mapping ------------------------------------
// The DMP reports three angles: yaw, pitch, roll. Which of them a given
// servo changes depends on how the MPU6050 is mounted on the platform.
//   SRC_x_SERVO : which DMP angle servo x moves
//   DIR_x_SERVO : +1 if increasing that servo's command increases the
//                 angle, -1 if it decreases it
// RUN THE "setup" PROGRAM ONCE - it measures these and prints the lines
// to paste here. A wrong DIR makes that axis run to its end stop.
#define ANG_YAW   0
#define ANG_PITCH 1
#define ANG_ROLL  2

#define SRC_YAW_SERVO    ANG_YAW
#define DIR_YAW_SERVO    (+1)        // NOT measured yet (servo stalled)
#define SRC_PITCH_SERVO  ANG_PITCH   // measured by setup
#define DIR_PITCH_SERVO  (+1)        // measured by setup
#define SRC_ROLL_SERVO   ANG_ROLL    // measured by setup
#define DIR_ROLL_SERVO   (+1)        // measured by setup

// ---------- Level trim (degrees) ---------------------------------------
// The angle each axis is held at. Leave at 0 if you calibrated with the
// platform level; nudge these if it settles slightly tilted.
#define TRIM_PITCH  0.0f
#define TRIM_ROLL   0.0f

// ---------- Yaw behaviour ----------------------------------------------
#define YAW_MODE_OFF     0   // yaw servo held at center (pitch/roll only)
#define YAW_MODE_FOLLOW  1   // smooths jerks, slowly follows the handle
#define YAW_MODE_LOCK    2   // holds heading (will drift slowly)
#define YAW_MODE  YAW_MODE_OFF   // off until the yaw servo moves; then re-run setup and use YAW_MODE_FOLLOW

// FOLLOW mode: time constant (s) for the platform heading to catch up to
// the handle. Bigger = smoother but lazier.
#define YAW_FOLLOW_TAU  1.5f

// ---------- Controller gains (PI, per axis) ----------------------------
// u = Kp*e + Ki*integral(e), u in servo degrees, e in degrees of tilt.
// Start here; see README for tuning.
#define KP_PITCH  0.30f
#define KI_PITCH  6.0f
#define KP_ROLL   0.30f
#define KI_ROLL   6.0f
#define KP_YAW    0.20f
#define KI_YAW    4.0f

// ---------- Sensor calibration offsets ---------------------------------
// Paste the block printed by the "setup" program here. While
// HAVE_STORED_OFFSETS is 0, the gimbal recalibrates fully at every
// power-up, so the platform must be level and still when you turn it on.
#define HAVE_STORED_OFFSETS 1
#define ACCEL_OFFSET_X  7260
#define ACCEL_OFFSET_Y  -4558
#define ACCEL_OFFSET_Z  11728
#define GYRO_OFFSET_X   -12
#define GYRO_OFFSET_Y   -43
#define GYRO_OFFSET_Z   -4

// Re-measure gyro bias at each power-up (only needs the gimbal to be
// still for ~2 s, not level). Reduces yaw drift. Set 0 to skip.
#define CALIBRATE_GYRO_AT_STARTUP 1

// ---------- Startup / debugging ----------------------------------------
// Time after power-up that servos stay centered while the DMP settles.
#define STARTUP_SETTLE_MS  4000UL

// Print angles and servo commands over USB serial (115200 baud).
#define DEBUG_PRINT        1
#define DEBUG_INTERVAL_MS  100UL
