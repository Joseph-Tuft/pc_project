#pragma once
#include <Arduino.h>

// Platform orientation from the MPU6050 DMP, in degrees.
struct Angles {
  float yaw;
  float pitch;
  float roll;
  float operator[](uint8_t i) const { return i == 0 ? yaw : (i == 1 ? pitch : roll); }
};

enum ImuCal : uint8_t {
  IMU_CAL_NONE,   // use offsets from config.h only
  IMU_CAL_GYRO,   // config.h offsets, then re-measure gyro bias (needs stillness)
  IMU_CAL_FULL    // measure accel + gyro offsets (needs level + still)
};

// Starts I2C, the MPU6050 and its DMP. Returns false on failure
// (and prints why on Serial).
bool imuBegin(ImuCal cal);

// Polls the DMP FIFO. Returns true and fills `a` when a new sample
// (~100 Hz) is available. Call this often.
bool imuRead(Angles &a);

// Prints the active offsets as #define lines for config.h.
void imuPrintOffsetsForConfig();

// Wraps an angle to [-180, 180).
float wrap180(float deg);
