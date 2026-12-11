#include "imu.h"
#include "config.h"

#include <Wire.h>
#include "I2Cdev.h"
// The MotionApps header contains function definitions, so it must only be
// included in this one .cpp file.
#include "MPU6050_6Axis_MotionApps20.h"

static MPU6050 mpu(MPU_I2C_ADDRESS);
static uint8_t fifoBuffer[64];
static bool dmpReady = false;

static bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// Reads the WHO_AM_I register (0x75). Genuine MPU6050 returns 0x68.
static int readWhoAmI(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

static void printHex(int v) {
  Serial.print(F("0x"));
  if (v < 16) Serial.print('0');
  Serial.print(v, HEX);
}

// Lists every address that answers on the I2C bus.
static uint8_t scanBus() {
  uint8_t found = 0;
  Serial.print(F("I2C scan found:"));
  for (uint8_t a = 1; a < 127; a++) {
    if (i2cPresent(a)) {
      Serial.print(' ');
      printHex(a);
      found++;
    }
  }
  if (!found) Serial.print(F(" nothing"));
  Serial.println();
  return found;
}

float wrap180(float deg) {
  while (deg >= 180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

bool imuBegin(ImuCal cal) {
  Wire.begin();
  Wire.setClock(100000);   // 100 kHz: tolerant of long wires through the gimbal

  // 1) Is anything answering at the expected address?
  if (!i2cPresent(MPU_I2C_ADDRESS)) {
    Serial.print(F("ERROR: no sensor answered at I2C address "));
    printHex(MPU_I2C_ADDRESS);
    Serial.println();
    uint8_t n = scanBus();
    if (n == 0) {
      Serial.println(F("Nothing on the bus at all. Check: sensor VCC and GND, SDA->A4"));
      Serial.println(F("and SCL->A5 (not swapped), and the solder joints on the"));
      Serial.println(F("sensor's header pins."));
    } else {
      Serial.println(F("Something answered at a different address. If it is 0x69,"));
      Serial.println(F("set MPU_I2C_ADDRESS to 0x69 in config.h (AD0 pin is high)."));
    }
    return false;
  }

  // 2) What chip is it? Clones often report a different ID but still work,
  //    so warn instead of stopping (the library's testConnection() would stop).
  int who = readWhoAmI(MPU_I2C_ADDRESS);
  Serial.print(F("Sensor found at "));
  printHex(MPU_I2C_ADDRESS);
  Serial.print(F(", WHO_AM_I = "));
  if (who < 0) Serial.println(F("(read failed)")); else { printHex(who); Serial.println(); }
  if (who != 0x68) {
    Serial.println(F("Note: genuine MPU6050 reports 0x68. This looks like a clone or"));
    Serial.println(F("substitute chip. Trying anyway..."));
  }

  mpu.initialize();

  uint8_t status = mpu.dmpInitialize();
  if (status != 0) {
    Serial.print(F("ERROR: DMP init failed (code "));
    Serial.print(status);
    Serial.println(F(")"));
    return false;
  }

  mpu.setXAccelOffset(ACCEL_OFFSET_X);
  mpu.setYAccelOffset(ACCEL_OFFSET_Y);
  mpu.setZAccelOffset(ACCEL_OFFSET_Z);
  mpu.setXGyroOffset(GYRO_OFFSET_X);
  mpu.setYGyroOffset(GYRO_OFFSET_Y);
  mpu.setZGyroOffset(GYRO_OFFSET_Z);

  if (cal == IMU_CAL_FULL) {
    Serial.println(F("Calibrating accel + gyro (keep level and still)..."));
    mpu.CalibrateAccel(6);
    mpu.CalibrateGyro(6);
    Serial.println();
  } else if (cal == IMU_CAL_GYRO) {
    Serial.println(F("Calibrating gyro (keep still)..."));
    mpu.CalibrateGyro(6);
    Serial.println();
  }

  mpu.setDMPEnabled(true);
  dmpReady = true;
  return true;
}

bool imuRead(Angles &a) {
  if (!dmpReady) return false;
  if (!mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) return false;

  Quaternion q;
  VectorFloat gravity;
  float ypr[3];
  mpu.dmpGetQuaternion(&q, fifoBuffer);
  mpu.dmpGetGravity(&gravity, &q);
  mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

  a.yaw   = ypr[0] * RAD_TO_DEG;
  a.pitch = ypr[1] * RAD_TO_DEG;
  a.roll  = ypr[2] * RAD_TO_DEG;
  return true;
}

static void printDefine(const __FlashStringHelper *name, int16_t v) {
  Serial.print(F("#define "));
  Serial.print(name);
  Serial.print(F("  "));
  Serial.println(v);
}

void imuPrintOffsetsForConfig() {
  Serial.println(F("#define HAVE_STORED_OFFSETS 1"));
  printDefine(F("ACCEL_OFFSET_X"), mpu.getXAccelOffset());
  printDefine(F("ACCEL_OFFSET_Y"), mpu.getYAccelOffset());
  printDefine(F("ACCEL_OFFSET_Z"), mpu.getZAccelOffset());
  printDefine(F("GYRO_OFFSET_X "), mpu.getXGyroOffset());
  printDefine(F("GYRO_OFFSET_Y "), mpu.getYGyroOffset());
  printDefine(F("GYRO_OFFSET_Z "), mpu.getZGyroOffset());
}
