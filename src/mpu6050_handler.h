#pragma once

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

#include "config.h"

class Mpu6050Handler {
 public:
  bool begin() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(400000);

    if (!mpu_.begin(0x68, &Wire)) {
      return false;
    }

    mpu_.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu_.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu_.setFilterBandwidth(MPU6050_BAND_44_HZ);
    resetOrientation();
    return true;
  }

  void resetOrientation() {
    pitchDeg_ = 0.0f;
    yawDeg_ = 0.0f;
    pitchOffset_ = 0.0f;
    yawOffset_ = 0.0f;
  }

  void captureZeroReference() {
    pitchOffset_ += pitchDeg_;
    yawOffset_ += yawDeg_;
    pitchDeg_ = 0.0f;
    yawDeg_ = 0.0f;
  }

  bool update(float dt) {
    sensors_event_t accel;
    sensors_event_t gyro;
    sensors_event_t temp;

    if (!mpu_.getEvent(&accel, &gyro, &temp)) {
      return false;
    }

    // Tubo recto apunta a +Y. Pitch = rotacion sobre X, yaw = rotacion sobre Z.
    const float accelPitch =
        atan2f(-accel.acceleration.z, accel.acceleration.y) * 57.2957795f;
    const float accelYaw =
        atan2f(accel.acceleration.x, accel.acceleration.y) * 57.2957795f;

    pitchDeg_ = IMU_ALPHA * (pitchDeg_ + gyro.gyro.x * dt) +
                (1.0f - IMU_ALPHA) * accelPitch;
    yawDeg_ = IMU_ALPHA * (yawDeg_ + gyro.gyro.z * dt) +
              (1.0f - IMU_ALPHA) * accelYaw;

    pitchDeg_ -= pitchOffset_;
    yawDeg_ -= yawOffset_;
    return true;
  }

  float pitch() const { return pitchDeg_; }
  float yaw() const { return yawDeg_; }

 private:
  Adafruit_MPU6050 mpu_;
  float pitchDeg_ = 0.0f;
  float yawDeg_ = 0.0f;
  float pitchOffset_ = 0.0f;
  float yawOffset_ = 0.0f;
};
