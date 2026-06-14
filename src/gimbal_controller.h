#pragma once

#include <ESP32Servo.h>

#include "config.h"
#include "pid.h"

class GimbalController {
 public:
  GimbalController()
      : pitchPid_(PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD, PID_INTEGRAL_MAX, PID_OUTPUT_MAX),
        yawPid_(PID_YAW_KP, PID_YAW_KI, PID_YAW_KD, PID_INTEGRAL_MAX, PID_OUTPUT_MAX) {}

  void begin() {
    pitchServo_.setPeriodHertz(50);
    yawServo_.setPeriodHertz(50);
    pitchServo_.attach(PIN_SERVO_PITCH, SERVO_MIN_US, SERVO_MAX_US);
    yawServo_.attach(PIN_SERVO_YAW, SERVO_MIN_US, SERVO_MAX_US);
    center();
  }

  void setTargets(float pitchDeg, float yawDeg) {
    targetPitch_ = constrain(pitchDeg, -MAX_DEFLECTION_DEG, MAX_DEFLECTION_DEG);
    targetYaw_ = constrain(yawDeg, -MAX_DEFLECTION_DEG, MAX_DEFLECTION_DEG);
  }

  void center() {
    targetPitch_ = 0.0f;
    targetYaw_ = 0.0f;
    pitchPid_.reset();
    yawPid_.reset();
    applyServoAngles(0.0f, 0.0f);
  }

  void update(float measuredPitch, float measuredYaw, float dt) {
    const float pitchCommand = pitchPid_.update(targetPitch_, measuredPitch, dt);
    const float yawCommand = yawPid_.update(targetYaw_, measuredYaw, dt);
    applyServoAngles(pitchCommand, yawCommand);
  }

  float targetPitch() const { return targetPitch_; }
  float targetYaw() const { return targetYaw_; }
  float lastPitchCommand() const { return lastPitchCommand_; }
  float lastYawCommand() const { return lastYawCommand_; }

 private:
  void applyServoAngles(float pitchDeflection, float yawDeflection) {
    lastPitchCommand_ = pitchDeflection;
    lastYawCommand_ = yawDeflection;

    float pitchServoAngle = SERVO_CENTER_DEG;
    float yawServoAngle = SERVO_CENTER_DEG;

    if (OUTER_AXIS_IS_YAW) {
      yawServoAngle = SERVO_CENTER_DEG + yawDeflection;
      pitchServoAngle = SERVO_CENTER_DEG + pitchDeflection;
    } else {
      pitchServoAngle = SERVO_CENTER_DEG + pitchDeflection;
      yawServoAngle = SERVO_CENTER_DEG + yawDeflection;
    }

    pitchServo_.write(constrain(pitchServoAngle, SERVO_CENTER_DEG - MAX_DEFLECTION_DEG,
                                SERVO_CENTER_DEG + MAX_DEFLECTION_DEG));
    yawServo_.write(constrain(yawServoAngle, SERVO_CENTER_DEG - MAX_DEFLECTION_DEG,
                              SERVO_CENTER_DEG + MAX_DEFLECTION_DEG));
  }

  Servo pitchServo_;
  Servo yawServo_;
  PidController pitchPid_;
  PidController yawPid_;
  float targetPitch_ = 0.0f;
  float targetYaw_ = 0.0f;
  float lastPitchCommand_ = 0.0f;
  float lastYawCommand_ = 0.0f;
};
