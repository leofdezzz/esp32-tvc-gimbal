#pragma once

class PidController {
 public:
  PidController(float kp, float ki, float kd, float integralMax, float outputMax)
      : kp_(kp),
        ki_(ki),
        kd_(kd),
        integralMax_(integralMax),
        outputMax_(outputMax) {}

  void reset() {
    integral_ = 0.0f;
    prevError_ = 0.0f;
    firstRun_ = true;
  }

  float update(float setpoint, float measurement, float dt) {
    const float error = setpoint - measurement;

    integral_ += error * dt;
    integral_ = constrain(integral_, -integralMax_, integralMax_);

    float derivative = 0.0f;
    if (!firstRun_ && dt > 0.0f) {
      derivative = (error - prevError_) / dt;
    }
    firstRun_ = false;
    prevError_ = error;

    const float output = (kp_ * error) + (ki_ * integral_) + (kd_ * derivative);
    return constrain(output, -outputMax_, outputMax_);
  }

 private:
  float kp_;
  float ki_;
  float kd_;
  float integralMax_;
  float outputMax_;
  float integral_ = 0.0f;
  float prevError_ = 0.0f;
  bool firstRun_ = true;
};
